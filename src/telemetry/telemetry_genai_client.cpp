/*
 * telemetry_genai_client.c -- MEMBER 4: Analytics, GenAI Offloader &
 * Fault-Injection Lead (Process 3)
 *
 * Plays the "dashboard / IP device" and analytics role of the supporting
 * article's IoT architecture [CA Sec.3.1, Fig.1, Fig.5]: end users see comfort
 * and environmental indices; the GenAI advisor runs on the host PC.
 * Threads (all lower priority than the P1 control path):
 *   telemetry (15): subscribes to the broker (MsgRegisterEvent + SUBSCRIBE);
 *        each MsgDeliverEvent pulse triggers name_open/MsgSend FETCH; frames
 *        are aggregated and forwarded as JSON/UDP to the host dashboard /
 *        GenAI advisor (QEMU host loopback 10.0.2.2). Mid-run it closes and
 *        reopens its connection (link-flap test of _PULSE_CODE_DISCONNECT).
 *   harness (14): fault-injection campaign -- posts FAULT_ARM commands.
 *   fuzzer (12): security attack injection (bad MAC, replay, wrong role,
 *        forbidden operation, out-of-range command); each must be rejected.
 *   diag (40): on a BMS anomaly pulse it performs a 120 ms diagnostic dump
 *        (CPU-load stress). Being a MEDIUM priority thread in ANOTHER process,
 *        it is what causes the cross-process priority inversion in P1.
 * Usage: telemetry_genai_client <mode> <seconds>
 */
#include "sb_config.hpp"
#include "sb_os.hpp"
#include "sb_proto.hpp"
#include <arpa/inet.h>
#include <netinet/in.h>
#include "sb_atomic_compat.hpp"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <unistd.h>

static atomic_int running = 1;
static const char *mode_s;
static sb_chan notify;
static sb_sink diag_sink;
static atomic_int diag_bursts, udp_sent, frames, flap_ok, harness_ok;
static int sec_expected, sec_passed;
static double diag_max_ms;

/* ----------------------------------------------- diagnostics (prio 40) */
static uint32_t crc32_update(uint32_t c, const uint8_t *p, size_t n) {
    c = ~c;
    while (n--) { c ^= *p++; for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u))); }
    return ~c;
}
static void *diag_thread(void *arg) {
    (void)arg;
    sb_rt_thread(PRIO_DIAG, "diag_dump");
    static uint8_t dump[16384];
    for (unsigned i = 0; i < sizeof(dump); i++) dump[i] = (uint8_t)(i * 31u);
    for (;;) {
        int code = 0, value = 0;
        if (sb_sink_recv(&diag_sink, &code, &value) != 0 || code == SB_PC_QUIT) break;
        if (code != SB_PC_ANOMALY_OC) continue;
        const int64_t t0 = sb_now_us();
        sb_trace(TR_DIAG_BEGIN, "diag dump start (prio %d)", sb_current_priority());
        uint32_t crc = 0;
        while (sb_now_us() - t0 < DIAG_BURST_MS * 1000LL) crc = crc32_update(crc, dump, sizeof(dump));
        const double ms = (sb_now_us() - t0) / 1000.0;
        if (ms > diag_max_ms) diag_max_ms = ms;
        sb_trace(TR_DIAG_END, "diag dump end");
        atomic_fetch_add(&diag_bursts, 1);
        printf("[DIAG] anomaly dump done prio=%d cpu_burst_ms=%.1f crc=%08x\n", PRIO_DIAG, ms, crc);
    }
    return NULL;
}

/* --------------------------------------------------- harness (prio 14) */
static void *harness_thread(void *arg) {
    sb_client *cli = static_cast<sb_client*>(arg);
    sb_rt_thread(PRIO_HARNESS, "fi_harness");
    const int64_t t0 = sb_now_us();
    int64_t next_fault = t0 + FAULT_ARM_FIRST_MS * 1000LL;
    uint32_t id = 0;
    while (atomic_load(&running)) {
        sb_sleep_ms(T_HARNESS_MS);
        if (sb_now_us() < next_fault) continue;
        next_fault += FAULT_ARM_EVERY_MS * 1000LL;
        sb_msg m; sb_reply r;
        sb_msg_init(&m, SB_MT_POST_COMMAND, SB_ROLE_HARNESS);
        m.u.cmd.kind = SB_CMD_FAULT_ARM_OC;
        m.u.cmd.param_ms = FAULT_DURATION_MS;
        m.u.cmd.id = ++id;
        if (sb_client_call(cli, &m, &r) == 0 && r.status == SB_ST_OK && sb_reply_verify(&r)) {
            atomic_fetch_add(&harness_ok, 1);
            printf("[HARNESS] FAULT_ARM #%u battery inverter over-current (%d ms) accepted by broker\n",
                   id, FAULT_DURATION_MS);
        }
    }
    return NULL;
}

/* ---------------------------------------------------- fuzzer (prio 12) */
static void expect(const char *name, int got, int want) {
    sec_expected++;
    const int ok = got == want;
    sec_passed += ok;
    printf("[SECURITY_TEST] %-26s expected=%-9s got=%-9s %s\n", name, sb_status_name(want),
           got < 0 ? "IPC_ERR" : sb_status_name(got), ok ? "PASS" : "FAIL");
}
static void *fuzzer_thread(void *arg) {
    sb_client *cli = static_cast<sb_client*>(arg);           /* harness-role connection */
    sb_rt_thread(PRIO_FUZZER, "sec_fuzzer");
    sb_sleep_ms(1200);
    int test = 0;
    sb_msg last_valid; int have_valid = 0;
    while (atomic_load(&running) && test < 6) {
        sb_msg m; sb_reply r; int st = -1;
        sb_msg_init(&m, SB_MT_STATS, SB_ROLE_HARNESS);
        switch (test) {
        case 0:   /* valid baseline request (kept for the replay test) */
            if (sb_client_call(cli, &m, &r) == 0) { st = r.status; last_valid = m; have_valid = 1; }
            expect("valid_stats_request", st, SB_ST_OK);
            break;
        case 1:   /* integrity: payload modified after signing */
            m.role = SB_ROLE_HARNESS; m.counter = 900000; sb_msg_sign(&m, SB_ROLE_HARNESS);
            m.u.st.clients ^= 0xFF;
            if (sb_client_call_raw(cli, &m, &r) == 0) st = r.status;
            expect("tampered_payload", st, SB_ST_BAD_MAC);
            break;
        case 2:   /* replay of a captured valid message */
            if (have_valid && sb_client_call_raw(cli, &last_valid, &r) == 0) st = r.status;
            expect("replayed_message", st, SB_ST_REPLAY);
            break;
        case 3: { /* access control: harness tries to fetch telemetry (telemetry-only) */
            sb_msg_init(&m, SB_MT_FETCH_TELEMETRY, SB_ROLE_HARNESS);
            if (sb_client_call(cli, &m, &r) == 0) st = r.status;
            expect("forbidden_operation", st, SB_ST_FORBIDDEN);
            break; }
        case 4: { /* forged identity: claims edge role, no edge key */
            sb_msg_init(&m, SB_MT_TELEMETRY, SB_ROLE_EDGE);
            m.counter = 5; sb_msg_sign(&m, SB_ROLE_HARNESS);
            if (sb_client_call_raw(cli, &m, &r) == 0) st = r.status;
            expect("forged_edge_identity", st, SB_ST_BAD_MAC);
            break; }
        case 5: { /* validation: out-of-range fault command */
            sb_msg_init(&m, SB_MT_POST_COMMAND, SB_ROLE_HARNESS);
            m.u.cmd.kind = SB_CMD_FAULT_ARM_OC; m.u.cmd.param_ms = 999999;
            if (sb_client_call(cli, &m, &r) == 0) st = r.status;
            expect("out_of_range_command", st, SB_ST_RANGE);
            break; }
        }
        test++;
        sb_sleep_ms(T_FUZZER_MS);
    }
    return NULL;
}

/* ----------------------------------------------- telemetry + host bridge */
static int udp_fd = -1;
static struct sockaddr_in host_addr;

static void forward_json(const sb_telemetry *t) {
    char js[3072]; int n = 0;
    const sb_frame *f = &t->f;
    n += snprintf(js + n, sizeof(js) - n,
        "{\"src\":\"SmartBuildingQNX\",\"mode\":\"%s\",\"seq\":%u,\"t_sim_h\":%.3f,"
        "\"P_grid_kW\":%.1f,\"P_pv_kW\":%.1f,\"P_bat_kW\":%.1f,\"P_load_kW\":%.1f,\"SOC\":%.3f,"
        "\"T_out_C\":%.1f,\"price_JPY\":%.2f,\"trip\":%d,\"contactor_open\":%d,\"sensor_fault_mask\":%u,"
        "\"cost_JPY\":%.0f,\"avg_PPD\":%.2f,\"zones\":[",
        mode_s, f->seq, f->t_sim_h, f->p_grid_kw, f->p_pv_kw, f->p_bat_kw, f->p_load_kw, f->soc,
        f->t_out_c, f->price, t->c.trip, f->contactor_open, f->fault_mask, t->c.cost_jpy, t->c.avg_ppd);
    for (int z = 0; z < CS_ZONES && n < (int)sizeof(js) - 128; z++)
        n += snprintf(js + n, sizeof(js) - n, "%s{\"z\":%d,\"T\":%.2f,\"RH\":%.1f,\"CO2\":%.0f,\"PMV\":%.2f,\"set\":%.2f,\"lo\":%.2f,\"hi\":%.2f,\"occ\":%d,\"u\":%.2f}",
                      z ? "," : "", z, f->t_in[z], f->rh[z], f->co2_ppm[z], f->pmv[z], t->c.t_set[z], t->c.t_lo[z],
                      t->c.t_hi[z], f->occ[z], t->c.u[z]);
    n += snprintf(js + n, sizeof(js) - n, "]}");
    if (udp_fd >= 0 && sendto(udp_fd, js, (size_t)n, 0, (struct sockaddr *)&host_addr, sizeof(host_addr)) > 0)
        atomic_fetch_add(&udp_sent, 1);
}

static int64_t stop_at_us;
static void *stopper_thread(void *arg) {
    (void)arg;
    sb_sleep_until_us(stop_at_us);
    sb_chan_send(&notify, PRIO_TELEMETRY, SB_PC_QUIT, 0);   /* unblock the event loop */
    return NULL;
}

static const char *log_dir(void) { const char *d = getenv("SB_LOG_DIR"); return (d && *d) ? d : "/tmp/sbqnx_logs"; }

int telemetry_main(int argc, char **argv) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    if (argc < 3) { fprintf(stderr, "usage: telemetry_genai_client mode seconds\n"); return 2; }
    mode_s = argv[1];
    const int seconds = atoi(argv[2]);
    sb_rt_thread(PRIO_TELEMETRY, "telemetry");

    udp_fd = socket(AF_INET, SOCK_DGRAM, 0);
    memset(&host_addr, 0, sizeof(host_addr));
    host_addr.sin_family = AF_INET;
    host_addr.sin_port = htons(SB_UDP_PORT);
    const char *hip = getenv("SB_HOST_IP");
#ifdef __QNXNTO__
    if (!hip) hip = "10.0.2.2";           /* QEMU user-mode networking: the host PC */
#else
    if (!hip) hip = "127.0.0.1";
#endif
    inet_pton(AF_INET, hip, &host_addr.sin_addr);
    printf("[TELEMETRY] platform=%s host_bridge=udp://%s:%d (run host/dashboard.py on the PC)\n",
           sb_platform(), hip, SB_UDP_PORT);

    if (sb_sink_open(&diag_sink, SB_DIAG_NAME) != 0) { puts("[TELEMETRY] diag name_attach failed"); return 1; }
    if (sb_chan_create(&notify, "tnotify", 0) != 0) { puts("[TELEMETRY] channel failed"); return 1; }
    static sb_client tel, harn, fuzz;
    int tries = 0;
    while (sb_client_open(&tel, SB_BROKER_NAME, SB_ROLE_TELEMETRY) != 0 && ++tries < 50) sb_sleep_ms(100);
    if (tries >= 50) { puts("[TELEMETRY] broker not found"); return 1; }
    sb_client_open(&harn, SB_BROKER_NAME, SB_ROLE_HARNESS);
    sb_client_open(&fuzz, SB_BROKER_NAME, SB_ROLE_HARNESS);   /* own connection per thread */
    if (sb_client_subscribe(&tel, SB_TOPIC_TELEMETRY, &notify, PRIO_TELEMETRY) != 0)
        puts("[TELEMETRY] WARNING subscribe failed");

    pthread_t td, th, tf, ts;
    const int64_t end = sb_now_us() + (int64_t)seconds * 1000000;
    stop_at_us = end;
    pthread_create(&td, NULL, diag_thread, NULL);
    pthread_create(&th, NULL, harness_thread, &harn);
    pthread_create(&tf, NULL, fuzzer_thread, &fuzz);
    pthread_create(&ts, NULL, stopper_thread, NULL);

    const int64_t flap_at = sb_now_us() + (int64_t)seconds * 500000;
    int flapped = 0;
    double r_max = 0.0;
    while (sb_now_us() < end) {
        /* Block on the broker's MsgDeliverEvent pulse; a periodic "tick" from
         * the stopper below guarantees termination. */
        int code = 0, value = 0;
        if (sb_chan_recv(&notify, &code, &value) != 0 || code == SB_PC_QUIT) break;
        if (code != SB_PC_EVENT) continue;
        const int64_t t0 = sb_now_us();
        sb_msg m; sb_reply r;
        sb_msg_init(&m, SB_MT_FETCH_TELEMETRY, SB_ROLE_TELEMETRY);
        if (sb_client_call(&tel, &m, &r) == 0 && r.status == SB_ST_OK && sb_reply_verify(&r)) {
            atomic_fetch_add(&frames, 1);
            forward_json(&r.u.tel);
        }
        const double rt = (sb_now_us() - t0) / 1000.0;
        if (rt > r_max) r_max = rt;
        if (!flapped && sb_now_us() > flap_at) {
            flapped = 1;
            sb_client_close(&tel);                        /* broker: _PULSE_CODE_DISCONNECT */
            sb_sleep_ms(50);
            if (sb_client_open(&tel, SB_BROKER_NAME, SB_ROLE_TELEMETRY) == 0 &&
                sb_client_subscribe(&tel, SB_TOPIC_TELEMETRY, &notify, PRIO_TELEMETRY) == 0) {
                atomic_store(&flap_ok, 1);
                puts("[TELEMETRY] LINK_FLAP reconnect + resubscribe OK");
            }
        }
    }
    atomic_store(&running, 0);
    sb_pulse_tx self; sb_pulse_tx_open(&self, SB_DIAG_NAME);
    sb_pulse_tx_send(&self, PRIO_DIAG, SB_PC_QUIT, 0);
    pthread_join(td, NULL); pthread_join(th, NULL); pthread_join(tf, NULL); pthread_join(ts, NULL);
    sb_pulse_tx_close(&self);

    sb_msg m; sb_reply r;
    sb_msg_init(&m, SB_MT_STATS, SB_ROLE_TELEMETRY);
    if (sb_client_call(&tel, &m, &r) == 0 && r.status == SB_ST_OK)
        printf("[TELEMETRY] broker_stats accepted=%u bad_mac=%u replay=%u forbidden=%u range=%u physics=%u disconnects=%u\n",
               r.u.st.count[SB_ST_OK], r.u.st.count[SB_ST_BAD_MAC], r.u.st.count[SB_ST_REPLAY],
               r.u.st.count[SB_ST_FORBIDDEN], r.u.st.count[SB_ST_RANGE], r.u.st.count[SB_ST_PHYSICS],
               r.u.st.disconnects);
    sb_client_close(&tel); sb_client_close(&harn); sb_client_close(&fuzz);
    printf("[TELEMETRY] SUMMARY mode=%s frames=%d udp_json_sent=%d fetch_R_max_ms=%.3f link_flap_ok=%d "
           "fault_arms=%d diag_bursts=%d diag_max_ms=%.1f security_tests=%d/%d\n",
           mode_s, atomic_load(&frames), atomic_load(&udp_sent), r_max, atomic_load(&flap_ok),
           atomic_load(&harness_ok), atomic_load(&diag_bursts), diag_max_ms, sec_passed, sec_expected);
    char rp[256];
    mkdir(log_dir(), 0755);
    snprintf(rp, sizeof(rp), "%s/%s_telemetry.res", log_dir(), mode_s);
    FILE *f = fopen(rp, "w");
    if (f) {
        fprintf(f, "frames=%d\nudp=%d\nflap_ok=%d\nfault_arms=%d\ndiag_bursts=%d\nsec_passed=%d\nsec_expected=%d\n",
                atomic_load(&frames), atomic_load(&udp_sent), atomic_load(&flap_ok), atomic_load(&harness_ok),
                atomic_load(&diag_bursts), sec_passed, sec_expected);
        fclose(f);
    }
    sb_sink_close(&diag_sink);
    sb_chan_destroy(&notify);
    if (udp_fd >= 0) close(udp_fd);
    return 0;
}
