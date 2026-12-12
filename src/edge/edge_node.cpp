/*
 * edge_node.c -- Process 1 entry: sensor_node (M1) + actuator_ctrl/watchdog
 * (M2) + optimization controller [CS Fig.2] + the command thread that talks to the IPC broker (M3 client).
 * Usage: edge_node <race|inversion|resolved> <seconds>
 */
#include "edge.hpp"
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

sb_edge g;

/* Member 3 client side: MsgDeliverEvent notification -> MsgSend fetch. */
void *edge_cmd_thread(void *arg) {
    sb_client *cli = static_cast<sb_client*>(arg);
    sb_rt_thread(PRIO_EDGE_CMD, "edge_cmd");
    if (sb_client_subscribe(cli, SB_TOPIC_COMMANDS, &g.cmd_chan, PRIO_EDGE_CMD) != 0)
        puts("[EDGE] WARNING command subscription failed");
    for (;;) {
        int code = 0, value = 0;
        if (sb_chan_recv(&g.cmd_chan, &code, &value) != 0 || code == SB_PC_QUIT) break;
        if (code != SB_PC_EVENT) continue;
        const int64_t start = sb_now_us(), c0 = sb_thread_cpu_us();
        for (int guard = 0; guard < 8; guard++) {
            sb_msg m; sb_reply r;
            sb_msg_init(&m, SB_MT_FETCH_COMMAND, SB_ROLE_EDGE);
            if (sb_client_call(cli, &m, &r) != 0) break;
            if (!sb_reply_verify(&r)) { atomic_fetch_add(&g.reply_mac_fail, 1); break; }
            if (r.status != SB_ST_OK) break;
            atomic_fetch_add(&g.commands_rx, 1);
            if (r.u.cmd.kind == SB_CMD_FAULT_ARM_OC) fi_arm((int)r.u.cmd.param_ms);
        }
        const int64_t end = sb_now_us();
        sb_task_job(&g.st_cmd, start, start, end, sb_thread_cpu_us() - c0);
    }
    return NULL;
}

static const char *log_dir(void) {
    const char *d = getenv("SB_LOG_DIR");
    return (d && *d) ? d : "/tmp/sbqnx_logs";
}

int edge_main(int argc, char **argv) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    if (argc < 3 || sb_parse_mode(argv[1]) < 0) {
        fprintf(stderr, "usage: edge_node race|inversion|resolved seconds\n");
        return 2;
    }
    const int seconds = atoi(argv[2]);
    // g is a zero-initialized global; do not memset C++ std::atomic members.
    g.mode = (sb_mode)sb_parse_mode(argv[1]);
    atomic_store(&g.running, 1);
    g.diag_tx.coid = -1;
    sb_rt_thread(PRIO_SAFETY - 2, "edge_main");
    printf("[EDGE] platform=%s mode=%s duration_s=%d zones=%d case_study=Watari2024_IEEE_ESL\n",
           sb_platform(), sb_mode_name(g.mode), seconds, CS_ZONES);
    printf("[EDGE] ctrl_table_lock=%s\n", g.mode == SB_MODE_RACE ? "NONE" :
           (g.mode == SB_MODE_INVERSION ? "PTHREAD_PRIO_NONE" : "PTHREAD_PRIO_INHERIT"));
    if (sb_crypto_selftest() != 0) { puts("[EDGE] HMAC self-test FAILED"); return 1; }

    sb_task_init(&g.st_sampler, "sensor_sampler", PRIO_SAMPLER, T_SAMPLER_MS, D_SAMPLER_MS, C_SAMPLER_MS);
    sb_task_init(&g.st_irq, "bms_irq", PRIO_BMS_IRQ, 0, D_BMS_IRQ_MS, 0.5);
    sb_task_init(&g.st_safety, "safety_actuator", PRIO_SAFETY, 0, D_SAFETY_MS, C_SAFETY_MS);
    sb_task_init(&g.st_act, "actuator_output", PRIO_ACT_OUTPUT, T_ACT_MS, D_ACT_MS, C_ACT_MS);
    sb_task_init(&g.st_wd, "watchdog", PRIO_WATCHDOG, T_WATCHDOG_MS, D_WATCHDOG_MS, C_WATCHDOG_MS);
    sb_task_init(&g.st_pub, "publisher", PRIO_PUBLISHER, T_PUBLISHER_MS, D_PUBLISHER_MS, C_PUBLISHER_MS);
    sb_task_init(&g.st_opt, "opt_controller", PRIO_OPT_CTRL, T_OPT_MS, D_OPT_MS, C_OPT_MS);
    sb_task_init(&g.st_cmd, "edge_cmd", PRIO_EDGE_CMD, 0, 500.0, 2.0);
    sb_task_init(&g.st_carli_fcu, "carli_fcu_control", PRIO_CARLI_FCU,
                 T_CARLI_FCU_MS, D_CARLI_FCU_MS, C_CARLI_FCU_MS);

    g.t_start_us = sb_now_us();
    building_init(g.t_start_us);
    optimization_controller_init(building_time_h(g.t_start_us));
    ring_init(&g.ring);
    ctrl_init();
    pthread_mutex_init(&g.opt.m, NULL);
    pthread_mutex_init(&g.diag_m, NULL);
    const int64_t t0 = g.t_start_us;
    atomic_store(&g.hb_sampler, t0); atomic_store(&g.hb_act, t0);
    atomic_store(&g.hb_opt, t0 + 2000000); atomic_store(&g.hb_pub, t0);

    if (sb_chan_create(&g.irq_chan, "irq", 1) || sb_chan_create(&g.safety_chan, "safety", 1) ||
        sb_chan_create(&g.sampler_chan, "sampler", 1) || sb_chan_create(&g.cmd_chan, "cmd", 0)) {
        printf("[EDGE] channel creation failed errno=%d\n", errno);
        return 1;
    }
    static sb_client pub_cli, cmd_cli;
    int tries = 0;
    while (sb_client_open(&pub_cli, SB_BROKER_NAME, SB_ROLE_EDGE) != 0 && ++tries < 50) sb_sleep_ms(100);
    if (tries >= 50) { puts("[EDGE] broker not found"); return 1; }
    sb_client_open(&cmd_cli, SB_BROKER_NAME, SB_ROLE_EDGE);
    for (int i = 0; i < 20 && sb_pulse_tx_open(&g.diag_tx, SB_DIAG_NAME) != 0; i++) sb_sleep_ms(50);

    pthread_t th[9];
    pthread_create(&th[0], NULL, bms_irq_thread, NULL);
    pthread_create(&th[1], NULL, safety_thread, NULL);
    pthread_create(&th[2], NULL, watchdog_thread, NULL);
    pthread_create(&th[3], NULL, actuator_output_thread, NULL);
    pthread_create(&th[4], NULL, sampler_thread, NULL);
    pthread_create(&th[5], NULL, edge_cmd_thread, &cmd_cli);
    pthread_create(&th[6], NULL, publisher_thread, &pub_cli);
    pthread_create(&th[7], NULL, optimization_controller_thread, NULL);
    pthread_create(&th[8], NULL, carli_fcu_controller_thread, NULL);

    sb_sleep_ms((unsigned)seconds * 1000);
    atomic_store(&g.running, 0);
    sb_chan_send(&g.sampler_chan, PRIO_SAMPLER, SB_PC_QUIT, 0);
    sb_chan_send(&g.irq_chan, PRIO_BMS_IRQ, SB_PC_QUIT, 0);
    sb_chan_send(&g.safety_chan, PRIO_SAFETY, SB_PC_QUIT, 0);
    sb_chan_send(&g.cmd_chan, PRIO_EDGE_CMD, SB_PC_QUIT, 0);
    pthread_mutex_lock(&g.ring.m); pthread_cond_broadcast(&g.ring.cv); pthread_mutex_unlock(&g.ring.m);
    for (int i = 0; i < 9; i++) pthread_join(th[i], NULL);
    sb_client_close(&pub_cli);           /* broker sees _PULSE_CODE_DISCONNECT */
    sb_client_close(&cmd_cli);

    /* ------------------------------------------------ evidence output */
    const char *mode = sb_mode_name(g.mode);
    sb_task_stats *all[] = { &g.st_irq, &g.st_safety, &g.st_wd, &g.st_act, &g.st_sampler,
                             &g.st_cmd, &g.st_pub, &g.st_opt, &g.st_carli_fcu };
    for (unsigned i = 0; i < sizeof(all) / sizeof(all[0]); i++) sb_task_print(all[i], mode);
    building_stats ps; building_get_stats(&ps);
    building_state carli_frame; building_read(sb_now_us(), &carli_frame);
    printf("[CARLI_LAB] mode=%s zone=%d area_m2=%.0f fcu_count=%d control_ticks=%u "
           "delta_h_virtual_s=%.0f J=%d T=%.3f phi=%.3f psi=%.3f PMV_prime=%.3f "
           "u=%.3f u_fcu=[%.3f,%.3f,%.3f] E_model=%.3f\n",
           mode, CA_LAB_ZONE, CA_LAB_AREA_M2, CA_FAN_COILS, carli_frame.carli_control_ticks,
           CA_DELTA_H_S, CA_J, carli_frame.carli_T, carli_frame.carli_phi,
           carli_frame.carli_psi, carli_frame.carli_PMV_prime, carli_frame.carli_u,
           carli_frame.carli_u_fcu[0], carli_frame.carli_u_fcu[1],
           carli_frame.carli_u_fcu[2], carli_frame.carli_E);
    printf("[CP1] mode=%s lost_safety_overrides=%d injections=%d\n", mode,
           atomic_load(&g.lost_overrides), atomic_load(&g.injections));
    printf("[CP2] mode=%s safety_misses=%u/%u safety_R_max_ms=%.3f safety_blocked_max_ms=%.3f "
           "actuator_misses=%u opt_cs_max_ms=%.3f controller_effective_prio_at_unlock_max=%d\n", mode, g.st_safety.misses,
           g.st_safety.n, g.st_safety.r_max_ms, g.safety_block_max_ms, g.st_act.misses, g.opt_cs_max_ms,
           g.opt_prio_at_unlock_max);
    printf("[SAFETY] mode=%s unsafe_overcurrent_exposure_ms=%.1f watchdog_starved=%d watchdog_invariant=%d "
           "watchdog_heartbeat=%d contactor_trips=%u\n", mode, ps.unsafe_exposure_ms,
           atomic_load(&g.wd_starved), atomic_load(&g.wd_invariant), atomic_load(&g.wd_heartbeat),
           ps.contactor_trips);
    printf("[SENSOR] mode=%s frames=%u sensor_faults_detected=%d overtemp_alarms=%d\n", mode,
           g.st_sampler.n, atomic_load(&g.sensor_faults), atomic_load(&g.overtemp_events));
    printf("[SECURITY] mode=%s published_ok=%d rejected=%d tampered_sent=%d physics_rejected=%d reply_mac_fail=%d commands=%d\n",
           mode, atomic_load(&g.pub_ok), atomic_load(&g.pub_rejected), atomic_load(&g.tamper_sent),
           atomic_load(&g.pub_physics_rej), atomic_load(&g.reply_mac_fail), atomic_load(&g.commands_rx));
    const char *pol = getenv("SB_CONTROL_POLICY");
    printf("[CONTROL_RESULT] mode=%s policy=%s building_hours=%.2f energy_cost_jpy=%.0f grid_kwh=%.1f hvac_kwh=%.1f "
           "peak_kw=%.1f pv_kwh=%.1f avg_ppd_pct=%.2f comfort_satisfaction_pct=%.1f\n",
           mode, pol ? pol : "mpc", building_time_h(sb_now_us()) - CS_SIM_START_HOUR, ps.cost_jpy, ps.grid_kwh,
           ps.hvac_kwh, ps.peak_kw, ps.pv_kwh, ps.ppd_n ? ps.ppd_sum / ps.ppd_n : 0.0,
           ps.ppd_n ? 100.0 * ps.comfort_ok / ps.ppd_n : 0.0);

    mkdir(log_dir(), 0755);
    char path[256];
    snprintf(path, sizeof(path), "%s/%s_edge.res", log_dir(), mode);
    FILE *rf = fopen(path, "w");
    if (rf) {
        fprintf(rf, "lost_overrides=%d\ninjections=%d\nsafety_n=%u\nsafety_misses=%u\nsafety_rmax_ms=%.3f\n"
                    "safety_block_ms=%.3f\nact_misses=%u\nact_n=%u\nsampler_misses=%u\nexposure_ms=%.1f\n"
                    "wd_starved=%d\nwd_invariant=%d\nopt_cs_ms=%.3f\nopt_cpu_ms=%.3f\nopt_rmax_ms=%.3f\n"
                    "physics_rej=%d\ntamper_sent=%d\nsensor_faults=%d\ncost_jpy=%.0f\npeak_kw=%.1f\nppd=%.2f\ncomfort_pct=%.1f\ncarli_ticks=%u\ncarli_u=%.3f\ncarli_PMV_prime=%.3f\n",
                atomic_load(&g.lost_overrides), atomic_load(&g.injections), g.st_safety.n, g.st_safety.misses,
                g.st_safety.r_max_ms, g.safety_block_max_ms, g.st_act.misses, g.st_act.n, g.st_sampler.misses,
                ps.unsafe_exposure_ms, atomic_load(&g.wd_starved), atomic_load(&g.wd_invariant),
                g.opt_cs_max_ms, g.st_opt.cpu_max_ms, g.st_opt.r_max_ms, atomic_load(&g.pub_physics_rej),
                atomic_load(&g.tamper_sent), atomic_load(&g.sensor_faults), ps.cost_jpy, ps.peak_kw,
                ps.ppd_n ? ps.ppd_sum / ps.ppd_n : 0.0, ps.ppd_n ? 100.0 * ps.comfort_ok / ps.ppd_n : 0.0,
                carli_frame.carli_control_ticks, carli_frame.carli_u, carli_frame.carli_PMV_prime);
        fclose(rf);
    }
    snprintf(path, sizeof(path), "%s/%s_jobs.csv", log_dir(), mode);
    FILE *cf = fopen(path, "w");
    if (cf) {
        fprintf(cf, "mode,task,priority,period_ms,deadline_ms,job,release_us,start_us,end_us,cpu_us,response_ms,miss\n");
        for (unsigned i = 0; i < sizeof(all) / sizeof(all[0]); i++) sb_task_csv(all[i], cf, mode);
        fclose(cf);
    }
    // NOTE: A successful intentionally faulty experiment is not a schedulable system.
    // The verdict in race/inversion modes is the expected fault detection.
    bool scenario_ok = true;
    if (g.mode == SB_MODE_RACE) {
        scenario_ok = atomic_load(&g.lost_overrides) > 0;
    } else if (g.mode == SB_MODE_INVERSION) {
        scenario_ok = atomic_load(&g.lost_overrides) == 0 && g.st_safety.misses > 0;
    } else {
        scenario_ok = atomic_load(&g.lost_overrides) == 0 &&
                      atomic_load(&g.injections) > 0 && carli_frame.carli_control_ticks > 0;
#ifdef __QNXNTO__
        // On native QNX, resolved-mode PASS requires every monitored critical
        // task to meet deadlines, not only sensor/actuator/safety.
        for (auto *task : all) if (task->misses || task->over_budget) scenario_ok = false;
#endif
    }
    printf("[EDGE_RESULT] mode=%s status=%s carli_ticks=%u critical_deadline_check=%s\n",
           mode, scenario_ok ? "PASS" : "CHECK_LOGS", carli_frame.carli_control_ticks,
#ifdef __QNXNTO__
           "ALL_QNX_TASKS");
#else
           "HOST_PREFLIGHT_NOT_QNX");
#endif
    for (unsigned i = 0; i < sizeof(all) / sizeof(all[0]); i++) sb_task_free(all[i]);
    sb_pulse_tx_close(&g.diag_tx);
    sb_chan_destroy(&g.irq_chan); sb_chan_destroy(&g.safety_chan);
    sb_chan_destroy(&g.sampler_chan); sb_chan_destroy(&g.cmd_chan);
    return scenario_ok ? 0 : 1;
}
