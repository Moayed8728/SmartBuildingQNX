/*
 * ipc_security_broker.c -- MEMBER 3: QNX IPC & Security Gateway Lead (Process 2)
 *
 * A QNX native message-passing server (name_attach / MsgReceive / MsgReply)
 * that validates and routes all telemetry and commands between P1 and P3.
 * The case study names no security layer [CS Sec.I-IV], so the team adapts
 * three mechanisms to its IoT edge layer:
 *   Data integrity : HMAC-SHA256 on every message and reply (RFC 2104/4231),
 *                    plus a physics plausibility check using the paper's own
 *                    power balance, Eq.(1), and device limits from Sec.III.
 *   Authentication : per-role keys; QNX _msg_info.pid binding (a role is
 *                    pinned to the first process that authenticates as it);
 *                    RFC 4303-style 64-message anti-replay window per role.
 *   Access control : role x message-type authorisation matrix.
 * QNX features: MsgDeliverEvent with client-registered events
 * (MsgRegisterEvent), _PULSE_CODE_DISCONNECT cleanup + ConnectDetach,
 * _IO_CONNECT handling, client-driven priority (server thread runs at the
 * sender's priority -- recorded per role as evidence).
 * Usage: ipc_security_broker <mode>
 */
#include "sb_config.hpp"
#include "sb_os.hpp"
#include "sb_proto.hpp"
#include <errno.h>
#include <math.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#ifdef __QNXNTO__
#include <sys/neutrino.h>
#include <sys/dispatch.h>
#include <sys/iomsg.h>
#else
#include <poll.h>
#include <sys/socket.h>
#include <sys/un.h>
#endif

#define MAXC 32
typedef struct {
    int used, id, pid, topic;
#ifdef __QNXNTO__
    int sub_rcvid;
    struct sigevent ev;
#endif
    char path[108];
} client_t;

static client_t C[MAXC];
static volatile sig_atomic_t running = 1;
static sb_broker_stats S;
static sb_telemetry latest;
static int have_latest;
static sb_command cmdq[16];
static unsigned cmd_head, cmd_tail;
static int bound_pid[5];
static uint32_t win_last[5];
static uint64_t win_bits[5];
static int prio_logged[5];
static const char *role_names[5] = { "none", "edge", "telemetry", "harness", "broker" };

static void on_sig(int s) { (void)s; running = 0; }

static client_t *client_get(int id, int pid, int create) {
    for (int i = 0; i < MAXC; i++) if (C[i].used && C[i].id == id) return &C[i];
    if (!create) return NULL;
    for (int i = 0; i < MAXC; i++) if (!C[i].used) {
        memset(&C[i], 0, sizeof(C[i]));
        C[i].used = 1; C[i].id = id; C[i].pid = pid;
        S.clients++;
        return &C[i];
    }
    return NULL;
}

static void client_drop(int id) {
    for (int i = 0; i < MAXC; i++) if (C[i].used && C[i].id == id) {
        const int pid = C[i].pid;
        C[i].used = 0;
        S.disconnects++;
        int still = 0;
        for (int j = 0; j < MAXC; j++) if (C[j].used && C[j].pid == pid) still = 1;
        if (!still) for (int r = 0; r < 5; r++) if (bound_pid[r] == pid) bound_pid[r] = 0;
        printf("[BROKER] CLIENT_DISCONNECT id=%d pid=%d -> connection state released%s\n",
               id, pid, still ? "" : ", role binding cleared");
        return;
    }
}

/* RFC 4303 anti-replay sliding window (64 messages) */
static int replay_ok(int role, uint32_t ctr) {
    if (ctr == 0) return 0;
    if (ctr > win_last[role]) {
        const uint32_t shift = ctr - win_last[role];
        win_bits[role] = shift >= 64 ? 0 : win_bits[role] << shift;
        win_bits[role] |= 1;
        win_last[role] = ctr;
        return 1;
    }
    const uint32_t off = win_last[role] - ctr;
    if (off >= 64 || (win_bits[role] & (1ULL << off))) return 0;
    win_bits[role] |= 1ULL << off;
    return 1;
}

static int authorised(int role, int type) {
    switch (type) {
        case SB_MT_TELEMETRY:       return role == SB_ROLE_EDGE;
        case SB_MT_FETCH_TELEMETRY: return role == SB_ROLE_TELEMETRY;
        case SB_MT_SUBSCRIBE:       return role == SB_ROLE_EDGE || role == SB_ROLE_TELEMETRY;
        case SB_MT_POST_COMMAND:    return role == SB_ROLE_HARNESS;
        case SB_MT_FETCH_COMMAND:   return role == SB_ROLE_EDGE;
        case SB_MT_STATS:           return role == SB_ROLE_TELEMETRY || role == SB_ROLE_HARNESS;
        default: return 0;
    }
}

#define IN(v, lo, hi) ((v) >= (lo) && (v) <= (hi))
static int telemetry_ok(const sb_telemetry *t, int *physics) {
    const sb_frame *f = &t->f;
    *physics = 0;
    for (int z = 0; z < CS_ZONES; z++) {
        if (!IN(f->t_in[z], 5.0f, 50.0f) || !IN(f->rh[z], 0.0f, 100.0f) || f->occ[z] > 1 ||
            !IN(f->p_ac_kw[z], -0.5f, (float)(CS_HVAC_RATED_KW * 1.05)) || !IN(t->c.u[z], 0.0f, 1.0f) ||
            !IN(f->co2_ppm[z], 300.0f, 5000.0f) || !IN(f->pmv[z], -3.0f, 3.0f))
            return 0;
    }
    if (!IN(f->p_pv_kw, -1.0f, (float)(CS_PV_RATED_KW * 1.05)) || !IN(f->p_load_kw, 0.0f, 600.0f) ||
        fabsf(f->p_bat_kw) > (float)(CS_BAT_MAX_KW * 1.6) || !IN(f->soc, 0.0f, 1.0f) ||
        fabsf(f->p_grid_kw) > 1000.0f || !IN(f->t_out_c, -10.0f, 50.0f) ||
        fabsf(t->c.p_bat_cmd_kw) > (float)CS_BAT_MAX_KW + 0.5f)
        return 0;
    if (fabs(sb_eq1_residual(f)) > 5.0) { *physics = 1; return 0; }   /* paper Eq.(1) */
    return 1;
}

/* Returns status; *notify = topic to notify after the reply (0 = none). */
static int handle(const sb_msg *m, client_t *c, int pid, sb_reply *rep, int *notify, int *is_sub) {
    *notify = 0; *is_sub = 0;
    memset(rep, 0, sizeof(*rep));
    rep->counter = m->counter;
    const int type = m->type, role = (int)m->role;
    if (type < SB_MT_TELEMETRY || type > SB_MT_STATS) return SB_ST_BAD_TYPE;
    if (role < SB_ROLE_EDGE || role > SB_ROLE_HARNESS) return SB_ST_BAD_ROLE;
    if (!sb_msg_verify(m, role)) return SB_ST_BAD_MAC;
    if (!replay_ok(role, m->counter)) return SB_ST_REPLAY;
    if (bound_pid[role] == 0) bound_pid[role] = pid;
    else if (bound_pid[role] != pid) return SB_ST_SPOOF;
    if (!authorised(role, type)) return SB_ST_FORBIDDEN;

    const int prio = sb_current_priority();               /* client-driven priority evidence */
    S.served_prio[role] = prio;
    if (!prio_logged[role]) {
        prio_logged[role] = 1;
        printf("[BROKER] CLIENT_DRIVEN_PRIORITY role=%s served_at_prio=%d (broker base prio %d)\n",
               role_names[role], prio, PRIO_BROKER);
    }
    switch (type) {
    case SB_MT_TELEMETRY: {
        int physics;
        if (!telemetry_ok(&m->u.tel, &physics)) return physics ? SB_ST_PHYSICS : SB_ST_RANGE;
        latest = m->u.tel; have_latest = 1;
        *notify = SB_TOPIC_TELEMETRY;
        return SB_ST_OK;
    }
    case SB_MT_FETCH_TELEMETRY:
        if (!have_latest) return SB_ST_EMPTY;
        rep->u.tel = latest;
        return SB_ST_OK;
    case SB_MT_SUBSCRIBE: {
        const int topic = (int)m->u.sub.topic;
        if (!((topic == SB_TOPIC_COMMANDS && role == SB_ROLE_EDGE) ||
              (topic == SB_TOPIC_TELEMETRY && role == SB_ROLE_TELEMETRY))) return SB_ST_FORBIDDEN;
        if (!c) return SB_ST_RANGE;
        c->topic = topic;
#ifdef __QNXNTO__
        c->ev = m->u.sub.ev;
#endif
        snprintf(c->path, sizeof(c->path), "%s", m->u.sub.path);
        *is_sub = 1;
        printf("[BROKER] SUBSCRIBE role=%s topic=%s pid=%d (MsgDeliverEvent target registered)\n",
               role_names[role], topic == SB_TOPIC_COMMANDS ? "commands" : "telemetry", pid);
        return SB_ST_OK;
    }
    case SB_MT_POST_COMMAND:
        if (m->u.cmd.kind != SB_CMD_FAULT_ARM_OC || !IN(m->u.cmd.param_ms, 100u, 5000u)) return SB_ST_RANGE;
        if (cmd_head - cmd_tail < 16) cmdq[cmd_head++ % 16] = m->u.cmd;
        *notify = SB_TOPIC_COMMANDS;
        return SB_ST_OK;
    case SB_MT_FETCH_COMMAND:
        if (cmd_head == cmd_tail) return SB_ST_EMPTY;
        rep->u.cmd = cmdq[cmd_tail++ % 16];
        return SB_ST_OK;
    case SB_MT_STATS:
        rep->u.st = S;
        return SB_ST_OK;
    }
    return SB_ST_BAD_TYPE;
}

static void account(int st, int64_t t0) {
    S.count[st]++;
    const float ms = (float)((sb_now_us() - t0) / 1000.0);
    if (ms > S.max_service_ms) S.max_service_ms = ms;
    if (st != SB_ST_OK && st != SB_ST_EMPTY && S.count[st] <= 3)
        printf("[BROKER] REJECT reason=%s (total %u)\n", sb_status_name(st), S.count[st]);
}

static void notify_topic(int topic) {
    for (int i = 0; i < MAXC; i++) {
        if (!C[i].used || C[i].topic != topic) continue;
#ifdef __QNXNTO__
        if (MsgDeliverEvent(C[i].sub_rcvid, &C[i].ev) == -1) {
            if (errno == ESRCH) C[i].topic = 0;      /* client gone */
            continue;
        }
#else
        int fd = socket(AF_UNIX, SOCK_DGRAM, 0);
        struct sockaddr_un a; memset(&a, 0, sizeof(a));
        a.sun_family = AF_UNIX;
        snprintf(a.sun_path, sizeof(a.sun_path), "%s", C[i].path);
        int32_t pkt[2] = { SB_PC_EVENT, topic };
        if (fd >= 0) { sendto(fd, pkt, sizeof(pkt), 0, (struct sockaddr *)&a, sizeof(a)); close(fd); }
#endif
        S.events_delivered++;
    }
}

int broker_main(int argc, char **argv) {
    setvbuf(stdout, NULL, _IOLBF, 0);
    const char *mode = argc > 1 ? argv[1] : "resolved";
    struct sigaction sa; memset(&sa, 0, sizeof(sa));
    sa.sa_handler = on_sig;                     /* no SA_RESTART: MsgReceive returns EINTR */
    ::sigaction(SIGTERM, &sa, NULL);
    ::sigaction(SIGINT, &sa, NULL);
    signal(SIGPIPE, SIG_IGN);
    sb_rt_thread(PRIO_BROKER, "ipc_broker");
    if (sb_crypto_selftest() != 0) { puts("[BROKER] HMAC self-test FAILED"); return 1; }

#ifdef __QNXNTO__
    name_attach_t *att = name_attach(NULL, SB_BROKER_NAME, 0);
    if (!att) { perror("name_attach"); return 1; }
    printf("[BROKER] platform=%s transport=QNX_NATIVE name=%s chid=%d (MsgReceive/MsgReply)\n",
           sb_platform(), SB_BROKER_NAME, att->chid);
    union { struct _pulse pulse; uint16_t type; sb_msg msg; } buf;
    while (running) {
        struct _msg_info info;
        const int rcvid = MsgReceive(att->chid, &buf, sizeof(buf), &info);
        if (rcvid == -1) { if (errno == EINTR) continue; perror("MsgReceive"); break; }
        if (rcvid == 0) {                                     /* pulse */
            if (buf.pulse.code == _PULSE_CODE_DISCONNECT) {
                client_drop(buf.pulse.scoid);
                ConnectDetach(buf.pulse.scoid);               /* mandatory server-side cleanup */
            }
            continue;
        }
        if (buf.type == _IO_CONNECT) {                        /* from name_open() */
            client_get(info.scoid, info.pid, 1);
            MsgReply(rcvid, EOK, NULL, 0);
            continue;
        }
        if (buf.type > _IO_BASE && buf.type <= _IO_MAX) { MsgError(rcvid, ENOSYS); continue; }
        const int64_t t0 = sb_now_us();
        sb_reply rep; int notify, is_sub, st;
        client_t *c = client_get(info.scoid, info.pid, 1);
        if (info.msglen < static_cast<decltype(info.msglen)>(sizeof(sb_msg))) { memset(&rep, 0, sizeof(rep)); st = SB_ST_BAD_TYPE; notify = is_sub = 0; }
        else st = handle(&buf.msg, c, info.pid, &rep, &notify, &is_sub);
        if (is_sub && c) c->sub_rcvid = rcvid;               /* kept for later MsgDeliverEvent */
        rep.status = st;
        sb_reply_sign(&rep);
        if (MsgReply(rcvid, EOK, &rep, sizeof(rep)) == -1) perror("MsgReply");
        account(st, t0);
        if (notify) notify_topic(notify);
    }
    name_detach(att, 0);
#else
    char path[108];
    snprintf(path, sizeof(path), "%s/sbqnx_%s.sock", sb_run_dir(), SB_BROKER_NAME);
    int lfd = socket(AF_UNIX, SOCK_STREAM, 0);
    struct sockaddr_un a; memset(&a, 0, sizeof(a));
    a.sun_family = AF_UNIX;
    snprintf(a.sun_path, sizeof(a.sun_path), "%s", path);
    unlink(path);
    if (lfd < 0 || bind(lfd, (struct sockaddr *)&a, sizeof(a)) != 0 || listen(lfd, 16) != 0) {
        perror("broker bind"); return 1;
    }
    printf("[BROKER] platform=%s transport=UNIX_SOCKET_TEST_FALLBACK (NOT QNX)\n", sb_platform());
    while (running) {
        struct pollfd p[MAXC + 1]; int n = 0;
        p[n].fd = lfd; p[n].events = POLLIN; n++;
        for (int i = 0; i < MAXC; i++) if (C[i].used) { p[n].fd = C[i].id; p[n].events = POLLIN; n++; }
        if (poll(p, n, 200) <= 0) continue;
        if (p[0].revents & POLLIN) {
            int cfd = accept(lfd, NULL, NULL);
            if (cfd >= 0) {
                int pid = 0;
#ifdef SO_PEERCRED
                struct ucred cr; socklen_t cl = sizeof(cr);
                if (getsockopt(cfd, SOL_SOCKET, SO_PEERCRED, &cr, &cl) == 0) pid = cr.pid;
#endif
                client_get(cfd, pid, 1);
            }
        }
        for (int k = 1; k < n; k++) {
            if (!(p[k].revents & (POLLIN | POLLHUP))) continue;
            const int fd = p[k].fd;
            client_t *c = client_get(fd, 0, 0);
            sb_msg m; size_t got = 0; int dead = 0;
            while (got < sizeof(m)) {
                ssize_t r = recv(fd, (char *)&m + got, sizeof(m) - got, 0);
                if (r <= 0) { if (r < 0 && errno == EINTR) continue; dead = 1; break; }
                got += (size_t)r;
            }
            if (dead) { client_drop(fd); close(fd); continue; }   /* == _PULSE_CODE_DISCONNECT */
            const int64_t t0 = sb_now_us();
            sb_reply rep; int notify, is_sub;
            const int st = handle(&m, c, c ? c->pid : 0, &rep, &notify, &is_sub);
            rep.status = st;
            sb_reply_sign(&rep);
            send(fd, &rep, sizeof(rep), MSG_NOSIGNAL);
            account(st, t0);
            if (notify) notify_topic(notify);
        }
    }
    close(lfd); unlink(path);
#endif
    printf("[BROKER] SUMMARY mode=%s accepted=%u bad_mac=%u replay=%u spoof=%u forbidden=%u range=%u "
           "physics=%u bad_role=%u bad_type=%u disconnects_handled=%u events_delivered=%u max_service_ms=%.3f\n",
           mode, S.count[SB_ST_OK], S.count[SB_ST_BAD_MAC], S.count[SB_ST_REPLAY], S.count[SB_ST_SPOOF],
           S.count[SB_ST_FORBIDDEN], S.count[SB_ST_RANGE], S.count[SB_ST_PHYSICS], S.count[SB_ST_BAD_ROLE],
           S.count[SB_ST_BAD_TYPE], S.disconnects, S.events_delivered, S.max_service_ms);
    printf("[BROKER] CLIENT_DRIVEN_PRIORITY_SUMMARY edge=%d telemetry=%d harness=%d\n",
           S.served_prio[SB_ROLE_EDGE], S.served_prio[SB_ROLE_TELEMETRY], S.served_prio[SB_ROLE_HARNESS]);
    const char *d = getenv("SB_LOG_DIR");
    char rp[256];
    snprintf(rp, sizeof(rp), "%s/%s_broker.res", (d && *d) ? d : "/tmp/sbqnx_logs", mode);
    FILE *f = fopen(rp, "w");
    if (f) {
        fprintf(f, "accepted=%u\nbad_mac=%u\nreplay=%u\nforbidden=%u\nrange=%u\nphysics=%u\nbad_role=%u\n"
                   "disconnects=%u\nevents=%u\nprio_edge=%d\nprio_telemetry=%d\nprio_harness=%d\nservice_ms=%.3f\n",
                S.count[SB_ST_OK], S.count[SB_ST_BAD_MAC], S.count[SB_ST_REPLAY], S.count[SB_ST_FORBIDDEN],
                S.count[SB_ST_RANGE], S.count[SB_ST_PHYSICS], S.count[SB_ST_BAD_ROLE], S.disconnects,
                S.events_delivered, S.served_prio[SB_ROLE_EDGE], S.served_prio[SB_ROLE_TELEMETRY],
                S.served_prio[SB_ROLE_HARNESS], S.max_service_ms);
        fclose(f);
    }
    return 0;
}
