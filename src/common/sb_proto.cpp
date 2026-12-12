#include "sb_proto.hpp"
#include "sb_atomic_compat.hpp"
#include "sb_config.hpp"
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <signal.h>  /* QNX SIGEV_PULSE_INIT / MsgRegisterEvent */
#include <unistd.h>
#include "sb_atomic_compat.hpp"

#ifdef __QNXNTO__
#include <sys/neutrino.h>
#include <sys/dispatch.h>
#else
#include <sys/socket.h>
#include <sys/un.h>
#endif

const char *sb_status_name(int st) {
    static const char *n[SB_ST_COUNT] = { "OK", "BAD_TYPE", "BAD_ROLE", "BAD_MAC", "REPLAY",
                                          "SPOOF", "FORBIDDEN", "RANGE", "PHYSICS", "EMPTY" };
    return (st >= 0 && st < SB_ST_COUNT) ? n[st] : "?";
}

void sb_msg_init(sb_msg *m, uint16_t type, int role) {
    memset(m, 0, sizeof(*m));      /* zero padding: MAC covers the whole struct */
    m->type = type;
    m->role = (uint32_t)role;
}

void sb_msg_sign(sb_msg *m, int role_key) {
    size_t kl; const char *k = sb_key_for_role(role_key, &kl);
    memset(m->mac, 0, sizeof(m->mac));
    uint8_t mac[32];
    sb_hmac_sha256((const uint8_t *)k, kl, m, sizeof(*m), mac);
    memcpy(m->mac, mac, 32);
}

int sb_msg_verify(const sb_msg *m, int role_key) {
    size_t kl; const char *k = sb_key_for_role(role_key, &kl);
    if (!k) return 0;
    sb_msg copy = *m;
    memset(copy.mac, 0, sizeof(copy.mac));
    uint8_t mac[32];
    sb_hmac_sha256((const uint8_t *)k, kl, &copy, sizeof(copy), mac);
    return sb_mac_equal(mac, m->mac);
}

void sb_reply_sign(sb_reply *r) {
    size_t kl; const char *k = sb_key_for_role(SB_ROLE_BROKER, &kl);
    memset(r->mac, 0, sizeof(r->mac));
    uint8_t mac[32];
    sb_hmac_sha256((const uint8_t *)k, kl, r, sizeof(*r), mac);
    memcpy(r->mac, mac, 32);
}

int sb_reply_verify(const sb_reply *r) {
    size_t kl; const char *k = sb_key_for_role(SB_ROLE_BROKER, &kl);
    sb_reply copy = *r;
    memset(copy.mac, 0, sizeof(copy.mac));
    uint8_t mac[32];
    sb_hmac_sha256((const uint8_t *)k, kl, &copy, sizeof(copy), mac);
    return sb_mac_equal(mac, r->mac);
}

double sb_eq1_residual(const sb_frame *f) {
    double hv = 0.0;
    for (int z = 0; z < CS_ZONES; z++) hv += f->p_ac_kw[z];
    return (double)f->p_grid_kw + f->p_pv_kw + f->p_bat_kw - hv - f->p_load_kw;
}

#ifndef __QNXNTO__
static int io_all(int fd, void *buf, size_t len, int sending) {
    size_t done = 0;
    while (done < len) {
        ssize_t n = sending ? send(fd, (char *)buf + done, len - done, MSG_NOSIGNAL)
                            : recv(fd, (char *)buf + done, len - done, 0);
        if (n == 0) return -1;
        if (n < 0) { if (errno == EINTR) continue; return -1; }
        done += (size_t)n;
    }
    return 0;
}
#endif

int sb_client_open(sb_client *c, const char *name, int role) {
    memset(c, 0, sizeof(*c));
    c->coid = -1; c->fd = -1; c->role = role;
#ifdef __QNXNTO__
    c->coid = name_open(name, 0);           /* opened ONCE and reused */
    return c->coid == -1 ? -1 : 0;
#else
    c->fd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (c->fd < 0) return -1;
    struct sockaddr_un a; memset(&a, 0, sizeof(a));
    a.sun_family = AF_UNIX;
    snprintf(a.sun_path, sizeof(a.sun_path), "%s/sbqnx_%s.sock", sb_run_dir(), name);
    if (connect(c->fd, (struct sockaddr *)&a, sizeof(a)) != 0) { close(c->fd); c->fd = -1; return -1; }
    return 0;
#endif
}

int sb_client_call_raw(sb_client *c, const sb_msg *m, sb_reply *r) {
#ifdef __QNXNTO__
    if (c->coid == -1) return -1;
    return MsgSend(c->coid, m, sizeof(*m), r, sizeof(*r)) == -1 ? -1 : 0;
#else
    if (c->fd < 0) return -1;
    if (io_all(c->fd, (void *)m, sizeof(*m), 1) != 0) return -1;
    return io_all(c->fd, r, sizeof(*r), 0);
#endif
}

/* One monotonic counter per role per process, shared by all connections of
 * that role. The broker checks it with an RFC 4303-style 64-entry
 * anti-replay window, so slight reordering between threads is tolerated. */
static atomic_uint role_counter[8];

int sb_client_call(sb_client *c, sb_msg *m, sb_reply *r) {
    m->role = (uint32_t)c->role;
    m->counter = atomic_fetch_add(&role_counter[c->role & 7], 1) + 1;
    c->counter = m->counter;
    sb_msg_sign(m, c->role);
    return sb_client_call_raw(c, m, r);
}

int sb_client_subscribe(sb_client *c, int topic, sb_chan *notify, int prio) {
    sb_msg m;
    sb_msg_init(&m, SB_MT_SUBSCRIBE, c->role);
    m.u.sub.topic = (uint32_t)topic;
#ifdef __QNXNTO__
    SIGEV_PULSE_INIT(&m.u.sub.ev, notify->coid, prio, SB_PC_EVENT, topic);
    /* QNX 7.1+/8.0 secure events: the server may only deliver events the
     * client explicitly registered for this connection. */
    if (MsgRegisterEvent(&m.u.sub.ev, c->coid) == -1) {
        printf("[IPC] MsgRegisterEvent failed errno=%d\n", errno);
        return -1;
    }
#else
    (void)prio;
    snprintf(m.u.sub.path, sizeof(m.u.sub.path), "%s", notify->path);
#endif
    sb_reply r;
    if (sb_client_call(c, &m, &r) != 0) return -1;
    return r.status == SB_ST_OK ? 0 : -1;
}

void sb_client_close(sb_client *c) {
#ifdef __QNXNTO__
    if (c->coid != -1) name_close(c->coid);   /* broker receives _PULSE_CODE_DISCONNECT */
#else
    if (c->fd >= 0) close(c->fd);
#endif
    c->coid = -1; c->fd = -1;
}
