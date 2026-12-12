#include "sb_os.hpp"
#include "sb_config.hpp"
#include <errno.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <sched.h>
#include <signal.h>  /* struct sigevent and QNX SIGEV_PULSE_INIT */
#include <unistd.h>

#ifdef __QNXNTO__
#include <sys/neutrino.h>
#include <sys/dispatch.h>
#include <sys/iomsg.h>
#include <sys/siginfo.h>
#include <sys/trace.h>
#else
#include <sys/socket.h>
#include <sys/un.h>
#include <fcntl.h>
#include <poll.h>
#endif

int64_t sb_now_us(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000000LL + t.tv_nsec / 1000;
}

int64_t sb_thread_cpu_us(void) {
#ifdef CLOCK_THREAD_CPUTIME_ID
    struct timespec t;
    if (clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t) == 0)
        return (int64_t)t.tv_sec * 1000000LL + t.tv_nsec / 1000;
#endif
    return -1;
}

void sb_sleep_ms(unsigned ms) {
    struct timespec t = { (time_t)(ms / 1000), (long)(ms % 1000) * 1000000L };
    while (nanosleep(&t, &t) != 0 && errno == EINTR) {}
}

void sb_sleep_until_us(int64_t abs_us) {
    struct timespec t = { (time_t)(abs_us / 1000000), (long)(abs_us % 1000000) * 1000L };
    while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &t, NULL) == EINTR) {}
}

void sb_busy_us(int64_t us) {
    const int64_t end = sb_now_us() + us;
    volatile uint32_t acc = 0;
    while (sb_now_us() < end)
        for (int i = 0; i < 500; i++) acc = acc * 1664525u + 1013904223u;
    (void)acc;
}

const char *sb_platform(void) {
#ifdef __QNXNTO__
    return "QNX_NEUTRINO";
#else
    return "POSIX_TEST_FALLBACK_NOT_QNX";
#endif
}

const char *sb_mode_name(int mode) {
    switch (mode) {
        case SB_MODE_RACE: return "race";
        case SB_MODE_INVERSION: return "inversion";
        case SB_MODE_RESOLVED: return "resolved";
        default: return "unknown";
    }
}

int sb_parse_mode(const char *s) {
    if (!s) return -1;
    if (!strcmp(s, "race")) return SB_MODE_RACE;
    if (!strcmp(s, "inversion")) return SB_MODE_INVERSION;
    if (!strcmp(s, "resolved")) return SB_MODE_RESOLVED;
    return -1;
}

const char *sb_run_dir(void) {
    const char *d = getenv("SB_RUN_DIR");
    return (d && *d) ? d : "/tmp";
}

static int pin_enabled(void) {
    const char *v = getenv("SB_NO_PIN");
    return !(v && *v == '1');
}

int sb_rt_thread(int priority, const char *name) {
    if (name) {
#if defined(__QNXNTO__) || defined(__linux__)
        char shortname[16];
        snprintf(shortname, sizeof(shortname), "%s", name);
        pthread_setname_np(pthread_self(), shortname);
#endif
    }
    if (pin_enabled()) {
#ifdef __QNXNTO__
        /* Single-core execution makes the priority experiment deterministic,
         * exactly like the paper's 2-core Atom running one EMS process [CS Sec.III]. */
        if (ThreadCtl(_NTO_TCTL_RUNMASK, (void *)(uintptr_t)0x1) == -1)
            printf("[OS] WARNING runmask failed for %s errno=%d\n", name ? name : "?", errno);
#elif defined(__linux__)
        cpu_set_t set; CPU_ZERO(&set); CPU_SET(0, &set);
        sched_setaffinity(0, sizeof(set), &set);
#endif
    }
    struct sched_param p;
    memset(&p, 0, sizeof(p));
    p.sched_priority = priority;
    int err = pthread_setschedparam(pthread_self(), SCHED_FIFO, &p);
    if (err) {
        printf("[OS] FIFO_UNAVAILABLE thread=%s prio=%d err=%d (run as root)\n",
               name ? name : "?", priority, err);
        return err;
    }
    return 0;
}

int sb_current_priority(void) {
    int policy = 0;
    struct sched_param p;
    if (pthread_getschedparam(pthread_self(), &policy, &p) != 0) return -1;
#ifdef __QNXNTO__
    return p.sched_curpriority;     /* effective priority incl. inheritance / client-driven */
#else
    return p.sched_priority;
#endif
}

void sb_trace(int code, const char *fmt, ...) {
#ifdef __QNXNTO__
    char buf[96];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    /* Visible as a user event in Momentics System Profiler (.kev). */
    (void)TraceEvent(_NTO_TRACE_INSERTUSRSTREVENT, code, buf);
#else
    (void)code; (void)fmt;
#endif
}

/* --------------------------------------------------------------- locks */
int sb_lock_init(sb_lock *l, int protocol) {
    memset(l, 0, sizeof(*l));
    l->enabled = protocol != 0;
    if (!l->enabled) return 0;
    pthread_mutexattr_t a;
    pthread_mutexattr_init(&a);
    /* QNX mutexes default to PTHREAD_PRIO_INHERIT, so the baseline must ask
     * for PTHREAD_PRIO_NONE explicitly to reproduce unbounded inversion. */
    int err = pthread_mutexattr_setprotocol(&a, protocol == 2 ? PTHREAD_PRIO_INHERIT
                                                              : PTHREAD_PRIO_NONE);
    if (err) printf("[OS] mutex protocol %d unsupported err=%d\n", protocol, err);
    err = pthread_mutex_init(&l->m, &a);
    pthread_mutexattr_destroy(&a);
    return err;
}
void sb_lock_take(sb_lock *l) { if (l->enabled) pthread_mutex_lock(&l->m); }
void sb_lock_give(sb_lock *l) { if (l->enabled) pthread_mutex_unlock(&l->m); }

int sb_cond_init_monotonic(pthread_cond_t *c) {
    pthread_condattr_t a;
    pthread_condattr_init(&a);
    pthread_condattr_setclock(&a, CLOCK_MONOTONIC);
    int err = pthread_cond_init(c, &a);
    pthread_condattr_destroy(&a);
    return err;
}

int sb_cond_wait_until(pthread_cond_t *c, pthread_mutex_t *m, int64_t abs_us) {
    struct timespec t = { (time_t)(abs_us / 1000000), (long)(abs_us % 1000000) * 1000L };
    return pthread_cond_timedwait(c, m, &t);
}

/* ------------------------------------------------------------ channels */
#ifndef __QNXNTO__
static int dgram_bind(const char *path) {
    int fd = socket(AF_UNIX, SOCK_DGRAM, 0);
    if (fd < 0) return -1;
    struct sockaddr_un a; memset(&a, 0, sizeof(a));
    a.sun_family = AF_UNIX;
    snprintf(a.sun_path, sizeof(a.sun_path), "%s", path);
    unlink(path);
    if (bind(fd, (struct sockaddr *)&a, sizeof(a)) != 0) { close(fd); return -1; }
    return fd;
}
static int dgram_send(const char *path, int code, int value) {
    int fd = socket(AF_UNIX, SOCK_DGRAM, 0);
    if (fd < 0) return -1;
    struct sockaddr_un a; memset(&a, 0, sizeof(a));
    a.sun_family = AF_UNIX;
    snprintf(a.sun_path, sizeof(a.sun_path), "%s", path);
    int32_t pkt[2] = { code, value };
    ssize_t n = sendto(fd, pkt, sizeof(pkt), 0, (struct sockaddr *)&a, sizeof(a));
    close(fd);
    return n == (ssize_t)sizeof(pkt) ? 0 : -1;
}
static int dgram_recv(int fd, int *code, int *value) {
    int32_t pkt[2];
    for (;;) {
        ssize_t n = recv(fd, pkt, sizeof(pkt), 0);
        if (n == (ssize_t)sizeof(pkt)) { *code = pkt[0]; *value = pkt[1]; return 0; }
        if (n < 0 && errno == EINTR) continue;
        return -1;
    }
}
#endif

int sb_chan_create(sb_chan *c, const char *tag, int private_channel) {
    memset(c, 0, sizeof(*c));
    c->fd = -1;
#ifdef __QNXNTO__
    unsigned flags = 0;
#ifdef _NTO_CHF_PRIVATE
    if (private_channel) flags |= _NTO_CHF_PRIVATE;   /* not connectable by other processes */
#else
    (void)private_channel;
#endif
    (void)tag;
    c->chid = ChannelCreate(flags);
    if (c->chid == -1) return -1;
    c->coid = ConnectAttach(0, 0, c->chid, _NTO_SIDE_CHANNEL, 0);
    return c->coid == -1 ? -1 : 0;
#else
    (void)private_channel;
    snprintf(c->path, sizeof(c->path), "%s/sbqnx_%d_%s.sock", sb_run_dir(), (int)getpid(), tag);
    c->fd = dgram_bind(c->path);
    return c->fd < 0 ? -1 : 0;
#endif
}

void sb_chan_destroy(sb_chan *c) {
#ifdef __QNXNTO__
    if (c->coid > 0) ConnectDetach(c->coid);
    if (c->chid > 0) ChannelDestroy(c->chid);
#else
    if (c->fd >= 0) { close(c->fd); unlink(c->path); }
#endif
}

int sb_chan_send(sb_chan *c, int priority, int code, int value) {
#ifdef __QNXNTO__
    return MsgSendPulse(c->coid, priority, code, value);
#else
    (void)priority;
    return dgram_send(c->path, code, value);
#endif
}

int sb_chan_recv(sb_chan *c, int *code, int *value) {
#ifdef __QNXNTO__
    struct _pulse p;
    for (;;) {
        if (MsgReceivePulse(c->chid, &p, sizeof(p), NULL) == -1) {
            if (errno == EINTR) continue;
            return -1;
        }
        *code = p.code;
        *value = p.value.sival_int;
        return 0;
    }
#else
    return dgram_recv(c->fd, code, value);
#endif
}

/* ---------------------------------------------- named pulse sink / tx */
int sb_sink_open(sb_sink *s, const char *name) {
    memset(s, 0, sizeof(*s));
    s->fd = -1;
#ifdef __QNXNTO__
    name_attach_t *a = name_attach(NULL, name, 0);
    if (!a) return -1;
    s->attach = a;
    s->chid = a->chid;
    return 0;
#else
    snprintf(s->path, sizeof(s->path), "%s/sbqnx_%s.sock", sb_run_dir(), name);
    s->fd = dgram_bind(s->path);
    return s->fd < 0 ? -1 : 0;
#endif
}

int sb_sink_recv(sb_sink *s, int *code, int *value) {
#ifdef __QNXNTO__
    union { struct _pulse pulse; uint16_t type; char raw[256]; } buf;
    for (;;) {
        int rcvid = MsgReceive(s->chid, &buf, sizeof(buf), NULL);
        if (rcvid == -1) { if (errno == EINTR) continue; return -1; }
        if (rcvid == 0) {
            if (buf.pulse.code == _PULSE_CODE_DISCONNECT) {
                ConnectDetach(buf.pulse.scoid);      /* free the server side connection */
                continue;
            }
            if (buf.pulse.code == _PULSE_CODE_UNBLOCK) continue;
            *code = buf.pulse.code;
            *value = buf.pulse.value.sival_int;
            return 0;
        }
        if (buf.type == _IO_CONNECT) { MsgReply(rcvid, EOK, NULL, 0); continue; }
        MsgError(rcvid, ENOSYS);
    }
#else
    return dgram_recv(s->fd, code, value);
#endif
}

void sb_sink_close(sb_sink *s) {
#ifdef __QNXNTO__
    if (s->attach) name_detach((name_attach_t *)s->attach, 0);
#else
    if (s->fd >= 0) { close(s->fd); unlink(s->path); }
#endif
}

int sb_pulse_tx_open(sb_pulse_tx *t, const char *name) {
    memset(t, 0, sizeof(*t));
    t->coid = -1;
#ifdef __QNXNTO__
    t->coid = name_open(name, 0);
    return t->coid == -1 ? -1 : 0;
#else
    snprintf(t->path, sizeof(t->path), "%s/sbqnx_%s.sock", sb_run_dir(), name);
    return access(t->path, F_OK) == 0 ? 0 : -1;
#endif
}

int sb_pulse_tx_send(sb_pulse_tx *t, int priority, int code, int value) {
#ifdef __QNXNTO__
    if (t->coid == -1) return -1;
    /* The receiving thread runs at 'priority' (QNX pulse priority semantics). */
    return MsgSendPulse(t->coid, priority, code, value);
#else
    (void)priority;
    return dgram_send(t->path, code, value);
#endif
}

void sb_pulse_tx_close(sb_pulse_tx *t) {
#ifdef __QNXNTO__
    if (t->coid != -1) name_close(t->coid);
#endif
    t->coid = -1;
}

/* ------------------------------------------------------ periodic timer */
int sb_ptimer_start(sb_ptimer *t, sb_chan *chan, int priority, unsigned period_ms) {
    memset(t, 0, sizeof(*t));
    t->chan = chan;
    t->period_us = (int64_t)period_ms * 1000;
    t->next_us = sb_now_us() + t->period_us;
#ifdef __QNXNTO__
    struct sigevent ev;
    SIGEV_PULSE_INIT(&ev, chan->coid, priority, SB_PC_TIMER, 0);
    timer_t id;
    if (timer_create(CLOCK_MONOTONIC, &ev, &id) == -1) return -1;
    struct itimerspec its;
    memset(&its, 0, sizeof(its));
    its.it_value.tv_sec = (time_t)(t->period_us / 1000000);
    its.it_value.tv_nsec = (long)(t->period_us % 1000000) * 1000L;
    its.it_interval = its.it_value;
    if (timer_settime(id, 0, &its, NULL) == -1) { timer_delete(id); return -1; }
    t->timer = (void *)(intptr_t)id;
    t->qnx_timer = 1;
#else
    (void)priority;
#endif
    return 0;
}

int64_t sb_ptimer_wait(sb_ptimer *t) {
#ifdef __QNXNTO__
    for (;;) {
        int code = 0, value = 0;
        if (sb_chan_recv(t->chan, &code, &value) != 0) return -1;
        if (code == SB_PC_QUIT) return -1;
        if (code == SB_PC_TIMER) break;
    }
#else
    /* Fallback: absolute sleep, then non-blocking check for QUIT. */
    sb_sleep_until_us(t->next_us);
    int code, value;
    int fl = fcntl(t->chan->fd, F_GETFL, 0);
    fcntl(t->chan->fd, F_SETFL, fl | O_NONBLOCK);
    while (recv(t->chan->fd, (int32_t[2]){0}, 8, 0) == 8) {
        /* drain; any packet here is a QUIT request */
        fcntl(t->chan->fd, F_SETFL, fl);
        return -1;
    }
    fcntl(t->chan->fd, F_SETFL, fl);
    (void)code; (void)value;
#endif
    const int64_t intended = t->next_us;
    t->next_us += t->period_us;
    return intended;
}

void sb_ptimer_stop(sb_ptimer *t) {
#ifdef __QNXNTO__
    if (t->qnx_timer) timer_delete((timer_t)(intptr_t)t->timer);
#endif
    t->qnx_timer = 0;
}
