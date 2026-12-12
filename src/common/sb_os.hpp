/*
 * sb_os.h -- thin OS layer. On QNX Neutrino every primitive is the native one
 * (channels, pulses, name_attach/name_open, MsgSend/MsgReceive/MsgReply,
 * MsgDeliverEvent, ThreadCtl runmask, TraceEvent). A POSIX fallback exists
 * ONLY so the logic can be unit-tested on a Linux PC; it is never timing
 * evidence and the program prints "NOT QNX" when it is used.
 */
#ifndef SB_OS_H
#define SB_OS_H

#include <stdint.h>
#include <stddef.h>
#include <pthread.h>

int64_t sb_now_us(void);                 /* CLOCK_MONOTONIC */
int64_t sb_thread_cpu_us(void);          /* CLOCK_THREAD_CPUTIME_ID, -1 if unavailable */
void    sb_sleep_ms(unsigned ms);
void    sb_sleep_until_us(int64_t abs_us);
void    sb_busy_us(int64_t us);          /* CPU-bound work for a bounded time */

/* SCHED_FIFO + thread name + optional pin to CPU 0 (set SB_NO_PIN=1 to
 * disable pinning and observe how multi-core masks priority inversion). */
int  sb_rt_thread(int priority, const char *name);
int  sb_current_priority(void);
void sb_trace(int code, const char *fmt, ...);   /* TraceEvent user string */
const char *sb_platform(void);
const char *sb_mode_name(int mode);
int  sb_parse_mode(const char *s);

/* Mutex with an explicit protocol. protocol: 0 = none (no lock at all),
 * 1 = PTHREAD_PRIO_NONE, 2 = PTHREAD_PRIO_INHERIT. */
typedef struct { pthread_mutex_t m; int enabled; } sb_lock;
int  sb_lock_init(sb_lock *l, int protocol);
void sb_lock_take(sb_lock *l);
void sb_lock_give(sb_lock *l);
int  sb_cond_init_monotonic(pthread_cond_t *c);
int  sb_cond_wait_until(pthread_cond_t *c, pthread_mutex_t *m, int64_t abs_us);

/* -------- Local pulse channel (QNX: ChannelCreate + side-channel coid) ---- */
typedef struct {
    int  chid, coid;          /* QNX */
    int  fd;                  /* POSIX datagram socket */
    char path[108];
} sb_chan;
int  sb_chan_create(sb_chan *c, const char *tag, int private_channel);
void sb_chan_destroy(sb_chan *c);
int  sb_chan_send(sb_chan *c, int priority, int code, int value); /* MsgSendPulse to own channel */
int  sb_chan_recv(sb_chan *c, int *code, int *value);             /* MsgReceivePulse */

/* -------- Cross-process named pulse sink / sender (name_attach/name_open) - */
typedef struct { void *attach; int chid; int fd; char path[108]; } sb_sink;
int  sb_sink_open(sb_sink *s, const char *name);
int  sb_sink_recv(sb_sink *s, int *code, int *value);  /* handles _IO_CONNECT + disconnect */
void sb_sink_close(sb_sink *s);
typedef struct { int coid; int fd; char path[108]; } sb_pulse_tx;
int  sb_pulse_tx_open(sb_pulse_tx *t, const char *name);
int  sb_pulse_tx_send(sb_pulse_tx *t, int priority, int code, int value);
void sb_pulse_tx_close(sb_pulse_tx *t);

/* -------- Periodic timer (QNX: timer_create(CLOCK_MONOTONIC, SIGEV_PULSE)) */
typedef struct { sb_chan *chan; int64_t period_us, next_us; void *timer; int qnx_timer; } sb_ptimer;
int  sb_ptimer_start(sb_ptimer *t, sb_chan *chan, int priority, unsigned period_ms);
/* Blocks until the next release. Returns the INTENDED release time (us), or
 * -1 if a QUIT pulse arrived. Release jitter = actual wake - intended. */
int64_t sb_ptimer_wait(sb_ptimer *t);
void sb_ptimer_stop(sb_ptimer *t);

const char *sb_run_dir(void);

#endif
