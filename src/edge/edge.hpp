/*
 * edge.h -- shared state of Process 1 (edge_node): sensor_node (Member 1),
 * actuator_ctrl + watchdog (Member 2), the case study's optimization controller
 * with its two estimators [CS Fig.2], and the
 * fault-injection hook configured by Member 4's harness.
 */
#ifndef SB_EDGE_H
#define SB_EDGE_H

#include "sb_atomic_compat.hpp"
#include <pthread.h>
#include "sb_config.hpp"
#include "sb_os.hpp"
#include "sb_proto.hpp"
#include "sb_timing.hpp"
#include "building_model.hpp"

/* ---------------- Ring buffer (Member 1 producer) ---------------------- */
#define RING_N 32
typedef struct {
    sb_frame slot[RING_N];
    uint32_t written;              /* total frames produced */
    pthread_mutex_t m;             /* PTHREAD_PRIO_INHERIT in every mode */
    pthread_cond_t  cv;            /* "new frame" -> optimization controller, publisher */
} sb_ring;
void ring_init(sb_ring *r);
void ring_push(sb_ring *r, const sb_frame *f);
int  ring_latest(sb_ring *r, sb_frame *out);
int  ring_wait_newer(sb_ring *r, uint32_t seen, sb_frame *out, int64_t abs_deadline_us);

/* ---------------- Shared control table (the contended resource) -------- */
enum { SRC_CONTROLLER = 0, SRC_SAFETY = 1, SRC_SAFETY_HOLD = 2 };
typedef struct {
    float    u[CS_ZONES];          /* HVAC manipulated variable u_{t,z} [CS Eq.(7)] */
    float    p_bat_kw;             /* inverter set-point P^bat [CS Eq.(1),(4)] */
    uint8_t  trip;                 /* battery over-current trip latched by safety */
    uint8_t  source;               /* who wrote p_bat last */
    uint8_t  zone_override[CS_ZONES];
    int64_t  trip_time_us, zone_override_us[CS_ZONES];
    uint32_t plan_seq, lost_seen_seq;
} sb_ctrl_table;

typedef struct {                   /* optimization controller outputs for publisher/sensor context */
    pthread_mutex_t m;
    float t_set[CS_ZONES], t_lo[CS_ZONES], t_hi[CS_ZONES];
    float cost_fc_jpy, peak_ref_kw, compute_ms, p_bat_plan;
    int   valid;
} sb_opt_view;

/* ---------------- Process-wide state ----------------------------------- */
typedef struct {
    sb_mode mode;
    atomic_int running;
    int64_t t_start_us;
    sb_ring ring;
    sb_lock ctrl_lock;             /* none / PRIO_NONE / PRIO_INHERIT by mode */
    sb_ctrl_table ctrl;
    sb_opt_view opt;
    sb_chan irq_chan, safety_chan, sampler_chan, cmd_chan;
    sb_pulse_tx diag_tx;           /* to Process 3 diagnostics worker */
    pthread_mutex_t diag_m;
    /* timing */
    sb_task_stats st_sampler, st_irq, st_safety, st_act, st_wd, st_pub, st_opt, st_cmd;
    sb_task_stats st_carli_fcu; /* [CA Sec.5.2] 2-minute virtual local pilot control */
    /* evidence counters */
    atomic_int lost_overrides, injections, wd_starved, wd_invariant, wd_heartbeat;
    atomic_int trip_latched_snapshot; /* [ASSIGNMENT] race-free watchdog mirror of g.ctrl.trip; NOT a paper sensor */
    atomic_int sensor_faults, overtemp_events, pub_ok, pub_rejected, pub_physics_rej,
               tamper_sent, reply_mac_fail, commands_rx;
    atomic_llong irq_time_us, safety_pending_us, fi_time_us;
    atomic_llong hb_sampler, hb_act, hb_opt, hb_pub;
    double safety_block_max_ms, opt_cs_max_ms;
    int opt_prio_at_unlock_max;     /* shows the PTHREAD_PRIO_INHERIT boost on QNX */
} sb_edge;

extern sb_edge g;

/* fault_injection.c (Member 4 harness hook running inside P1) */
void fi_arm(int duration_ms);
void fi_critical_instant(void);

/* actuator_ctrl.c (Member 2) */
void  ctrl_init(void);
void  ctrl_commit_plan(const float u[CS_ZONES], float p_bat_kw);
void  ctrl_view(sb_ctrl_view *v);
void *safety_thread(void *);
void *actuator_output_thread(void *);
void *watchdog_thread(void *);
void *carli_fcu_controller_thread(void *);

/* sensor_node.c (Member 1) */
void *sampler_thread(void *);
void *bms_irq_thread(void *);
void *publisher_thread(void *);

/* optimization_controller.c [CS Fig.2] (owned by Member 2) */
void *optimization_controller_thread(void *);
void  optimization_controller_init(double t_now_h);

/* edge_node.c */
void *edge_cmd_thread(void *);

#endif
