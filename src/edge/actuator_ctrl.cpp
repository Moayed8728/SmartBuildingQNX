/*
 * actuator_ctrl.c -- MEMBER 2: Hard Real-Time Actuator & Safety Lead (P1)
 *
 * Actuators of the case study [CS Fig.1, Eqs.(1),(6),(7), Sec.III]:
 *   - 10 HVAC units, u_{t,z} continuously 0..100 % of 12.6 kW (COP 3.38)
 *   - battery inverter P^bat, |P^bat| <= 0.5C = 150 kW, SOC 20..90 %
 *
 * Tasks:
 *   safety_actuator (prio 62, highest app priority, D = 10 ms): reacts to
 *     BMS over-current / zone over-temperature pulses.
 *   actuator_output (prio 57, T = 50 ms, D = 20 ms): applies the control
 *     table to the HVAC units and the inverter.
 *   watchdog (prio 61, T = 100 ms): heartbeats, starved safety events,
 *     safety invariant; independent fail-safe path (battery contactor).
 *
 * The shared control table is written by the optimization controller (prio 20) and by the safety
 * task (prio 62). Its lock is the ONLY thing that differs between modes:
 *   race      : no lock          -> CP1 lost update of the safety trip
 *   inversion : PTHREAD_PRIO_NONE-> CP2 unbounded priority inversion
 *   resolved  : PTHREAD_PRIO_INHERIT -> bounded blocking, deadline met
 * WCET evidence: CLOCK_THREAD_CPUTIME_ID per job + max critical sections.
 */
#include "edge.hpp"
#include <math.h>
#include <stdio.h>
#include <string.h>

void ctrl_init(void) {
    memset(&g.ctrl, 0, sizeof(g.ctrl));
    atomic_store(&g.trip_latched_snapshot, 0);
    sb_lock_init(&g.ctrl_lock, g.mode == SB_MODE_RACE ? 0 : (g.mode == SB_MODE_INVERSION ? 1 : 2));
}

/* Called by the optimization controller once per 15-min plan (prio 20). Check-then-act on the
 * trip flag: correct only if the whole sequence is atomic. */
void ctrl_commit_plan(const float u[CS_ZONES], float p_bat_kw) {
    sb_lock_take(&g.ctrl_lock);
    const int64_t t_lock = sb_now_us();
    sb_trace(TR_OPT_CS_ENTER, "controller enters ctrl CS");
    const int trip_seen = g.ctrl.trip;                 /* check */
    fi_critical_instant();                             /* worst-case phasing for the test */
    for (int z = 0; z < CS_ZONES; z++)                 /* act */
        if (!g.ctrl.zone_override[z]) g.ctrl.u[z] = u[z];
    g.ctrl.p_bat_kw = trip_seen ? 0.0f : p_bat_kw;
    g.ctrl.source = trip_seen ? SRC_SAFETY_HOLD : SRC_CONTROLLER;
    g.ctrl.plan_seq++;
    const int64_t t_unlock = sb_now_us();
    const int eff = sb_current_priority();             /* 62 here proves the PI boost */
    if (eff > g.opt_prio_at_unlock_max) g.opt_prio_at_unlock_max = eff;
    sb_trace(TR_OPT_CS_EXIT, "controller leaves ctrl CS prio=%d", eff);
    sb_lock_give(&g.ctrl_lock);
    const double cs = (t_unlock - t_lock) / 1000.0;
    if (cs > g.opt_cs_max_ms) g.opt_cs_max_ms = cs;
}

void ctrl_view(sb_ctrl_view *v) {
    memset(v, 0, sizeof(*v));
    sb_lock_take(&g.ctrl_lock);
    memcpy(v->u, g.ctrl.u, sizeof(v->u));
    v->p_bat_cmd_kw = g.ctrl.p_bat_kw;
    v->trip = g.ctrl.trip;
    v->source = g.ctrl.source;
    v->plan_seq = g.ctrl.plan_seq;
    sb_lock_give(&g.ctrl_lock);
    pthread_mutex_lock(&g.opt.m);
    memcpy(v->t_set, g.opt.t_set, sizeof(v->t_set));
    memcpy(v->t_lo, g.opt.t_lo, sizeof(v->t_lo));
    memcpy(v->t_hi, g.opt.t_hi, sizeof(v->t_hi));
    v->peak_kw = g.opt.peak_ref_kw;
    pthread_mutex_unlock(&g.opt.m);
    building_stats ps;
    building_get_stats(&ps);
    v->cost_jpy = (float)ps.cost_jpy;
    v->grid_kwh = (float)ps.grid_kwh;
    v->avg_ppd = ps.ppd_n ? (float)(ps.ppd_sum / ps.ppd_n) : 0.0f;   /* average PPD % */
}

/* ------------------------------------------------------- safety task */
void *safety_thread(void *arg) {
    (void)arg;
    sb_rt_thread(PRIO_SAFETY, "safety_actuator");
    for (;;) {
        int code = 0, value = 0;
        if (sb_chan_recv(&g.safety_chan, &code, &value) != 0 || code == SB_PC_QUIT) break;
        const int64_t release = atomic_load(&g.irq_time_us);
        const int64_t start = sb_now_us(), c0 = sb_thread_cpu_us();
        sb_trace(TR_SAFETY_START, "safety wakes code=%d", code);

        sb_lock_take(&g.ctrl_lock);                        /* may block: CP2 */
        const int64_t locked = sb_now_us();
        sb_trace(TR_SAFETY_LOCKED, "safety owns ctrl table");
        if (code == SB_PC_ANOMALY_OC) {
            g.ctrl.trip = 1;
            atomic_store(&g.trip_latched_snapshot, 1); /* coherent watchdog observation */
            g.ctrl.p_bat_kw = 0.0f;                        /* safe state: inverter to 0 kW */
            g.ctrl.source = SRC_SAFETY;
            g.ctrl.trip_time_us = locked;
        } else if (code == SB_PC_ZONE_OVERTEMP && value >= 0 && value < CS_ZONES) {
            g.ctrl.zone_override[value] = 1;
            g.ctrl.u[value] = 1.0f;                        /* full cooling, Eq.(7) u = 100 % */
            g.ctrl.zone_override_us[value] = locked;
        }
        sb_lock_give(&g.ctrl_lock);

        /* Direct actuation path: do not wait for the next actuator_output period. */
        if (code == SB_PC_ANOMALY_OC) building_set_bat_cmd(0.0, sb_now_us());
        else if (code == SB_PC_ZONE_OVERTEMP) building_set_hvac_zone(value, 1.0f, sb_now_us());
        const int64_t end = sb_now_us();
        if (code == SB_PC_ANOMALY_OC) atomic_store(&g.safety_pending_us, 0);
        sb_trace(TR_SAFETY_DONE, "safe state applied");

        const double block = (locked - start) / 1000.0;
        if (block > g.safety_block_max_ms) g.safety_block_max_ms = block;
        sb_task_job(&g.st_safety, release > 0 ? release : start, start, end, sb_thread_cpu_us() - c0);
        printf("[SAFETY] mode=%s event=%s response_ms=%.3f blocked_ms=%.3f deadline_ms=%.0f %s\n",
               sb_mode_name(g.mode), code == SB_PC_ANOMALY_OC ? "BATTERY_OVERCURRENT" : "ZONE_OVERTEMP",
               (end - (release > 0 ? release : start)) / 1000.0, block, D_SAFETY_MS,
               (end - (release > 0 ? release : start)) / 1000.0 > D_SAFETY_MS ? "DEADLINE_MISS" : "met");
    }
    return NULL;
}

/* --------------------------------------------------- actuator output */
void *actuator_output_thread(void *arg) {
    (void)arg;
    sb_rt_thread(PRIO_ACT_OUTPUT, "actuator_out");
    int64_t next = sb_now_us() + T_ACT_MS * 1000;
    while (atomic_load(&g.running)) {
        sb_sleep_until_us(next);
        const int64_t release = next;
        next += T_ACT_MS * 1000;
        const int64_t start = sb_now_us(), c0 = sb_thread_cpu_us();
        const int fault = building_fault_active(start);
        float u[CS_ZONES], p_bat;
        int trip, lost = 0;

        sb_lock_take(&g.ctrl_lock);
        /* Safety invariant monitor: a latched trip must own the battery set-point. */
        if (g.ctrl.trip && g.ctrl.source == SRC_CONTROLLER && g.ctrl.lost_seen_seq != g.ctrl.plan_seq) {
            g.ctrl.lost_seen_seq = g.ctrl.plan_seq;
            lost = 1;
        }
        if (g.ctrl.trip && !fault && start - g.ctrl.trip_time_us > TRIP_HOLD_MS * 1000) {
            g.ctrl.trip = 0;                               /* fault cleared: release trip */
            atomic_store(&g.trip_latched_snapshot, 0);
            g.ctrl.source = SRC_SAFETY_HOLD;
        }
        for (int z = 0; z < CS_ZONES; z++)
            if (g.ctrl.zone_override[z] && start - g.ctrl.zone_override_us[z] > 2000000)
                g.ctrl.zone_override[z] = 0;
        memcpy(u, g.ctrl.u, sizeof(u));
        p_bat = g.ctrl.p_bat_kw;
        trip = g.ctrl.trip;
        sb_lock_give(&g.ctrl_lock);

        if (lost) {
            atomic_fetch_add(&g.lost_overrides, 1);
            sb_trace(TR_LOST_OVERRIDE, "LOST safety override");
            printf("[ACTUATOR] mode=%s LOST_SAFETY_OVERRIDE: optimization controller overwrote battery trip, P_bat_cmd=%.1f kW during over-current\n",
                   sb_mode_name(g.mode), p_bat);
        }
        building_set_hvac(u, start);                          /* 10 HVAC actuators, Eq.(7) */
        building_set_bat_cmd(p_bat, start);                   /* inverter, Eq.(1),(4) */
        if (!trip && !fault && building_contactor_open()) building_close_contactor(start);
        const int64_t end = sb_now_us();
        atomic_store(&g.hb_act, end);
        sb_task_job(&g.st_act, release, start, end, sb_thread_cpu_us() - c0);
    }
    return NULL;
}

/* ----------------------------------------------------------- watchdog */
void *watchdog_thread(void *arg) {
    (void)arg;
    sb_rt_thread(PRIO_WATCHDOG, "watchdog");
    int64_t next = sb_now_us() + T_WATCHDOG_MS * 1000;
    int64_t overcurrent_since = 0, last_pending_alarm = 0;
    int stale_latched[4] = {0};
    while (atomic_load(&g.running)) {
        sb_sleep_until_us(next);
        const int64_t release = next;
        next += T_WATCHDOG_MS * 1000;
        const int64_t now = sb_now_us(), c0 = sb_thread_cpu_us();

        /* 1) heartbeats of periodic tasks (stale after 3 periods) */
        const int64_t hb[4] = { atomic_load(&g.hb_sampler), atomic_load(&g.hb_act),
                                atomic_load(&g.hb_opt), atomic_load(&g.hb_pub) };
        const int64_t lim[4] = { 3LL * T_SAMPLER_MS * 1000, 3LL * T_ACT_MS * 1000,
                                 3LL * T_OPT_MS * 1000, 3LL * T_PUBLISHER_MS * 1000 };
        static const char *nm[4] = { "sensor_sampler", "actuator_out", "opt_controller", "publisher" };
        for (int i = 0; i < 4; i++) {
            const int stale = now - hb[i] > lim[i];
            if (stale && !stale_latched[i]) {
                atomic_fetch_add(&g.wd_heartbeat, 1);
                printf("[WATCHDOG] HEARTBEAT_STALE task=%s age_ms=%.1f\n", nm[i], (now - hb[i]) / 1000.0);
            }
            stale_latched[i] = stale;
        }
        /* 2) safety event pending too long -> starved (priority inversion) */
        const int64_t pend = atomic_load(&g.safety_pending_us);
        if (pend > 0 && (now - pend) / 1000.0 > WD_SAFETY_STARVED_MS && pend != last_pending_alarm) {
            last_pending_alarm = pend;
            atomic_fetch_add(&g.wd_starved, 1);
            sb_trace(TR_WATCHDOG, "safety starved -> contactor open");
            building_open_contactor(now);                     /* independent fail-safe path */
            printf("[WATCHDOG] SAFETY_TASK_STARVED pending_ms=%.1f -> independent contactor OPEN\n",
                   (now - pend) / 1000.0);
        }
        /* 3) invariant: trip latched but over-current still flowing */
        if (atomic_load(&g.trip_latched_snapshot) && building_abs_current_a(now) > AS_BAT_IMAX_A) { /* atomic mirror: safe in resolved mode */
            if (!overcurrent_since) overcurrent_since = now;
            if ((now - overcurrent_since) / 1000.0 >= WD_INVARIANT_MS) {
                atomic_fetch_add(&g.wd_invariant, 1);
                building_open_contactor(now);
                printf("[WATCHDOG] SAFETY_INVARIANT_VIOLATED over-current with trip latched for %.0f ms -> contactor OPEN\n",
                       (now - overcurrent_since) / 1000.0);
                overcurrent_since = 0;
            }
        } else {
            overcurrent_since = 0;
        }
        const int64_t end = sb_now_us();
        sb_task_job(&g.st_wd, release, now, end, sb_thread_cpu_us() - c0);
    }
    return NULL;
}

/* Carli et al. (2020) Sec.5.1-5.2: 36m2 lab, 3 FCUs, delta_h=2 min.
 * THIS QNX timer/priority is an assignment adaptation, not a paper RTOS task.
 * Watari EMS sends a zone-0 HVAC power budget, Carli local MPC selects the
 * scalar fan speed u(k); same value drives all three COTS fan-coil actuators.
 */
void *carli_fcu_controller_thread(void *arg) {
    (void)arg;
    sb_rt_thread(PRIO_CARLI_FCU, "carli_fcu_control");
    int64_t next = sb_now_us() + T_CARLI_FCU_MS * 1000;
    while (atomic_load(&g.running)) {
        sb_sleep_until_us(next);
        const int64_t release = next;
        next += T_CARLI_FCU_MS * 1000;
        if (!atomic_load(&g.running)) break;
        const int64_t start = sb_now_us(), c0 = sb_thread_cpu_us();
        building_carli_local_tick(start);
        const int64_t end = sb_now_us();
        sb_task_job(&g.st_carli_fcu, release, start, end, sb_thread_cpu_us() - c0);
    }
    return NULL;
}
