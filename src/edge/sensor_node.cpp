/*
 * sensor_node.c -- MEMBER 1: Edge Sensor & Context-Awareness Lead (Process 1)
 *
 * Simulates the sensor network of the case study [CS Sec.I "environmental
 * sensors and power meters", Sec.II-B, Sec.III] using the device types of the
 * supporting article's deployment [CA Sec.5.1, Figs.3-4]:
 *   per zone z (Z = 10):
 *     multi-sensor     -> indoor temperature T^in, relative humidity, CO2
 *     occupancy sensor -> O_{t,z}
 *     multi-meter      -> HVAC power P^AC_{t,z}
 *     virtual comfort sensor -> PMV' = h1(T-T_L) + h2(psi-psi_L) [CA Eq.(13)]
 *   building:
 *     multi-meters     -> base load P^load, PV P^pv, grid P^grid [CS Eq.(1)]
 *     battery BMS      -> I^bat, V^bat; SOC by coulomb counting [CS Eq.(2)]
 *     weather API      -> outdoor T^out (JMA) [CS Sec.III] [CA Fig.1]
 *     price feed       -> xi_t (JEPX) [CS Eq.(8)]
 * with Gaussian noise, injected sensor faults (stuck-at, spike, dropout) and
 * context-aware filtering. Frames go into a ring buffer (mutex + condvar).
 * Anomalies are signalled with QNX pulses (MsgSendPulse).
 *
 * QNX primitives: timer_create(CLOCK_MONOTONIC) delivering SIGEV_PULSE,
 * MsgReceivePulse, pthread_mutex_t (PRIO_INHERIT) + pthread_cond_t,
 * MsgSendPulse (anomaly interrupts), name_open/MsgSend (publisher).
 */
#include "edge.hpp"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* ------------------------------------------------------------ ring */
void ring_init(sb_ring *r) {
    memset(r, 0, sizeof(*r));
    pthread_mutexattr_t a;
    pthread_mutexattr_init(&a);
    pthread_mutexattr_setprotocol(&a, PTHREAD_PRIO_INHERIT);
    pthread_mutex_init(&r->m, &a);
    pthread_mutexattr_destroy(&a);
    sb_cond_init_monotonic(&r->cv);
}

void ring_push(sb_ring *r, const sb_frame *f) {
    pthread_mutex_lock(&r->m);
    r->slot[r->written % RING_N] = *f;
    r->written++;
    pthread_cond_broadcast(&r->cv);
    pthread_mutex_unlock(&r->m);
}

int ring_latest(sb_ring *r, sb_frame *out) {
    pthread_mutex_lock(&r->m);
    int ok = r->written > 0;
    if (ok) *out = r->slot[(r->written - 1) % RING_N];
    pthread_mutex_unlock(&r->m);
    return ok;
}

int ring_wait_newer(sb_ring *r, uint32_t seen, sb_frame *out, int64_t abs_deadline_us) {
    pthread_mutex_lock(&r->m);
    while (r->written <= seen && atomic_load(&g.running)) {
        if (sb_cond_wait_until(&r->cv, &r->m, abs_deadline_us) != 0) break;   /* timeout */
    }
    int ok = r->written > 0;
    if (ok) *out = r->slot[(r->written - 1) % RING_N];
    pthread_mutex_unlock(&r->m);
    return ok;
}

/* ------------------------------------------------------------ noise */
static uint64_t rng_state = 0x2545F4914F6CDD1DULL;
static double urand(void) {
    rng_state ^= rng_state << 13; rng_state ^= rng_state >> 7; rng_state ^= rng_state << 17;
    return (rng_state >> 11) * (1.0 / 9007199254740992.0);
}
static double gauss(double sigma) {
    double u1 = urand(), u2 = urand();
    if (u1 < 1e-12) u1 = 1e-12;
    return sigma * sqrt(-2.0 * log(u1)) * cos(6.283185307179586 * u2);
}
static float med3(float a, float b, float c) {
    if (a > b) { float t = a; a = b; b = t; }
    if (b > c) { b = c; }
    return a > b ? a : b;
}

/* ------------------------------------------------------- sampler task */
typedef struct {
    float raw_hist[CS_ZONES][3];
    float last_raw[CS_ZONES];
    int   same_count[CS_ZONES];
    float filt[CS_ZONES], rh_filt[CS_ZONES];
    int   hot_count[CS_ZONES];
    int64_t last_alarm_us[CS_ZONES];
    double soc_est;
    unsigned k;
} sensor_ctx;

static void sense(sensor_ctx *s, const building_state *t, sb_frame *f, int64_t now) {
    memset(f, 0, sizeof(*f));
    f->t_sim_h = t->t_h;
    const unsigned k = s->k;
    double healthy_delta = 0.0; int healthy_n = 0;

    for (int z = 0; z < CS_ZONES; z++) {
        /* ---- raw sensor reading with noise and injected faults ---- */
        float raw = (float)(t->t_in[z] + gauss(0.08));
        if (z == 3 && k >= 60 && k < 100) raw = s->last_raw[z];        /* stuck-at fault */
        if (z == 7 && k > 5 && k % 37 == 0) raw += 12.0f;              /* EMI spike */
        float rh = (float)(t->rh[z] + gauss(0.8));
        if (z == 5 && k % 53 == 0) rh = NAN;                           /* dropout */

        /* ---- context-aware filtering ---- */
        s->same_count[z] = (raw == s->last_raw[z]) ? s->same_count[z] + 1 : 0;
        s->last_raw[z] = raw;
        s->raw_hist[z][k % 3] = raw;
        float m = (k < 3) ? raw : med3(s->raw_hist[z][0], s->raw_hist[z][1], s->raw_hist[z][2]);
        int fault = 0;
        if (k == 0) s->filt[z] = raw;
        if (m < 5.0f || m > 50.0f) fault = 1;                          /* plausibility */
        if (k > 0 && fabsf(m - s->filt[z]) > 2.0f) fault = 1;          /* rate limit: 90 s of building time */
        if (s->same_count[z] >= 8) fault = 1;                          /* stuck sensor */
        if (fault) {
            f->fault_mask |= 1u << z;
        } else {
            healthy_delta += m - s->filt[z]; healthy_n++;
            s->filt[z] = m;
        }
        if (!isnan(rh)) s->rh_filt[z] = (k == 0) ? rh : 0.7f * s->rh_filt[z] + 0.3f * rh;
        f->rh[z] = s->rh_filt[z];
        f->occ[z] = (uint8_t)t->occ[z];
        f->co2_ppm[z] = (float)(t->co2[z] + gauss(8.0));
        f->p_ac_kw[z] = (float)(t->p_ac_kw[z] * (1.0 + gauss(0.003)));
    }
    /* Faulty zones: substitute with last good value + mean healthy drift. */
    for (int z = 0; z < CS_ZONES; z++) {
        if (f->fault_mask & (1u << z)) {
            if (healthy_n) s->filt[z] += (float)(healthy_delta / healthy_n);
            atomic_fetch_add(&g.sensor_faults, 1);
        }
        f->t_in[z] = s->filt[z];
        /* Virtual comfort sensor: PMV' from the FILTERED temperature and humidity,
         * so a faulty thermometer cannot corrupt the comfort estimate [CA Eq.(13)]. */
        f->pmv[z] = (float)linearised_pmv(f->t_in[z], f->rh[z]);
    }
    f->p_load_kw = (float)(t->p_load_kw + gauss(0.25));
    f->p_pv_kw   = (float)(t->p_pv_kw + gauss(0.25));
    f->p_bat_kw  = (float)(t->p_bat_kw + gauss(0.25));
    f->p_grid_kw = (float)(t->p_grid_kw + gauss(0.25));
    f->i_bat_a   = (float)(t->i_bat_a + gauss(0.3));
    f->v_bat_v   = (float)(t->v_bat_v + gauss(0.5));
    /* Eq.(2): SOC is *calculated* from terminal current, not measured [CS Sec.II-A]. */
    const double dt_h = T_SAMPLER_MS / 1000.0 * AS_TIME_COMPRESSION / 3600.0;
    if (k == 0) s->soc_est = t->soc;
    else s->soc_est -= f->i_bat_a * dt_h / (CS_BAT_CAPACITY_KWH * 1000.0 / AS_BAT_VNOM_V);
    f->soc = (float)s->soc_est;
    f->t_out_c = (float)(t->t_out_c + gauss(0.1));
    f->price = (float)t->price;
    f->contactor_open = (uint8_t)t->contactor_open;

    /* ---- context-aware anomaly detection ----
     * Comfort only matters when the room is occupied [CS Eq.(12): O_{t,z}],
     * so over-temperature is an alarm only for occupied zones, measured
     * against the comfort estimator's PMV = +0.5 bound T^upper [CS Eq.(10),(13)]. */
    float t_hi[CS_ZONES]; int have = 0;
    pthread_mutex_lock(&g.opt.m);
    have = g.opt.valid;
    memcpy(t_hi, g.opt.t_hi, sizeof(t_hi));
    pthread_mutex_unlock(&g.opt.m);
    for (int z = 0; have && z < CS_ZONES; z++) {
        const int hot = f->occ[z] && !(f->fault_mask & (1u << z)) && f->t_in[z] > t_hi[z] + 1.0f;
        s->hot_count[z] = hot ? s->hot_count[z] + 1 : 0;
        if (s->hot_count[z] == 3 && now - s->last_alarm_us[z] > 3000000) {
            s->last_alarm_us[z] = now;
            atomic_fetch_add(&g.overtemp_events, 1);
            atomic_store(&g.irq_time_us, now);
            sb_chan_send(&g.safety_chan, PRIO_SAFETY, SB_PC_ZONE_OVERTEMP, z);
        }
    }
    s->k++;
}

void *sampler_thread(void *arg) {
    (void)arg;
    sb_rt_thread(PRIO_SAMPLER, "sensor_sampler");
    static sensor_ctx s;
    memset(&s, 0, sizeof(s));
    sb_ptimer tm;
    if (sb_ptimer_start(&tm, &g.sampler_chan, PRIO_SAMPLER, T_SAMPLER_MS) != 0) {
        puts("[SENSOR] timer_create failed");
        return NULL;
    }
    uint32_t seq = 0;
    while (atomic_load(&g.running)) {
        const int64_t release = sb_ptimer_wait(&tm);
        if (release < 0) break;
        const int64_t start = sb_now_us(), c0 = sb_thread_cpu_us();
        building_step(start);
        building_state t;
        building_read(start, &t);
        sb_frame f;
        sense(&s, &t, &f, start);
        f.seq = ++seq;
        ring_push(&g.ring, &f);
        const int64_t end = sb_now_us();
        atomic_store(&g.hb_sampler, end);
        sb_task_job(&g.st_sampler, release, start, end, sb_thread_cpu_us() - c0);
    }
    sb_ptimer_stop(&tm);
    return NULL;
}

/* ---------------------------------------------- BMS interrupt emulation
 * A real BMS has a hardware over-current comparator that raises an
 * interrupt. This highest-priority thread emulates that ISR: it latches the
 * fault into the building model and signals the safety actuator and diagnostics with
 * QNX pulses (MsgSendPulse) -- the brief's "QNX Pulses for anomaly interrupts". */
void *bms_irq_thread(void *arg) {
    (void)arg;
    sb_rt_thread(PRIO_BMS_IRQ, "bms_irq");
    for (;;) {
        int code = 0, value = 0;
        if (sb_chan_recv(&g.irq_chan, &code, &value) != 0 || code == SB_PC_QUIT) break;
        if (code != SB_PC_FI_TRIGGER) continue;
        const int64_t start = sb_now_us(), c0 = sb_thread_cpu_us();
        building_inject_overcurrent(start, value);
        atomic_store(&g.irq_time_us, start);
        atomic_store(&g.safety_pending_us, start);
        sb_trace(TR_BMS_IRQ, "BMS over-current IRQ");
        sb_chan_send(&g.safety_chan, PRIO_SAFETY, SB_PC_ANOMALY_OC, value);
        pthread_mutex_lock(&g.diag_m);
        if (g.diag_tx.coid == -1 && g.diag_tx.path[0] == '\0') sb_pulse_tx_open(&g.diag_tx, SB_DIAG_NAME);
        sb_pulse_tx_send(&g.diag_tx, PRIO_DIAG, SB_PC_ANOMALY_OC, value);
        pthread_mutex_unlock(&g.diag_m);
        const int64_t end = sb_now_us();
        sb_task_job(&g.st_irq, atomic_load(&g.fi_time_us), start, end, sb_thread_cpu_us() - c0);
    }
    return NULL;
}

/* ------------------------------------------------------ publisher task */
void *publisher_thread(void *arg) {
    sb_client *cli = static_cast<sb_client*>(arg);
    sb_rt_thread(PRIO_PUBLISHER, "publisher");
    int64_t next = sb_now_us() + T_PUBLISHER_MS * 1000;
    unsigned n = 0;
    while (atomic_load(&g.running)) {
        sb_sleep_until_us(next);
        const int64_t release = next;
        next += T_PUBLISHER_MS * 1000;
        if (!atomic_load(&g.running)) break;
        const int64_t start = sb_now_us(), c0 = sb_thread_cpu_us();
        sb_msg m;
        sb_msg_init(&m, SB_MT_TELEMETRY, SB_ROLE_EDGE);
        if (ring_latest(&g.ring, &m.u.tel.f)) {
            ctrl_view(&m.u.tel.c);
            m.u.tel.alarms = (uint32_t)atomic_load(&g.overtemp_events);
            int tampered = 0;
            if (++n % TAMPER_EVERY_N == 0) {
                /* Compromised-meter test: base-load reading inflated by 40 kW
                 * but validly signed and still inside its range limits. Only
                 * the broker's physics check (paper Eq.(1)) can catch it. */
                m.u.tel.f.p_load_kw += 40.0f;
                tampered = 1;
                atomic_fetch_add(&g.tamper_sent, 1);
            }
            sb_reply r;
            if (sb_client_call(cli, &m, &r) == 0) {
                if (!sb_reply_verify(&r)) atomic_fetch_add(&g.reply_mac_fail, 1);
                if (r.status == SB_ST_OK) atomic_fetch_add(&g.pub_ok, 1);
                else {
                    atomic_fetch_add(&g.pub_rejected, 1);
                    if (r.status == SB_ST_PHYSICS && tampered) atomic_fetch_add(&g.pub_physics_rej, 1);
                }
            } else {
                atomic_fetch_add(&g.pub_rejected, 1);
            }
        }
        const int64_t end = sb_now_us();
        atomic_store(&g.hb_pub, end);
        sb_task_job(&g.st_pub, release, start, end, sb_thread_cpu_us() - c0);
    }
    return NULL;
}
