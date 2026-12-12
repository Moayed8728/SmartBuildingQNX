/* building_model.c -- see building_model.h. Tags: [CS] Watari et al. 2024, [CA] Carli et al. 2020. */
#include "building_model.hpp"
#include "sb_os.hpp"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

double zone_tau_h(int z) { return CS_TAU_MIN_H + (CS_TAU_MAX_H - CS_TAU_MIN_H) * z / (CS_ZONES - 1); }
double zone_r_true(int z) { return 0.55 + 0.02 * (z % 4); }   /* building truth vs controller model 0.58: deliberate mismatch */

/* ----------------------------------------------------------- physics */
static struct {
    sb_lock lock;
    int64_t t0_us, last_us, acc_us;
    double  t_h;
    double  t_in[CS_ZONES], co2[CS_ZONES];
    float   u[CS_ZONES];
    double  bat_cmd_kw, soc;
    int     contactor_open;
    int64_t fault_until_us;
    double  last_p_bat, last_i, last_v, last_grid;
    int64_t carli_safety_override_until_us; /* [ASSIGNMENT] 2s urgent cooling hold */
    /* Nested Carli laboratory: ORIGINAL paper variables kept in C++.
     * T(k) maps to Watari T^in_{t,0} ONLY in our proposed case-study adaptation.
     * E(k) is an energy MODEL output (NOT Watari grid kWh). */
    struct {
        double T, T_e, phi, psi, PMV_prime, E, u;
        double u_fcu[CA_FAN_COILS]; /* 3 fan-coil actuators [CA Sec.5.1, Fig.3] */
        unsigned ticks;
    } lab;
    building_stats st;
} P;

void building_init(int64_t t0_us) {
    memset(&P, 0, sizeof(P));
    sb_lock_init(&P.lock, 2);
    P.t0_us = P.last_us = P.acc_us = t0_us;
    P.t_h = CS_SIM_START_HOUR;
    for (int z = 0; z < CS_ZONES; z++) { P.t_in[z] = 26.5 + 0.3 * (z % 3); P.co2[z] = CA_CO2_OUTDOOR_PPM + 30.0; }
    P.lab.T = P.t_in[CA_LAB_ZONE];
    P.lab.T_e = weather_api_outdoor_temp(P.t_h);
    P.lab.phi = indoor_rh_pct(CA_LAB_ZONE, P.t_h) / 100.0; /* paper phi in [0,1] */
    P.lab.psi = absolute_humidity_gm3(P.lab.T, P.lab.phi * 100.0);
    P.lab.PMV_prime = linearised_pmv(P.lab.T, P.lab.phi * 100.0);
    P.soc = 0.55;
    P.last_v = AS_BAT_VNOM_V;
}

double building_time_h(int64_t now_us) {
    return CS_SIM_START_HOUR + (now_us - P.t0_us) / 1e6 * (AS_TIME_COMPRESSION / 3600.0);
}

static int fault_on(int64_t t) { return P.fault_until_us > 0 && t < P.fault_until_us; }

/* Unsafe exposure: inverter over-current fault present while the battery is
 * still being commanded (safety override missing or lost). */
static void account(int64_t now) {
    if (now <= P.acc_us) return;
    if (!P.contactor_open && fabs(P.bat_cmd_kw) > 1e-6 && P.fault_until_us > P.acc_us) {
        const int64_t end = now < P.fault_until_us ? now : P.fault_until_us;
        if (end > P.acc_us) P.st.unsafe_exposure_ms += (end - P.acc_us) / 1000.0;
    }
    P.acc_us = now;
}

/* Eq.(3): V = f(I, SOC); Eq.(4): P = I V. Solve for I given P. */
static double bat_current(double p_kw, double soc, double *v_out) {
    const double voc = AS_BAT_VNOM_V * (0.92 + 0.16 * soc);
    const double r = AS_BAT_RINT_OHM, pw = p_kw * 1000.0;
    double disc = voc * voc - 4.0 * r * pw;
    if (disc < 0) disc = 0;
    const double i = (voc - sqrt(disc)) / (2.0 * r);
    *v_out = voc - r * i;
    return i;
}

static void integrate(double dt_h, int64_t at_us) {
    const double h = P.t_h;
    double p_ac_sum = 0.0;
    for (int z = 0; z < CS_ZONES; z++) {
        /* PAPER Watari Eq.(7): P^AC_{t,z}; in nested zone 0 the three
         * Carli FCUs use a scalar u(k) constrained by Watari's zone-0 budget. */
        const double u_effective = z == CA_LAB_ZONE ? P.lab.u : P.u[z];
        const double p_ac = CS_HVAC_RATED_KW * u_effective;          /* Eq.(7) */
        const double q_ac = CS_HVAC_COP * p_ac;                 /* Eq.(6) */
        const double q_gain = -heat_gain_kw(z, h);               /* Eq.(5) sign: heat in < 0 */
        /* Exact exponential step used by the Watari model for zones 1..9.
         * Carli Eq.(1) is applied independently to the lab subzone, zone 0. */
        const double a = 1.0 - exp(-dt_h / zone_tau_h(z));
        if (z != CA_LAB_ZONE) {
            /* PAPER Watari Eq.(5): zone thermal evolution, forward-model discretized. */
            P.t_in[z] = (1.0 - a) * P.t_in[z] + a * (weather_api_outdoor_temp(h) - zone_r_true(z) * (q_ac + q_gain));
        } /* Zone 0 follows Carli Eq.(1) at the published 2-min local sampling. */
        p_ac_sum += p_ac;
        const int occ = occupancy_profile(z, h);
        /* CO2 seen by the multi-sensor [CA Sec.3.1, Fig.3]: occupants' generation vs ventilation [ASSUMPTION rates] */
        P.co2[z] += ((occ ? 600.0 : 0.0) - 1.5 * (P.co2[z] - CA_CO2_OUTDOOR_PPM)) * dt_h;
        if (occ) {
            const double pmv = linearised_pmv(P.t_in[z], indoor_rh_pct(z, h));
            P.st.ppd_sum += ppd_from_pmv(pmv); P.st.ppd_n++;
            if (pmv >= CA_PMV_MIN && pmv <= CA_PMV_MAX) P.st.comfort_ok++;
        }
    }
    /* Battery, Eqs.(2)-(4) */
    double p_bat = 0.0, i = 0.0, v = AS_BAT_VNOM_V;
    if (!P.contactor_open) {
        p_bat = P.bat_cmd_kw;
        if (p_bat > CS_BAT_MAX_KW) p_bat = CS_BAT_MAX_KW;
        if (p_bat < -CS_BAT_MAX_KW) p_bat = -CS_BAT_MAX_KW;
        if (p_bat > 0 && P.soc <= CS_SOC_MIN) p_bat = 0;        /* BMS SOC window [CS Sec.III] */
        if (p_bat < 0 && P.soc >= CS_SOC_MAX) p_bat = 0;
        i = bat_current(p_bat, P.soc, &v);
        if (fault_on(at_us) && fabs(P.bat_cmd_kw) > 1e-6) {    /* inverter current-control fault */
            i = (P.bat_cmd_kw > 0 ? 1.0 : -1.0) * 1.5 * AS_BAT_IMAX_A;
            v = AS_BAT_VNOM_V * (0.92 + 0.16 * P.soc) - AS_BAT_RINT_OHM * i;
            p_bat = i * v / 1000.0;
        }
    }
    const double cnom_ah = CS_BAT_CAPACITY_KWH * 1000.0 / AS_BAT_VNOM_V;
    P.soc -= i * dt_h / cnom_ah;                                /* Eq.(2) */
    if (P.soc < 0.0) P.soc = 0.0;
    if (P.soc > 1.0) P.soc = 1.0;
    const double pv = pv_generation_kw(h), load = base_load_kw(h);
    const double grid = p_ac_sum + load - pv - p_bat;           /* Eq.(1) */
    P.st.cost_jpy += jepx_price(h) * (grid > 0 ? grid : grid * AS_SELL_PRICE) * dt_h;  /* Eq.(8) energy */
    if (grid > 0) P.st.grid_kwh += grid * dt_h;
    if (grid > P.st.peak_kw) P.st.peak_kw = grid;              /* Eq.(9) */
    P.st.pv_kwh += pv * dt_h;
    P.st.hvac_kwh += p_ac_sum * dt_h;
    P.last_p_bat = p_bat; P.last_i = i; P.last_v = v; P.last_grid = grid;
    P.t_h += dt_h;
}

void building_step(int64_t now_us) {
    sb_lock_take(&P.lock);
    account(now_us);
    double target = building_time_h(now_us);
    while (P.t_h < target - 1e-9) {
        double dt = target - P.t_h;
        if (dt > 1.0 / 60.0) dt = 1.0 / 60.0;                   /* <= 1 min sub-steps */
        integrate(dt, now_us);
    }
    P.last_us = now_us;
    sb_lock_give(&P.lock);
}

void building_read(int64_t now_us, building_state *o) {
    sb_lock_take(&P.lock);
    account(now_us);
    memset(o, 0, sizeof(*o));
    o->t_h = P.t_h;
    double hv = 0.0;
    for (int z = 0; z < CS_ZONES; z++) {
        o->t_in[z] = P.t_in[z];
        o->rh[z] = indoor_rh_pct(z, P.t_h);
        o->co2[z] = P.co2[z];
        o->occ[z] = occupancy_profile(z, P.t_h);
        o->pmv[z] = linearised_pmv(P.t_in[z], o->rh[z]);
        o->p_ac_kw[z] = CS_HVAC_RATED_KW * (z == CA_LAB_ZONE ? P.lab.u : P.u[z]);
        hv += o->p_ac_kw[z];
    }
    o->p_load_kw = base_load_kw(P.t_h);
    o->p_pv_kw = pv_generation_kw(P.t_h);
    o->p_bat_kw = P.last_p_bat;
    o->p_grid_kw = hv + o->p_load_kw - o->p_pv_kw - o->p_bat_kw;  /* Eq.(1) at sampling instant */
    o->i_bat_a = P.last_i; o->v_bat_v = P.last_v; o->soc = P.soc;
    o->t_out_c = weather_api_outdoor_temp(P.t_h); o->price = jepx_price(P.t_h);
    o->carli_T = P.lab.T; o->carli_phi = P.lab.phi;
    o->carli_psi = P.lab.psi; o->carli_PMV_prime = P.lab.PMV_prime;
    o->carli_E = P.lab.E; o->carli_u = P.lab.u;
    for (int i = 0; i < CA_FAN_COILS; ++i) o->carli_u_fcu[i] = P.lab.u_fcu[i];
    o->carli_control_ticks = P.lab.ticks;
    o->contactor_open = P.contactor_open;
    o->fault_active = fault_on(now_us);
    sb_lock_give(&P.lock);
}

void building_set_hvac(const float u[CS_ZONES], int64_t now_us) {
    sb_lock_take(&P.lock); account(now_us);
    for (int z = 0; z < CS_ZONES; z++) P.u[z] = u[z] < 0 ? 0 : (u[z] > 1 ? 1 : u[z]);
    sb_lock_give(&P.lock);
}
void building_set_hvac_zone(int z, float u, int64_t now_us) {
    sb_lock_take(&P.lock); account(now_us);
    P.u[z] = u < 0 ? 0 : (u > 1 ? 1 : u);
    if (z == CA_LAB_ZONE && u >= 0.999f) {
        /* [ASSIGNMENT SAFETY] urgent over-temperature overrides local FCUs. */
        P.lab.u = 1.0;
        for (int i=0; i<CA_FAN_COILS; ++i) P.lab.u_fcu[i] = 1.0;
        P.carli_safety_override_until_us = now_us + 2000000;
    }
    sb_lock_give(&P.lock);
}
void building_set_bat_cmd(double kw, int64_t now_us) {
    sb_lock_take(&P.lock); account(now_us); P.bat_cmd_kw = kw; sb_lock_give(&P.lock);
}
void building_open_contactor(int64_t now_us) {
    sb_lock_take(&P.lock); account(now_us);
    if (!P.contactor_open) P.st.contactor_trips++;
    P.contactor_open = 1;
    sb_lock_give(&P.lock);
}
void building_close_contactor(int64_t now_us) {
    sb_lock_take(&P.lock); account(now_us); P.contactor_open = 0; sb_lock_give(&P.lock);
}
void building_inject_overcurrent(int64_t now_us, int duration_ms) {
    sb_lock_take(&P.lock); account(now_us);
    P.fault_until_us = now_us + (int64_t)duration_ms * 1000;
    sb_lock_give(&P.lock);
}
int building_fault_active(int64_t now_us) {
    sb_lock_take(&P.lock); int f = fault_on(now_us); sb_lock_give(&P.lock); return f;
}
int building_contactor_open(void) {
    sb_lock_take(&P.lock); int c = P.contactor_open; sb_lock_give(&P.lock); return c;
}
double building_abs_current_a(int64_t now_us) {
    sb_lock_take(&P.lock);
    double i = 0.0;
    if (!P.contactor_open && fabs(P.bat_cmd_kw) > 1e-6)
        i = fault_on(now_us) ? 1.5 * AS_BAT_IMAX_A : fabs(P.last_i);
    sb_lock_give(&P.lock);
    return i;
}
void building_get_stats(building_stats *s) {
    sb_lock_take(&P.lock); account(sb_now_us()); *s = P.st; sb_lock_give(&P.lock);
}

/* ------------------------------------------------------------------------
 * [CA Sec.3.2 Eq.(1), Eq.(2), Sec.4.1 Eq.(13), Sec.4.2 Eq.(15)]
 * PAPER-FAITHFUL VARIABLES: T(k), T_e(k), u(k), delta_h, tau, Q_f, E(k),
 * eta, phi, psi, PMV_prime, J, P_ref, P_min/P_max, mu, lambda, w1-w4.
 * C++ identifiers use ASCII (e.g. PMV_prime for paper PMV').
 *
 * INTEGRATION CHOICE [ASSUMPTION]: a Carli 36m2 three-FCU demo laboratory is
 * modelled as a REPRESENTATIVE SUBZONE within Watari zone 0. The articles do
 * NOT specify how their two facilities connect. Watari EMS sends a zone-0
 * budget 0<=u_ems<=1; the local algorithm selects u(k)<=u_ems.
 *
 * OPTIMIZER DEVIATION: bounded 11-candidate, 120-step CONSTANT-ACTION MPC
 * approximation of Carli Eq.(15), NOT MATLAB quadprog or IPOPT. Same
 * comfort, energy, smoothness, and soft PMV terms are evaluated over J=120,
 * but no optimality claim for a time-varying 120-element fan-speed schedule.
 */
static double carli_lambda(double h) {
    const double hour = fmod(h + 240.0, 24.0);
    return hour >= 12.0 && hour < 15.0 ? CA_LAMBDA_MIDDAY : CA_LAMBDA_OTHER;
}
static double carli_cost_constant_u(double T, double T_e, double psi,
                                   double u, double u_prev, double sim_h) {
    const double a = exp(-CA_DELTA_H_S / CA_TAU_S);
    double objective = 0.0;
    for (int j = 1; j <= CA_J; ++j) {
        const double h_j = sim_h + j * CA_DELTA_H_S / 3600.0;
        const double hour = fmod(h_j + 240.0, 24.0);
        const double mu = hour >= 9.0 && hour < 16.0 ? 1.0 : 0.0;
        T = a * T + (1.0 - a) * (T_e + CA_Q_F * u); /* PAPER Eq.(1) */
        const double PMV_prime = CA_PMV_H1 * (T - CA_PMV_TL_C) +
                                 CA_PMV_H2 * (psi - CA_PMV_PSIL_GM3); /* PAPER Eq.(13) */
        const double E = CA_ETA * fabs(CA_Q_F) * u;           /* PAPER Eq.(2) */
        const double low = fmax(0.0, CA_PMV_MIN - PMV_prime);
        const double high = fmax(0.0, PMV_prime - CA_PMV_MAX);
        objective += CA_W1 * mu * (PMV_prime - CA_PREF) * (PMV_prime - CA_PREF)
                   + CA_W2 * carli_lambda(h_j) * E * E
                   + CA_W4 * mu * (low * low + high * high); /* soft comfort */
    }
    const double du = u - u_prev;
    objective += CA_W3 * du * du; /* PAPER Eq.(15) smooth fan-speed change */
    return objective;
}

void building_carli_local_tick(int64_t now_us) {
    sb_lock_take(&P.lock);
    /* Real-time deadline uses QNX time; model operates on compressed
     * Watari virtual building clock. Carli's original sampling was 120 s. */
    const double T = P.t_in[CA_LAB_ZONE];       /* PAPER Carli T(k), degC */
    const double T_e = weather_api_outdoor_temp(P.t_h); /* PAPER Carli T_e(k), degC */
    const double phi = indoor_rh_pct(CA_LAB_ZONE, P.t_h) / 100.0;
    /* PAPER Carli phi is RELATIVE HUMIDITY FRACTION [0,1], Eq.(9)-(12).
     * The existing sensor wire field `rh` is in percent, hence /100. */
    const double psi = absolute_humidity_gm3(T, phi * 100.0); /* PAPER psi, g/m3; Eq.(9)-(12) approximation */
    const double u_ems = P.u[CA_LAB_ZONE]; /* PAPER Watari u_{t,0}; supervisory energy budget */
    double best_u = 0.0, best_obj = 1e300;
    for (int i=0; i<CA_FCU_ACTIONS; ++i) {
        const double u = i / (double)(CA_FCU_ACTIONS - 1);
        if (u > u_ems + 1e-6) continue;
        const double obj = carli_cost_constant_u(T, T_e, psi, u, P.lab.u, P.t_h);
        if (obj < best_obj) { best_obj = obj; best_u = u; }
    }
    if (now_us < P.carli_safety_override_until_us) best_u = 1.0;
    /* PAPER Carli Eq.(1) exactly discretized at delta_h=120 simulated s.
     * Note: Q_f magnitude 12 from Sec.5.2; this is a local lab model and
     * does NOT replace Watari thermal equations for zones 1..9. */
    const double a = exp(-CA_DELTA_H_S / CA_TAU_S);
    P.lab.T = a*T + (1.0-a)*(T_e + CA_Q_F*best_u);
    P.t_in[CA_LAB_ZONE] = P.lab.T; /* coupled representative subzone */
    P.lab.T_e = T_e; P.lab.phi = phi; P.lab.psi = psi;
    P.lab.PMV_prime = CA_PMV_H1 * (P.lab.T - CA_PMV_TL_C) +
                      CA_PMV_H2 * (psi - CA_PMV_PSIL_GM3);
    /* PAPER Carli Eq.(13), Eq.(14): forecast absolute humidity psi(j)=psi(k)
     * held constant over this one control interval. */
    P.lab.u = best_u;                            /* PAPER u(k) */
    P.lab.E = CA_ETA * fabs(CA_Q_F) * best_u;    /* PAPER Eq.(2), NOT kWh */
    for (int i=0; i<CA_FAN_COILS; ++i) P.lab.u_fcu[i] = best_u;
    ++P.lab.ticks;
    sb_lock_give(&P.lock);
}
