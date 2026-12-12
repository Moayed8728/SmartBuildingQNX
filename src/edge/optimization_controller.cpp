/*
 * optimization_controller.c -- the case study's "optimization controller"
 * [CS Fig.2, Sec.II-B..D] (the supporting article's "control unit where the
 * MPC algorithm is executed" [CA Sec.3.1, Fig.1]). Low-priority periodic task
 * of Process 1, owned by Member 2. Every 15 min of building time [CS Sec.III]:
 *
 *   1. store the newest measurements in the building database
 *   2. thermal comfort estimator  -> T^set, T^lower, T^upper   [CS Eq.(10)]
 *   3. electrical load estimator  -> P^load forecast, 24 h     [CS Sec.II-C]
 *   4. optimise omega*J^cost + (1-omega)*J^comfort + P_e*sum(s) [CS Eq.(11)]
 *      with J^cost [CS Eq.(8)-(9)], J^comfort [CS Eq.(12)], soft bounds
 *      [CS Eq.(13)-(14)], model [CS Eq.(1)-(7)], horizon 24 h @ 15 min, plus
 *      the actuator-smoothness term w3*(u(j)-u(j-1))^2 [CA Eq.(14)-(15)]
 *   5. apply the solution to the HVAC units and the battery (control table)
 *
 * Solver (documented deviation): the paper uses IPOPT (17.6 s on an Atom
 * E3805) and Carli uses quadprog (1 s avg, 5 s max on a Core i7) [CA Sec.5.1].
 * A real-time task needs a BOUNDED execution time, so the same objective is
 * solved by decomposed dynamic programming over fixed grids: per-zone HVAC DP
 * (81 temperatures x 11 actions x 96 steps), then battery DP (71 SOC x 31
 * powers x 96 steps). Constant loop bounds make C_i analysable.
 *
 * Comparators (SB_CONTROL_POLICY): "mpc" (default), "fix24" = always 24 C
 * [CS Sec.III, Fig.6], "thermostat22" = programmable thermostat at 22 C
 * [CA Sec.5.2, Table 2].
 */
#include "edge.hpp"
#include "building_database.hpp"
#include "thermal_comfort_estimator.hpp"
#include "electrical_load_estimator.hpp"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define NT      81                           /* T grid 16.0 .. 36.0 C, 0.25 C */
#define T_MIN   16.0
#define T_STEP  0.25
#define NU      11                           /* u = 0, 0.1, ..., 1.0 */
#define NS      71                           /* SOC 20 % .. 90 %, 1 % */
#define NA      31                           /* P^bat -150 .. +150 kW, 10 kW */
#define AS_MONTH_PEAK_INIT_KW 260.0          /* [ASSUMPTION] month-to-date peak */

enum { POLICY_MPC = 0, POLICY_FIX24 = 1, POLICY_THERMOSTAT22 = 2 };
static const char *policy_name[] = { "mpc", "fix24", "thermostat22" };

static struct {
    int     policy;
    double  peak_so_far;
    float   u_prev[CS_ZONES];
    uint8_t pol[CS_HORIZON_STEPS][NT];
    double  v0[NT], v1[NT], vb0[NS], vb1[NS];
    double  p_ac_fc[CS_HORIZON_STEPS], p_load_fc[CS_HORIZON_STEPS];
} O;

static double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

void optimization_controller_init(double t_now_h) {
    memset(&O, 0, sizeof(O));
    const char *p = getenv("SB_CONTROL_POLICY");
    if (p && !strcmp(p, "fix24")) O.policy = POLICY_FIX24;
    else if (p && !strcmp(p, "thermostat22")) O.policy = POLICY_THERMOSTAT22;
    O.peak_so_far = AS_MONTH_PEAK_INIT_KW;
    db_init_history(t_now_h);
}

/* ------------------------------------------ HVAC model [CS Eq.(5)-(7)] */
static double zone_r_model(int z) { (void)z; return AS_ZONE_R_K_PER_KW; }
static double t_next(int z, double t, double u, double t_out, double gain) {
    const double a = CS_DT_H / zone_tau_h(z);
    const double q_ac = CS_HVAC_COP * CS_HVAC_RATED_KW * u;     /* Eq.(6),(7) */
    return (1.0 - a) * t + a * (t_out - zone_r_model(z) * (q_ac - gain));   /* Eq.(5) */
}
static double interp(const double *v, double t) {
    const double x = (t - T_MIN) / T_STEP;
    if (x <= 0) return v[0] - x * 5.0;
    if (x >= NT - 1) return v[NT - 1] + (x - (NT - 1)) * 5.0;
    const int i = (int)x; const double f = x - i;
    return v[i] * (1 - f) + v[i + 1] * f;
}
static const double C_REF = 12.0 * CS_HVAC_RATED_KW * CS_DT_H;   /* normalisation [ASSUMPTION] */

static double stage_cost(int z, int k, double tn, double u, double price, int occ) {
    const double j_cost = price * CS_HVAC_RATED_KW * u * CS_DT_H / C_REF;           /* Eq.(8) */
    const double dev = tn - tce_t_set(z, k);                                        /* degC, as in Eq.(12) */
    const double j_comfort = occ ? dev * dev : 0.0;                                 /* Eq.(12) */
    double s = 0.0;
    if (tn > tce_t_upper(z, k)) s = tn - tce_t_upper(z, k);                         /* Eq.(13),(14) */
    if (tn < tce_t_lower(z, k)) s = tce_t_lower(z, k) - tn;
    return CS_OMEGA * j_cost + (1.0 - CS_OMEGA) * j_comfort + AS_SLACK_PENALTY * s; /* Eq.(11) */
}

static double plan_hvac_zone(int z, double t0, double h0) {
    double *vn = O.v1, *vc = O.v0;
    for (int i = 0; i < NT; i++) vn[i] = 0.0;
    for (int k = CS_HORIZON_STEPS - 1; k >= 1; k--) {          /* backward pass, steps 1..95 */
        const double h = h0 + k * CS_DT_H;
        const double t_out = weather_api_outdoor_temp(h), gain = heat_gain_kw(z, h), price = jepx_price(h);
        const int occ = occupancy_profile(z, h + CS_DT_H);
        for (int i = 0; i < NT; i++) {
            const double t = T_MIN + i * T_STEP;
            double best = 1e300; int bu = 0;
            for (int a = 0; a < NU; a++) {
                const double u = a / 10.0, tn = t_next(z, t, u, t_out, gain);
                const double c = stage_cost(z, k, tn, u, price, occ) + interp(vn, tn);
                if (c < best) { best = c; bu = a; }
            }
            vc[i] = best;
            O.pol[k][i] = (uint8_t)bu;
        }
        double *sw = vn; vn = vc; vc = sw;
    }
    /* Step 0 at the measured temperature, with smoothness w.r.t. the applied u [CA Eq.(15)] */
    const double t_out0 = weather_api_outdoor_temp(h0), gain0 = heat_gain_kw(z, h0), price0 = jepx_price(h0);
    const int occ0 = occupancy_profile(z, h0 + CS_DT_H);
    double best = 1e300, u0 = 0.0;
    for (int a = 0; a < NU; a++) {
        const double u = a / 10.0, tn = t_next(z, t0, u, t_out0, gain0), du = u - O.u_prev[z];
        const double c = stage_cost(z, 0, tn, u, price0, occ0) + CA_SMOOTH_WEIGHT * du * du + interp(vn, tn);
        if (c < best) { best = c; u0 = u; }
    }
    /* Roll out the policy to forecast this zone's P^AC for the battery plan. */
    double t = t0;
    for (int k = 0; k < CS_HORIZON_STEPS; k++) {
        const double h = h0 + k * CS_DT_H;
        double u = u0;
        if (k > 0) {
            int i = (int)lround((t - T_MIN) / T_STEP);
            if (i < 0) i = 0;
            if (i >= NT) i = NT - 1;
            u = O.pol[k][i] / 10.0;
        }
        O.p_ac_fc[k] += CS_HVAC_RATED_KW * u;
        t = t_next(z, t, u, weather_api_outdoor_temp(h), heat_gain_kw(z, h));
    }
    return u0;
}

static double thermostat_u(double t, double setpoint) { return clampd(0.45 + 0.8 * (t - setpoint), 0.0, 1.0); }

static double plan_thermostat_zone(int z, double t0, double h0, double setpoint) {
    double t = t0;
    for (int k = 0; k < CS_HORIZON_STEPS; k++) {
        const double h = h0 + k * CS_DT_H, u = thermostat_u(t, setpoint);
        O.p_ac_fc[k] += CS_HVAC_RATED_KW * u;
        t = t_next(z, t, u, weather_api_outdoor_temp(h), heat_gain_kw(z, h));
    }
    return thermostat_u(t0, setpoint);
}

/* ------------------------------------------- battery DP [CS Eq.(1),(2),(8),(9)] */
static double plan_battery(double soc0, double h0, double *cost_fc) {
    const double CB = 12.0 * CS_MEAN_WEEKDAY_LOAD_KW * CS_DT_H;
    const double peak_ref = O.peak_so_far;
    double *vn = O.vb1, *vc = O.vb0;
    for (int i = 0; i < NS; i++) {
        const double s = CS_SOC_MIN + i * 0.01;
        vn[i] = s < soc0 ? (soc0 - s) * CS_BAT_CAPACITY_KWH * 12.0 / CB : 0.0;   /* keep end SOC */
    }
    double first_best = 0.0, first_p = 0.0;
    for (int k = CS_HORIZON_STEPS - 1; k >= 0; k--) {
        const double h = h0 + k * CS_DT_H;
        const double net = O.p_ac_fc[k] + O.p_load_fc[k] - pv_generation_kw(h);
        const double price = jepx_price(h);
        const int nstate = (k == 0) ? 1 : NS;
        for (int i = 0; i < nstate; i++) {
            const double s = (k == 0) ? soc0 : CS_SOC_MIN + i * 0.01;
            double best = 1e300, bp = 0.0;
            for (int a = 0; a < NA; a++) {
                const double p = -CS_BAT_MAX_KW + a * 10.0;                       /* |P| <= 0.5C */
                const double sn = s - p * CS_DT_H / CS_BAT_CAPACITY_KWH;           /* Eq.(2) at V_nom */
                if (sn < CS_SOC_MIN - 1e-9 || sn > CS_SOC_MAX + 1e-9) continue;   /* SOC 20..90 % */
                const double grid = net - p;                                       /* Eq.(1) */
                const double energy = price * (grid > 0 ? grid : grid * AS_SELL_PRICE) * CS_DT_H / CB;
                const double peak = grid > peak_ref ? (grid - peak_ref) * AS_PEAK_COST_JPY_KW / (30.0 * CB) : 0.0;
                const double wear = 0.5 * fabs(p) * CS_DT_H / CB;
                double x = (sn - CS_SOC_MIN) / 0.01;
                if (x < 0) x = 0;
                if (x > NS - 1) x = NS - 1;
                const int j = (int)x; const double f = x - j;
                const double vnext = (j >= NS - 1) ? vn[NS - 1] : vn[j] * (1 - f) + vn[j + 1] * f;
                const double c = CS_OMEGA * (energy + peak) + wear + vnext;
                if (c < best) { best = c; bp = p; }
            }
            vc[i] = best;
            if (k == 0) { first_best = best; first_p = bp; }
        }
        double *sw = vn; vn = vc; vc = sw;
    }
    *cost_fc = first_best * CB;
    return first_p;
}

/* ------------------------------------------------------------ the task */
void *optimization_controller_thread(void *arg) {
    (void)arg;
    sb_rt_thread(PRIO_OPT_CTRL, "opt_controller");
    int64_t next = sb_now_us() + 300000;          /* first plan once a few frames exist */
    uint32_t seen = 0;
    while (atomic_load(&g.running)) {
        sb_sleep_until_us(next);
        const int64_t release = next;
        next += T_OPT_MS * 1000;
        if (!atomic_load(&g.running)) break;
        const int64_t start = sb_now_us(), c0 = sb_thread_cpu_us();

        sb_frame f;                               /* ring-buffer consumer: condvar wait */
        if (!ring_wait_newer(&g.ring, seen, &f, start + 50000)) continue;
        seen = f.seq;
        const double h0 = f.t_sim_h;
        const int now_step = db_step_of(h0);
        if (f.p_grid_kw > O.peak_so_far) O.peak_so_far = f.p_grid_kw;
        float rh_mean = 0;
        for (int z = 0; z < CS_ZONES; z++) rh_mean += f.rh[z];
        rh_mean /= CS_ZONES;
        db_put(now_step, f.t_out_c, rh_mean, f.p_load_kw, f.t_in, f.pmv);   /* 1 */

        tce_update(now_step);                                                 /* 2 */
        ele_train(now_step);                                                  /* 3 */
        ele_forecast(now_step, h0, f.t_out_c, rh_mean, f.p_load_kw, O.p_load_fc);

        memset(O.p_ac_fc, 0, sizeof(O.p_ac_fc));                              /* 4 */
        float u[CS_ZONES];
        for (int z = 0; z < CS_ZONES; z++) {
            if (O.policy == POLICY_FIX24)             u[z] = (float)plan_thermostat_zone(z, f.t_in[z], h0, CS_FIX24_SETPOINT_C);
            else if (O.policy == POLICY_THERMOSTAT22) u[z] = (float)plan_thermostat_zone(z, f.t_in[z], h0, CA_THERMOSTAT_SETPOINT_C);
            else                                       u[z] = (float)plan_hvac_zone(z, f.t_in[z], h0);
            O.u_prev[z] = u[z];
        }
        double cost_fc = 0.0;
        const float p_bat = (float)plan_battery(f.soc, h0, &cost_fc);
        const double compute_ms = (sb_now_us() - start) / 1000.0;

        ctrl_commit_plan(u, p_bat);                                           /* 5 */

        pthread_mutex_lock(&g.opt.m);
        for (int z = 0; z < CS_ZONES; z++) {
            g.opt.t_set[z] = tce_t_set(z, 0); g.opt.t_lo[z] = tce_t_lower(z, 0); g.opt.t_hi[z] = tce_t_upper(z, 0);
        }
        g.opt.cost_fc_jpy = (float)cost_fc; g.opt.peak_ref_kw = (float)O.peak_so_far;
        g.opt.compute_ms = (float)compute_ms; g.opt.p_bat_plan = p_bat; g.opt.valid = 1;
        pthread_mutex_unlock(&g.opt.m);

        const int64_t end = sb_now_us();
        atomic_store(&g.hb_opt, end);
        sb_task_job(&g.st_opt, release, start, end, sb_thread_cpu_us() - c0);
        double u_mean = 0;
        for (int z = 0; z < CS_ZONES; z++) u_mean += u[z];
        printf("[CONTROLLER] mode=%s policy=%s time=%02d:%02d T_in[0]=%.2f T_set=%.2f band=[%.2f,%.2f] theta1=%.3f "
               "u_mean=%.2f P_bat=%+.0fkW SOC=%.1f%% P_grid=%.1fkW price=%.1f compute_ms=%.1f (IPOPT %.1f s in [CS])\n",
               sb_mode_name(g.mode), policy_name[O.policy],
               (int)fmod(h0, 24.0), (int)(fmod(h0, 1.0) * 60.0), f.t_in[0], tce_t_set(0, 0), tce_t_lower(0, 0),
               tce_t_upper(0, 0), tce_theta1(0), u_mean / CS_ZONES, p_bat, f.soc * 100.0, f.p_grid_kw, f.price,
               compute_ms, CS_PAPER_OPT_TIME_S);
    }
    return NULL;
}
