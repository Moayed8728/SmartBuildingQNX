/*
 * building_model.h -- Software-in-the-Loop smart building that replaces the
 * real campus of the case study: PV, Li-ion battery, base loads and one HVAC
 * unit per zone [CS Fig.1], with the paper's electrical and thermal model
 * [CS Sec.II-A, Eqs.(1)-(7)]. The zone temperature uses the exact discrete
 * first-order form of the supporting article [CA Eq.(1)], of which [CS Eq.(5)]
 * is the forward-Euler version used inside the controller's model.
 */
#ifndef SB_BUILDING_MODEL_H
#define SB_BUILDING_MODEL_H
#include <stdint.h>
#include "case_study.hpp"
#include "external_feeds.hpp"

typedef struct {
    double t_h;                         /* simulated time (h since day 0, 00:00) */
    double t_in[CS_ZONES], rh[CS_ZONES], co2[CS_ZONES], pmv[CS_ZONES];
    /* PAPER Watari: T^in_{t,z} -> t_in[z] (Eq.5); Carli phi -> rh[z] (Eqs.8-13),
     * CO2 monitoring [Sec.3.1] -> co2[z]; Carli PMV' -> pmv[z] (Eq.13).
     * All indices z refer to 10 Watari zones, NOT 10 published Carli laboratories. */
    int    occ[CS_ZONES];
    double p_ac_kw[CS_ZONES];           /* P^AC_{t,z}  [CS Eq.(7)] */
    double p_load_kw, p_pv_kw, p_grid_kw, p_bat_kw;   /* PAPER Watari Eq.(1):
       P_t^load, P_t^pv, P_t^grid, P_t^bat, respectively; all kW */
    double i_bat_a, v_bat_v, soc;       /* PAPER Watari: I_t^bat, V_t^bat, SOC_t Eqs.(2)-(4) */
    double t_out_c, price;            /* PAPER: Watari T_t^out Eq.(5), xi_t Eq.(8) */
    int    contactor_open, fault_active;
    double carli_T, carli_phi, carli_psi, carli_PMV_prime; /* Carli T, phi, psi, PMV' */
    double carli_E, carli_u, carli_u_fcu[CA_FAN_COILS];     /* Carli E(k), u(k), three FCUs */
    uint32_t carli_control_ticks; /* proposed nested Carli 2-minute loop */
} building_state;

typedef struct {
    double cost_jpy, grid_kwh, peak_kw, pv_kwh, hvac_kwh;
    double ppd_sum; unsigned ppd_n;     /* average PPD [CS Fig.6] */
    unsigned comfort_ok;                /* PMV in [-0.5, 0.5] while occupied [CA Table 2] */
    double unsafe_exposure_ms;          /* over-current while battery still commanded */
    unsigned contactor_trips;
} building_stats;

void   building_init(int64_t t0_us);
double building_time_h(int64_t now_us);
void   building_step(int64_t now_us);
void   building_carli_local_tick(int64_t now_us); /* Carli Eq.(15) bounded control adaptation */
void   building_read(int64_t now_us, building_state *out);
void   building_set_hvac(const float u[CS_ZONES], int64_t now_us);
void   building_set_hvac_zone(int z, float u, int64_t now_us);
void   building_set_bat_cmd(double kw, int64_t now_us);
void   building_open_contactor(int64_t now_us);
void   building_close_contactor(int64_t now_us);
void   building_inject_overcurrent(int64_t now_us, int duration_ms);
int    building_fault_active(int64_t now_us);
int    building_contactor_open(void);
double building_abs_current_a(int64_t now_us);
void   building_get_stats(building_stats *s);
double zone_tau_h(int z);               /* tau_z in 3..7 h [CS Sec.III] */
double zone_r_true(int z);

#endif
