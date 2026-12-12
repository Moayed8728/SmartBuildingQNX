/*
 * case_study.h -- every physical parameter of the SIL prototype, traced to the
 * selected UbiComp SDG publication:
 *
 *   D. Watari, C. Marantos, I. Taniguchi, F. Catthoor, K. Siozios, D. Soudris,
 *   T. Onoye, "Online Energy Management Framework for Smart Buildings With
 *   Low-Complexity Estimators," IEEE Embedded Systems Letters, vol. 16, no. 2,
 *   pp. 138-141, Jun. 2024, doi: 10.1109/LES.2023.3275276.
 *
 * Supporting article (IoT edge layer, sensors/actuators, linearised PMV):
 *
 *   R. Carli, G. Cavone, S. Ben Othman, M. Dotoli, "IoT Based Architecture
 *   for Model Predictive Control of HVAC Systems in Smart Buildings,"
 *   Sensors, vol. 20, no. 3, 781, 2020, doi: 10.3390/s20030781.
 *
 * Tag convention used across the code base:
 *   [CS Sec/Eq]  taken from the case study (Watari et al. 2024)
 *   [CA Sec/Eq]  taken from the supporting article (Carli et al. 2020)
 *   [ASSUMPTION] value neither paper publishes; chosen by the team and
 *                justified in docs/TRACEABILITY.md
 *
 * SDG link: SDG 7 (affordable & clean energy: PV + battery) and SDG 11/13
 * (sustainable cities / climate action: Watari reports 5.7% cost reduction;
 * Carli independently reports 18.6% HVAC energy saving, NOT a PV/peak reduction).
 */
#ifndef SB_CASE_STUDY_H
#define SB_CASE_STUDY_H

/* ---------------- Building and devices [CS Sec. III] ------------------- */
#define CS_ZONES                 10      /* "Z = 10" controllable rooms in 3 campus buildings */
#define CS_BUILDINGS             3
#define CS_HVAC_RATED_KW         12.6    /* average HVAC rated power  [CS Sec.III, Eq.(7) P^AC,rated] */
#define CS_HVAC_COP              3.38    /* average COP               [CS Sec.III, Eq.(6) C^cop] */
#define CS_PV_RATED_KW           100.0   /* PV system 100 kW          [CS Sec.III] */
#define CS_BAT_CAPACITY_KWH      300.0   /* Li-ion battery 300 kWh    [CS Sec.III, Eq.(2) C^nom] */
#define CS_BAT_MAX_CRATE         0.5     /* max C-rate 0.5            [CS Sec.III] */
#define CS_BAT_MAX_KW            (CS_BAT_CAPACITY_KWH * CS_BAT_MAX_CRATE)   /* = 150 kW */
#define CS_SOC_MIN               0.20    /* SOC range 20 %..90 %      [CS Sec.III] */
#define CS_SOC_MAX               0.90
#define CS_MEAN_WEEKDAY_LOAD_KW  300.0   /* mean weekday load 300 kW  [CS Sec.III] */
#define CS_TAU_MIN_H             3.0     /* zone time constants 3..7 h [CS Sec.III, Eq.(5) tau_z] */
#define CS_TAU_MAX_H             7.0

/* ---------------- Control / estimation [CS Sec. II-B, II-C, III] -------- */
#define CS_DT_H                  0.25    /* run every 15 min, t = 1/4 h [CS Sec.III] */
#define CS_HORIZON_STEPS         96      /* 24 h horizon @ 15 min     [CS Sec.II-B] */
#define CS_STEPS_PER_DAY         96
#define CS_COMFORT_WIN_DAYS      15      /* x = 15 days               [CS Sec.III] */
#define CS_COMFORT_WIN_HOURS     3       /* y = 3 h                   [CS Sec.III] */
#define CS_LOAD_WIN_DAYS         15      /* x = 15 (text also says "ten days"; we use 15) [CS Sec.III] */
#define CS_LOAD_WIN_HOURS        2       /* y = 2 h                   [CS Sec.III] */
#define CS_DT_MAX_DEPTH          5       /* decision tree max depth 5 [CS Sec.III] */
#define CS_PMV_BAND              0.5     /* ASHRAE -0.5..+0.5 (PPD 10 %) [CS Sec.II-C, Eq.(10),(13)] */
#define CS_OMEGA                 0.9     /* weight omega = 0.9        [CS Sec.III, Eq.(11)] */
#define CS_FIX24_SETPOINT_C      24.0    /* rule-based "Fix24" comparator [CS Sec.III, Fig.6] */
#define CS_PAPER_OPT_TIME_S      17.6    /* IPOPT 24 h solve on Atom E3805 [CS Sec.III] */

/* Edge hardware in the paper: OpenBlocks IoT VX2, Intel Atom E3805 (x86,
 * 1.33 GHz, 2 cores, 2 GB) [CS Sec.III]. Our QNX x86_64 virtual target is the
 * same ISA, which is why we pin to one core when demonstrating inversion. */

/* Summer data set: 31 days, August 2019, Osaka University campus [CS Sec.III].
 * The SIL starts on a simulated August weekday. */
#define CS_SIM_START_HOUR        6.5     /* [ASSUMPTION] start 06:30: shows pre-cooling before occupancy, as in [CA Fig.6-7] */

/* ---------------- Supporting article: Carli et al. 2020 ----------------- */
/* IoT architecture [CA Sec.3.1, Fig.1]: sensor network -> gateway -> database
 * server -> control unit (MPC) -> actuator network; weather-forecast API;
 * end-user dashboard. Deployed devices [CA Sec.5.1, Figs.3-4]: multi-sensors
 * (temperature, humidity, CO2), occupancy sensor, multi-meter, fan-coil
 * actuators; MQTT publish/subscribe between gateway, server and controller. */
#define CA_PMV_H1                0.20    /* linearised PMV' = h1(T-T_L) + h2(psi-psi_L) [CA Eq.(13)] */
#define CA_PMV_H2                0.03
#define CA_PMV_TL_C              21.4    /* linearisation point T_L  [CA Sec.4.1] */
#define CA_PMV_PSIL_GM3          10.0    /* linearisation point psi_L, g/m3 [CA Sec.4.1] */
#define CA_PMV_MIN              -0.5     /* P_min / P_max comfort range [CA Sec.5.2, Eq.(14)] */
#define CA_PMV_MAX               0.5
#define CA_THERMOSTAT_SETPOINT_C 22.0    /* programmable-thermostat comparator [CA Sec.5.2, Table 2] */
#define CA_SAMPLING_MIN          2.0     /* sample time dh = 2 min [CA Sec.5.2] */
#define CA_SMOOTH_WEIGHT         0.1     /* w3 * (u(j)-u(j-1))^2 actuator smoothness [CA Eq.(14),(15)], normalised */
#define CA_CO2_OUTDOOR_PPM       420.0   /* CO2 baseline for the multi-sensor model [ASSUMPTION] */

/* ---------------- Carli representative pilot [CA Sec.5.1-5.2] ------------
 * This is a STUDENT-DEVISED NESTED INTEGRATION: one 36 m2 Carli laboratory
 * represented INSIDE Watari thermal zone 0. The original papers studied
 * DIFFERENT physical installations. They never claim this hierarchy.
 * Carli Sec.5.2: three FCUs, delta_h=2 minutes, J=120 (4h), tau=3600 s,
 * eta=0.9, |Q_f|=12 (source publication units; cooling Q_f < 0),
 * w1=w2=w3=1, w4=1000, lambda=0.5 (12:00-15:00), 1 otherwise.
 * E(k)=eta*|Q_f|*u(k) is Carli's MODEL ENERGY INDEX, not kWh. The
 * Watari P_AC term is used ONCE for grid accounting; never sum E again.
 */
#define CA_LAB_ZONE              0       /* [ASSUMPTION integration] select Watari zone 0 */
#define CA_LAB_AREA_M2           36.0    /* [CA Sec.5.1] published lab floor area */
#define CA_FAN_COILS            3       /* [CA Sec.5.1, Fig.3] actual FCU units */
#define CA_DELTA_H_S             (CA_SAMPLING_MIN * 60.0) /* paper delta_h = 120s */
#define CA_TAU_S                 3600.0  /* [CA Sec.5.2] paper tau */
#define CA_Q_F                  (-12.0)  /* [CA Sec.5.2] cooling Q_f, published magnitude 12 */
#define CA_ETA                   0.9     /* [CA Sec.5.2] eta */
#define CA_J                     120    /* [CA Sec.5.2] J = 4h / 2min */
#define CA_W1                    1.0    /* [CA Eq.(15), Sec.5.2] */
#define CA_W2                    1.0
#define CA_W3                    1.0
#define CA_W4                    1000.0
#define CA_PREF                  0.0    /* [CA Sec.5.2] P_ref */
#define CA_LAMBDA_MIDDAY         0.5    /* [CA Sec.5.2] lambda(j), noon to 15:00 */
#define CA_LAMBDA_OTHER          1.0
/* [ASSUMPTION] the two papers do not specify how Watari's zone power
 * budget maps to Carli's local fan speed. The local optimiser constrains
 * 0 <= u(k) <= u_ems (Watari's zone-0 manipulated variable). */
#define CA_FCU_ACTIONS           11     /* [ASSUMPTION] 0,0.1,...,1.0 discretisation */


/* ---------------- Values neither paper publishes ----------------------- */
#define AS_ZONE_R_K_PER_KW       0.58    /* [ASSUMPTION] R_z: "extracted from past data" [CS Sec.II-A] */
#define AS_BAT_VNOM_V            700.0   /* [ASSUMPTION] pack voltage for Eq.(3) V=f(I,SOC) */
#define AS_BAT_RINT_OHM          0.05    /* [ASSUMPTION] internal resistance for Eq.(3) */
#define AS_BAT_IMAX_A            (CS_BAT_MAX_KW * 1000.0 / AS_BAT_VNOM_V)   /* 0.5C current, ~214 A */
#define AS_SELL_PRICE            0.0     /* [ASSUMPTION] no feed-in revenue when P^grid < 0 */
#define AS_PEAK_COST_JPY_KW      1800.0  /* [ASSUMPTION] kappa in Eq.(8): monthly demand charge */
#define AS_SLACK_PENALTY         2.0     /* [ASSUMPTION] P_e in Eq.(11), normalised units per degC */
#define AS_INTERNAL_GAIN_KW      4.0     /* [ASSUMPTION] Q^gain internal heat per occupied room */
#define AS_SOLAR_GAIN_KW         3.0     /* [ASSUMPTION] Q^gain solar per room at full irradiance */
#define AS_TIME_COMPRESSION      900.0   /* [ASSUMPTION] SIL: 1 s wall-clock = 15 min building time */

#endif
