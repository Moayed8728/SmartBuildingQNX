# SmartBuildingQNX v4 C++: Research → Sensor → Variable → Actuator → Source Code

**Two related, but not identical, published systems:**

1. Watari et al. (2024), *Online Energy Management Framework for Smart Buildings With Low-Complexity Estimators*, IEEE Embedded Systems Letters, DOI: 10.1109/LES.2023.3275276. **Primary EMS model:** 10 zones, 3 buildings, PV, Li-ion battery, grid, base loads, HVAC, 15-minute planning and low-complexity estimators.
2. Carli et al. (2020), *IoT Based Architecture for Model Predictive Control of HVAC Systems in Smart Buildings*, Sensors 20(3):781, DOI: 10.3390/s20030781. **Detailed IoT/HVAC example:** sensor network, fan-coil actuators, gateway/database/dashboard, 36 m² lab with 3 FCUs and 2-minute local MPC.

**Definition of fidelity:** "Paper" means a directly supported component, symbol or equation. "Adaptation" means the QNX simulator explicitly does something neither paper actually built. **We do NOT claim both papers describe the same campus or an original combined installation.**

## 1. Architecture source-to-code map

| Paper component / evidence | Implementation | Status |
|---|---|---|
| Watari Fig.1 10-zone HVAC / battery / PV / utility grid | `src/edge/building_model.cpp`, `src/common/case_study.hpp` | Paper components; synthetic plant |
| Watari Fig.2 database → estimators → optimization | `building_database.cpp`, `thermal_comfort_estimator.cpp`, `electrical_load_estimator.cpp`, `optimization_controller.cpp` | Paper controller stages; simplified solver |
| Watari Sec.II-A Eq.(1) grid/PV/battery = HVAC+load | `building_model.cpp`, `sb_proto.cpp`, IPC broker physics validation | Paper electrical identity |
| Watari Sec.II-A Eq.(2)-(4) battery SOC/current/voltage | `building_model.cpp` `bat_current()` / `integrate()` | Paper structure; assumed pack voltage/internal resistance |
| Watari Sec.II-A Eq.(5)-(7) thermal evolution and HVAC COP/power | `building_model.cpp`, `optimization_controller.cpp` | Zones 1–9 use Watari zone dynamics; zone 0 is Carli representative adaptation |
| Watari Sec.II-C Eq.(10) least-squares PMV comfort model | `thermal_comfort_estimator.cpp` | Simplified least-squares estimator |
| Watari Sec.II-C decision-tree load estimator, depth 5 | `electrical_load_estimator.cpp` | Bounded decision tree; synthetic history |
| Watari Sec.II-D Eq.(11) objective and Eq.(12)-(14) comfort | `optimization_controller.cpp` | Bounded grid-based approximate optimizer, not IPOPT |
| Carli Sec.3.1 Fig.1 IoT edge / gateway / database / controller / actuators | `sensor_node.cpp`, `ipc_security_broker.cpp`, `building_database.cpp`, `actuator_ctrl.cpp` | Application architecture; QNX native IPC adaptation of original MQTT network |
| Carli Sec.5.1 Figs.3–4 actual multi-sensor, occupancy sensor, multi-meter, gateway | `sensor_node.cpp`, `external_feeds.cpp`, `building_model.cpp` | Virtual inputs from representative lab and Watari zones |
| Carli Sec.5.1 Fig.3 three fan-coil actuators, 36 m² laboratory | `building_model.cpp` `P.lab.u_fcu[3]`, `CA_LAB_AREA_M2` | **Added representative zone-0 nested lab**; not Carli's actual physical Bari deployment |
| Carli Sec.3.2 Eq.(1) T(k) exponential thermal step | `building_model.cpp` `building_carli_local_tick()` | Paper formula applied to representative subzone |
| Carli Sec.3.2 Eq.(2) E(k) = η|Q_f|u(k) | `building_model.cpp`, `P.lab.E` | Paper model term, NOT added to Watari kWh |
| Carli Sec.4.1 Eq.(13) PMV' | `building_model.cpp`, `external_feeds.cpp` | Formula, humidity conversion described below |
| Carli Sec.4.2 Eq.(15) horizon objective | `building_model.cpp` `carli_cost_constant_u()` | **Bounded constant-action approximation**, not paper's MATLAB QP solver |
| Carli Sec.5.2 sample 2min, horizon 4h (120 steps), tau 3600s, eta .9 | `case_study.hpp`, `sb_config.hpp`, `carli_fcu_controller_thread()` | Source-derived virtual timing; chosen QNX priority/deadline |

## 2. Sensor-by-sensor mapping

| Sensor / input | Article evidence | Code field / meaning | Sensor vs derived |
|---|---|---|---|
| 10 × indoor room temperature | Watari Eq.(5); Carli Fig.3 | `sb_frame.t_in[z]` (Watari `T^in_{t,z}`) | simulated sensor |
| Relative humidity | Carli Eq.(8)-(12), Fig.3; Watari load-estimator inputs | `sb_frame.rh[z]` **percent**; local `phi` **fraction** | simulated sensor |
| Occupancy | Watari Eq.(12) `O_{t,z}`; Carli Fig.3 | `sb_frame.occ[z]`; Carli lab assumes occupancy within its one representative zone | simulated virtual occupancy |
| CO₂ concentration | Carli Sec.3.1 and Fig.5 | `sb_frame.co2_ppm[z]` | simulated sensor; synthetic generation rates |
| HVAC power meter | Watari Eq.(1),(7); Carli Fig.4 multi-meter | `sb_frame.p_ac_kw[z]` (`P^AC_{t,z}`) | simulated meter |
| Base load | Watari Eq.(1) `P^load_t` | `sb_frame.p_load_kw` | simulated meter |
| PV generation | Watari Eq.(1) `P^pv_t` | `sb_frame.p_pv_kw` | virtual PV model |
| Grid power | Watari Eq.(1) `P^grid_t` | `sb_frame.p_grid_kw` | derived/simulated meter |
| Battery current and voltage | Watari Eq.(2)-(4) | `sb_frame.i_bat_a`, `v_bat_v` | simulated BMS measurements |
| Battery SOC | Watari Eq.(2) | `sb_frame.soc` | **calculated**, not a dedicated sensor |
| Outdoor temperature | Watari Eq.(5), Carli Eq.(1), weather API | `t_out_c`, local `T_e` | **external weather feed**, not necessarily a physical sensor |
| Price | Watari Eq.(8) `xi_t` | `sb_frame.price`, `jepx_price()` | **virtual JEPX price input**, not physical sensor |
| Absolute humidity | Carli Eq.(9)-(12) `psi` | `P.lab.psi`, `absolute_humidity_gm3()` | **derived** from temperature and humidity |
| Predicted mean vote | Carli Eq.(13) `PMV_prime`; Watari Eq.(10) PMV fitting | `P.lab.PMV_prime` and `sb_frame.pmv[z]` | **computed comfort estimate**, not a dedicated PMV sensor |

## 3. Actuator-by-actuator mapping

| Actuator | Paper source | C++ implementation | Integrity caveat |
|---|---|---|---|
| 10 × HVAC power-control inputs | Watari Sec.II-A Eq.(6),(7) | `g.ctrl.u[10]` → `building_set_hvac()` | Watari aggregate zone-level control |
| 3 × variable-speed fan-coil motors | Carli Sec.5.1 Fig.3, Eq.(1) `u(k)` | `P.lab.u_fcu[3]` → `building_carli_local_tick()` | Representative laboratory **nested inside zone 0**; three identical scalar commands |
| Battery inverter charge/discharge | Watari Sec.II-A Eq.(1)-(4) | `g.ctrl.p_bat_kw`, `building_set_bat_cmd()` | Watari device; assumed pack dynamics |
| Battery emergency contactor | **Not explicitly described by either study** | `building_open_contactor()` | assignment-driven fault/safety extension only |

## 4. System boundaries and time bases

```
WATARI campus / 10 zones / solar PV / battery / grid
    | supervisory EMS every 15 minutes virtual (1000ms wall)
    v
    Watari HVAC u[t,0] = zone-0 electricity budget 0..1
    | [ASSUMPTION: student-defined budget mapping]
    v
CARLI representative lab inside zone 0 / 36 m² / 3 variable-speed FCUs
    | PMV', T, T_e, phi, psi, J=120, delta_h=120s
    | bounded fan-speed optimisation every 2 minutes virtual (133ms wall)
    v
    actual aggregate zone-0 HVAC consumption = 12.6 kW * mean FCU control
    | accounted ONCE in Watari Eq.(1), never Carli E(k) added to grid
    v
    Watari power grid, PV, storage, tariff, 10-zone feedback
```

Carli's original Bari lab never had Watari's PV/battery as published hardware. Watari's Osaka building never specified Carli's three FCUs. This integration is proposed for the QNX SIL project and must be described as such to the lecturer.

**Native QNX adaptation:** three processes, four engineering modules, timed tasks, IPC, HMAC-SHA256 integrity, replay protection, watchdog and controlled race/priority inversion experiments. These properties are the assignment contribution, **not published behavior** of either building.

**Source-level symbol dictionary:** `docs/PAPER_VARIABLES_CPP.md`. **Timing, outcomes and required evidence:** `docs/ASSIGNMENT_VERIFICATION_V4.md`. **Deviation and local-test records:** `docs/V4_CHANGES_AND_TESTS.md`.
