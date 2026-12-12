# Paper Symbols → C++17 Source: Watari 2024 + Carli 2020

**Rule required by the lecturer:** paper-derived fields use the same roman-letter symbols where possible. When subscripts, Greek letters or primes are not portable C++ identifiers, the **original paper symbol is written in the declaration comment** or in the corresponding function. The existing on-wire fields stay fixed so that the QNX broker's binary message layout remains compatible.

## Watari — main paper (2024), 10-zone EMS

| Original paper notation | Actual C++ identifier | Location | Unit / interpretation |
|---|---|---|---|
| `T^in_{t,z}` | `t_in[z]` | `sb_proto.hpp` → `sb_frame`; `building_model.hpp` → `building_state` | °C; 10 zones; Eq.(5), Eq.(10) |
| `T^out_t` | `t_out_c`, `weather_api_outdoor_temp()` | same plus `external_feeds.cpp` | °C, synthetic weather input; Eq.(5) |
| `P^grid_t` | `p_grid_kw` | same and `building_model.cpp` | kW; Eq.(1) |
| `P^pv_t` | `p_pv_kw` | same and `building_model.cpp` | kW; Eq.(1) |
| `P^bat_t` | `p_bat_kw`, `p_bat_cmd_kw` | same plus `actuator_ctrl.cpp` | kW; Eq.(1),(4) |
| `P^load_t` | `p_load_kw` | same | kW; Eq.(1) |
| `P^AC_{t,z}` | `p_ac_kw[z]` | same | kW; Eq.(1),(7) |
| `u_{t,z}` | `u[z]` | `sb_ctrl_table`, `sb_ctrl_view`, model | normalised 0–1; Eq.(7) |
| `SOC_t` | `soc` | `sb_frame`, `building_state` | fraction 0–1; Eq.(2) |
| `I^bat_t` | `i_bat_a` | same | A; Eq.(2)-(4) |
| `V^bat_t` | `v_bat_v` | same | V; Eq.(3)-(4) |
| `ξ_t` | `price`, `jepx_price()` | same / external feed | synthetic JPY/kWh; Eq.(8) |
| `O_{t,z}` | `occ[z]`, `occupancy_profile()` | same / external feed | 0 or 1; Eq.(12) |
| `τ_z` | `zone_tau_h(z)` | building model | hours, chosen within paper 3–7 h |
| `θ_0, θ_1` | `th0, th1` | `thermal_comfort_estimator.cpp` | least-squares PMV model; Eq.(10) |
| `ω` | `CS_OMEGA` | `case_study.hpp`, `optimization_controller.cpp` | 0.9, Eq.(11) |
| `T^set, T^lower, T^upper` | `t_set`, `t_lo`, `t_hi` | `sb_ctrl_view`, comfort estimator | °C, comfort bounds |

**Why not rename every on-wire field?** The broker and telemetry code share a C-style binary IPC frame. We preserve those ABI-facing names and place exact symbol comments in `src/common/sb_proto.hpp` and `src/edge/building_model.hpp`. Internal Carli controller local variables use paper-style names directly.

## Carli — supporting paper (2020), representative 36 m² lab

| Original paper symbol / specification | Actual C++ name | Location | Fidelity |
|---|---|---|---|
| `T(k)` | `T`, `P.lab.T`, `carli_T` | `building_model.cpp` local controller and `building_state` | Indoor temperature, Carli Eq.(1) |
| `T_e(k)` | `T_e`, `P.lab.T_e` | same | Weather input, Carli Eq.(1) |
| `u(k)` | `u`, `P.lab.u`, `carli_u` | same | Scalar fan speed 0–1, Eq.(1)-(2) |
| Three fan-coil units | `u_fcu[3]`, `carli_u_fcu[3]` | same | 3 actuators, Fig.3 and Sec.5.1; one scalar applied to all |
| `Δh` | `CA_DELTA_H_S`, `T_CARLI_FCU_MS` | `case_study.hpp`, `sb_config.hpp` | 120 s building time ≈133 ms wall time (compression assumption) |
| `τ` | `CA_TAU_S` | `case_study.hpp` | 3600 s in Carli Sec.5.2 |
| `Q_f` | `CA_Q_F` | `case_study.hpp` | -12 in cooling; paper magnitude 12; see unit caveat below |
| `η` | `CA_ETA` | `case_study.hpp` | 0.9 |
| `E(k)` | `E`, `P.lab.E`, `carli_E` | `building_model.cpp` | Carli energy MODEL term `η|Q_f|u(k)`, not kWh |
| `φ` (phi) | `phi`, `P.lab.phi`, `carli_phi` | `building_model.cpp` | **fraction 0–1**, as Eq.(9)–(12). The wire field `rh` is percent; convert via `/100`. |
| `ψ` (psi) | `psi`, `P.lab.psi`, `carli_psi` | same | g/m³ derived absolute humidity, Eqs.(9)–(12) approximation |
| `PMV'` | `PMV_prime`, `P.lab.PMV_prime`, `carli_PMV_prime` | same | Carli Eq.(13) |
| `h_1, h_2` | `CA_PMV_H1`, `CA_PMV_H2` | `case_study.hpp` | 0.20, 0.03 |
| `T_L, ψ_L` | `CA_PMV_TL_C`, `CA_PMV_PSIL_GM3` | same | 21.4°C, 10 g/m³ |
| `J` | `CA_J` | same | 120 × 2 min = 4 hours |
| `P_ref` | `CA_PREF` | same | 0 |
| `P_min, P_max` | `CA_PMV_MIN`, `CA_PMV_MAX` | same | -0.5, +0.5; caveat below |
| `μ(j)` | `mu` | `carli_cost_constant_u()` | occupancy time 09:00–16:00 |
| `λ(j)` | `carli_lambda()` | same | 0.5 noon–15:00; otherwise 1 |
| `w_1...w_4` | `CA_W1...CA_W4` | `case_study.hpp` | 1, 1, 1, 1000 |

## Scientific honesty / important caveats

1. **Different laboratories:** Watari's 10-zone Osaka campus and Carli's single 36 m² Bari laboratory are NOT the same installation. **Our integration of Carli as Watari zone 0 is a new student-defined representative subzone**. Zones 1..9 follow the Watari model; zone 0 follows Carli Eq.(1) on a 2-minute virtual cycle.
2. **Two independent optimization models:** The Watari controller uses a bounded HVAC/battery DP approximation; Carli's local controller uses 11 candidate *constant* fan-speed trajectories evaluated over `J=120` using the objectives of Carli Eq.(15). Neither is the paper's original IPOPT / MATLAB `quadprog` solver.
3. **Physical units of Carli `Q_f`:** The source Sec.5.2 reports magnitude 12; the demonstration uses -12 in the normalised equilibrium temperature term of Eq.(1). Do not claim this is a separately calibrated real FCU power in kW. Carli's `E(k)` is deliberately not added to Watari's grid kWh.
4. **Humidity approximation:** The existing `absolute_humidity_gm3()` uses a Murray vapour-pressure + ideal-gas conversion. It is consistent with the purpose of Carli Eqs.(8)–(12) but is not a word-for-word implementation of every printed algebraic conversion. The predictor keeps `ψ(j)=ψ(k)` constant over the horizon as required by Carli Eq.(14).
5. **Published PMV typo/inconsistency:** Carli Sec.5.2 contains a sentence assigning -0.5 to BOTH `P_min` and `P_max`. The study elsewhere discusses the conventional comfort range -0.5 to +0.5; we use those two bounds and flag the inconsistency rather than silently copying it.
6. **Safety contactor and deadlines:** The separate simulated BMS overcurrent ISR and battery contactor, QNX deadlines/priorities, IPC security, watchdog and fault campaigns are **assignment-driven extensions**, NOT published Carli hardware or documented Watari safety circuitry.
7. **Research results:** This SIL does not establish Watari's reported 5.7% savings or Carli's reported 18.6% energy savings. Synthetic data and virtual time cannot reproduce their experimental evidence.
