# SmartBuildingQNX v4 C++17 — Watari (2024) + Carli (2020) QNX SIL

**Goal:** satisfy SCSE 3143's real-time concurrency assignment while keeping every paper-derived sensor, actuator, mathematical symbol, device and timing concept traceable to its publication.

- **Main EMS paper:** Watari et al. (2024), *Online Energy Management Framework for Smart Buildings With Low-Complexity Estimators*, DOI `10.1109/LES.2023.3275276`.
- **Supporting IoT/HVAC paper:** Carli et al. (2020), *IoT Based Architecture for Model Predictive Control of HVAC Systems in Smart Buildings*, DOI `10.3390/s20030781`.
- **Crucial caveat:** This combined physical installation was NOT published by the authors. We simulate Carli's one 36m² three-FCU laboratory as a representative subzone (Watari zone 0) and explicitly document the integration assumptions. The other 9 Watari zones remain Watari-like.

## Four engineering modules, three QNX processes, four executables

| QNX role | C++17 files | Member |
|---|---|---|
| P1 edge sensors | `src/edge/sensor_node.cpp`, `building_model.cpp`, `external_feeds.cpp` | M1 |
| P1 actuators and controllers | `src/edge/actuator_ctrl.cpp`, `optimization_controller.cpp`, `thermal_comfort_estimator.cpp`, `electrical_load_estimator.cpp`, `building_database.cpp` | M2 |
| P2 IPC broker | `src/broker/ipc_security_broker.cpp`, `src/common/sb_proto.cpp` | M3 |
| P3 telemetry & fault injection | `src/telemetry/telemetry_genai_client.cpp`, `host/dashboard.py` | M4 |

The `SmartBuildingQNX` launcher forks and runs the three child processes directly with QNX native IPC. The Makefile also builds `edge_node`, `ipc_security_broker` and `telemetry_genai_client` as separate executables for module demonstration/testing. It is sufficient to upload the single **launcher** when using its default run mode, because its child processes are linked into that executable; alternatively, run the three helper binaries independently.

## QNX Momentics 8.0.3 setup

1. Extract this ZIP. It contains `ide-8.0.3-workspace/SmartBuildingQNX_v4_CPP/` **with `.project` and `.cproject` already inside**, next to `QNX-QEMU/` as in your old project.
2. Copy only the `SmartBuildingQNX_v4_CPP` project folder into your existing `C:\\Users\\mwyd8\\ide-8.0.3-workspace` folder. **Keep your original `SmartBuildingQNX`, `CarliQNX_CPP` and `QNX-QEMU` folders untouched.**
3. In Momentics: **File → Import → General → Existing Projects into Workspace**, browse to `SmartBuildingQNX_v4_CPP`, then Finish.
4. Run **Project → Clean**, then **Build Project**. This Makefile uses `q++ -Vgcc_ntox86_64` and C++17, producing:
   ```
   build/x86_64-debug/SmartBuildingQNX
   build/x86_64-debug/edge_node
   build/x86_64-debug/ipc_security_broker
   build/x86_64-debug/telemetry_genai_client
   ```
5. **Run → Run Configurations → QNX C/C++ Application**. Select project `SmartBuildingQNX_v4_CPP`, binary `build/x86_64-debug/SmartBuildingQNX`, target your existing QNX-QEMU, Upload remote directory `/tmp`, and Program arguments **`resolved 12`**. Run it before the fault baselines.
6. If resolved finishes, repeat with **`race 12`**, **`inversion 12`**, then **`all 12`**. Save the final console and `/tmp/sbqnx_logs/<mode>_jobs.csv` files for the report.

Only the QNX target can validate FIFO priority inversion or native `MsgSend/MsgReceive/MsgReply`; do **not** claim Linux results are QNX evidence.

## Build and test without a QNX toolchain (preflight only)

```sh
make HOST=1 clean
make HOST=1 -j4 all
make HOST=1 test
./build/host-debug/SmartBuildingQNX resolved 8
```

Local model tests check source parameters, Carli's Eq.(1), Eq.(2), Eq.(13), the three FCU commands, Watari's Eq.(1) grid balance, and the urgent cooling override.

## QNX scenario semantics

- `race`: intentionally unsafe shared control-table check/act sequence; expect `lost_safety_overrides > 0`. `PASS` means the fault was reproduced.
- `inversion`: mutex without inheritance; priority-20 controller holding it can be delayed by priority-40 diagnostics while priority-62 safety is blocked; expect safety misses on a suitable **single-core QNX** target.
- `resolved`: mutex with `PTHREAD_PRIO_INHERIT`, no lost override and zero observed deadline/budget misses across all monitored tasks on native QNX. `PASS` means observed constraints were met in that run; measured maxima are NOT a proof of formal WCET.

### Known research and security deviations

The Watari optimiser is bounded DP rather than IPOPT; the Carli local optimiser scores fixed candidate fan-speed trajectories instead of solving the paper's full time-varying MATLAB `quadprog` problem. Artificial time compression is 900×, and `133ms` wall time approximates Carli's 120s virtual interval. Power and comfort data are simulated, not measurements from the original buildings. Battery fault and contactor devices are assignment-driven extensions rather than published hardware. HMAC-SHA256 is implemented but default development keys must be replaced outside the classroom.

**Start here for lecturer inspection:** `docs/TRACEABILITY.md` and `docs/PAPER_VARIABLES_CPP.md`.

**Assignment evidence:** `docs/ASSIGNMENT_VERIFICATION_V4.md` and `docs/V4_CHANGES_AND_TESTS.md`.

Remember to declare AI use in the academic submission and to show actual team contributions via Git.
