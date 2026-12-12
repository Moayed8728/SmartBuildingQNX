# Changes from the uploaded SmartBuildingQNX v3 to v4 C++

1. Entire `src` was converted from C11 (`.c`, `.h`) to C++17 (`.cpp`, `.hpp`). `Makefile` uses `q++` in QNX and `g++` for host preflight. Atomic shared state is implemented using `std::atomic` and a tiny documented migration adapter; removed unsafe `memset` of the process-wide atomic object.
2. `actuator_ctrl.cpp` watchdog no longer reads shared `g.ctrl.trip` without synchronization. It reads `g.trip_latched_snapshot`, an atomic mirror updated by the safety thread and by the trip release inside their control-table critical sections. The deliberate `race` mode on the original shared table remains intact for the assignment.
3. Added Carli's real 36 m² one-room/three-FCU subsystem as a **representative subzone 0**, while preserving the ten Watari zones and the PV/battery grid model. The local controller is a separate 133ms timer-driven QNX thread (`carli_fcu_control`) and the physical thermal update uses Carli Eq.(1) every 2 virtual minutes. The new subsystem's fan-speed command is constrained by Watari's zone-0 energy budget. The two articles do not prescribe this integration and the adaptation is explicitly labeled.
4. Carli local model uses `T`, `T_e`, `u`, `phi`, `psi`, `PMV_prime`, `E`, `Q_f`, `eta`, `delta_h`, `tau`, `J`, `mu`, `lambda` and `w1..w4` in C++ or with exact inline comments. `phi` is correctly stored as fraction [0,1], not relative humidity percent. Binary IPC fields keep original names for compatibility with comments referencing paper symbols.
5. Carli local fan-speed optimization now evaluates the full 120-step objective terms using a **bounded constant-action action grid**. This is a simplified adaptation of Carli Eq.(15), not the published `quadprog` solution. The Watari DP optimizer also remains a documented approximation of IPOPT.
6. Critical 2-second simulated zone-0 safety cooling override is preserved against periodic local fan-speed updates.
7. Added `tests/test_paper_models.cpp` with 21 test assertions including the published parameters, Carli thermal equation, PMV formula, energy index, fan-coil outputs and Watari electrical balance.
8. The main launcher now checks child process exit status. The edge node produces `[EDGE_RESULT]` and on native QNX checks **every timed task's observed deadline misses and CPU budget overruns** in resolved mode. The Carli 2-minute controller is printed in QNX timing logs and stored in CSV.
9. Replaced outdated traceability documentation with accurate two-paper modeling boundaries and marked new components as study adaptation vs source-derived.

## Local verification at packaging

- `make HOST=1 all`: four executables compiled using g++ C++17.
- `make HOST=1 test`: 21/21 model checks passed.
- `./build/host-debug/SmartBuildingQNX resolved 8`: returned PASS (POSIX fallback only), `carli_ticks=60`, `lost_safety_overrides=0`, all three worker child processes completed.
- `./build/host-debug/SmartBuildingQNX race 8`: reproduced 3 lost safety overrides.
- Host-only `inversion 8` returned CHECK_LOGS with no safety deadline miss because the local Linux process lacks QNX FIFO scheduling. **Native QNX inversion still unverified** for v4. This is a limitation, not a hidden passing claim.

QNX cross-compilation was **not** possible in this container, so the first Momentics QNX build and run must be performed by the student. The old QNX success logs apply to a different CarliQNX_CPP project and are not v4 evidence.
