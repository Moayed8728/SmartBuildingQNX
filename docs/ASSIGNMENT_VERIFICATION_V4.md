# SCSE 3143 assignment — new v4 verification checklist

## Four engineering modules (assignment §3, p.2)

| Member | Source module and responsibility | C++ class / QNX functionality |
|---|---|---|
| M1 | `src/edge/sensor_node.cpp` | Timer-driven sensor sampling, ring buffer, noise/fault filtering, BMS simulated IRQ and QNX pulses |
| M2 | `src/edge/actuator_ctrl.cpp`, `src/edge/optimization_controller.cpp`, `src/edge/building_model.cpp` | 10-zone Watari EMS, new `carli_fcu_controller_thread` and three FCUs, priority-inheritance safety, watchdog |
| M3 | `src/broker/ipc_security_broker.cpp`, `src/common/sb_proto.cpp` | `name_attach`, `MsgReceive`, `MsgReply`, HMAC-SHA256, replay/role checks, `MsgDeliverEvent` |
| M4 | `src/telemetry/telemetry_genai_client.cpp`, `host/dashboard.py` | Telemetry, JSON/UDP bridge, deliberate stress workload, fault-injection harness |

The launcher `src/apps/SmartBuildingQNX.cpp` forks the 3 QNX processes and runs each experiment. Four distinct executables are also compiled so individual modules can run independently.

## Real-time tasks and explicit T_i, C_i, D_i, P_i

Values below are *engineering design constraints*; neither research paper specifies these QNX deadlines. `C_i` is an execution-time **budget**, not a formally proven WCET. This task table is backed by `src/common/sb_config.hpp`.

| Task | T_i real ms | C_i budget ms | D_i ms | P_i | Owner |
|---|---:|---:|---:|---:|---|
| `bms_irq` | sporadic >=2000 | 0.5 | 1 | 63 | M1 |
| `safety_actuator` | sporadic >=2000 | 2 | 10 | 62 | M2 |
| `watchdog` | 100 | 1 | 100 | 61 | M2 |
| `actuator_output` | 50 | 2 | 20 | 57 | M2 |
| `sensor_sampler` | 100 | 5 | 50 | 55 | M1 |
| `ipc_broker` | client-driven | 2 | 20 | 45 / inherited sender | M3 |
| **`carli_fcu_control`** | **133** | **10** | **100** | **43** | **M2** |
| `diag_dump` | sporadic >=2000 | 120 | 400 | 40 | M4 |
| `edge_cmd` | event-driven | 2 | 500 | 36 | M3 |
| `publisher` | 200 | 5 | 200 | 30 | M1 |
| `opt_controller` | 1000 | 200 | 1000 | 20 | M2 |
| `telemetry` | event-driven | 5 | 500 | 15 | M4 |
| `fi_harness` | 500 | 5 | 500 | 14 | M4 |
| `security_fuzzer` | 700 | 5 | 700 | 12 | M4 |

**Two control times:** Watari 15 minutes virtual = 1000ms wall clock; Carli 2 minutes virtual ≈ 133ms wall. The approximate Carli conversion produces a 0.25% rounding drift, documented in `sb_config.hpp`. These are NOT physical sensor-acquisition frequencies in the research papers.

## Concurrency scenarios

- `race`: unsafe optimizer/safety control-table access, should show `lost_safety_overrides > 0` (expected failed integrity baseline).
- `inversion`: ordinary mutex, priority-62 safety waits while priority-40 diagnostics preempt the priority-20 optimizer; should show safety deadline misses on native QNX.
- `resolved`: priority-inheritance mutex, same main control architecture; must show zero lost updates and **all monitored critical tasks** meeting deadlines on native QNX. `src/edge/edge_node.cpp` now checks every monitored task's deadline AND execution budget when compiled for QNX.

A `PASS` in faulty modes means the expected fault was demonstrated; it does not imply a safe application.

## Required evidence & status

| Criterion | At ZIP creation | Still required on your PC |
|---|---|---|
| Actual published application and source-aligned components | Code + detailed symbol mapping included | Show article page/figure while presenting |
| Four modules, three QNX processes, C++17 | All source and project files provided | Momentics QNX x86_64 build |
| Four+ real-time tasks | 14 designed task categories | Confirm `SCHED_FIFO` priorities on QNX |
| 2 interacting concurrency problems | Code for race, inversion, resolved | Save **native QNX** baseline/fix evidence |
| Real-time timing parameters | Config + printout + CSV support | Capture kernel timestamps or `.kev` trace |
| Security design | HMAC-SHA256, replay checks, RBAC | Execute attack tests natively |
| Exact variables from paper | Paper-facing identifiers & inline mapping + `PAPER_VARIABLES_CPP.md` | Dr. can inspect mapping directly |
| Model regression tests | 21/21 pass locally | Can optionally run on QNX with `make test` |
| Three RTOS comparison | Not created by source | Required in technical report: QNX vs two other RTOSes |
| Individual participation/report/video | Not a code deliverable | Required separately under rubric |

**Validation limitation:** Local `HOST=1` uses POSIX test fallback. Linux does not provide the required QNX real-time scheduling semantics. A host inversion test may show `CHECK_LOGS` because no QNX `SCHED_FIFO` priority inheritance occurs. That is expected; do not substitute these logs for the QNX demonstration.

**Security limitation:** The project demonstrates HMAC and replay validation but default demo secrets are stored with the source. They MUST be replaced outside a real development/demo environment.
