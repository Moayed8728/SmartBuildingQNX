#!/usr/bin/env python3
"""
rta.py -- fixed-priority Response-Time Analysis for the SmartBuildingQNX task set,
using C_i measured on the QNX target (max CLOCK_THREAD_CPUTIME_ID per job).

    R_i = J_i + C_i + B_i + sum_{j in hp(i)} ceil(R_i / T_j) * C_j   (Joseph & Pandya 1986,
    with measured release jitter J_i = max(start - intended release), i.e. kernel/timer latency)

B_i (blocking) comes from the shared control-table lock:
  PTHREAD_PRIO_INHERIT : B_i = longest critical section of a lower-priority task (EMS commit)
  PTHREAD_PRIO_NONE    : B_i additionally includes every medium-priority task that can
                         preempt the lock holder (here the 120 ms diagnostic dump) -> unbounded
                         in general; the analysis shows why the deadline is missed.
Usage:  python3 tools/rta.py /tmp/sbqnx_logs/resolved_jobs.csv [--protocol inherit|none] [--cs-ms X]
"""
import csv, math, sys, collections

args = sys.argv[1:]
if not args:
    print(__doc__); sys.exit(1)
path = args[0]
protocol = "inherit"
cs_ms = None
if "--protocol" in args: protocol = args[args.index("--protocol") + 1]
if "--cs-ms" in args: cs_ms = float(args[args.index("--cs-ms") + 1])

tasks = collections.OrderedDict()
with open(path) as f:
    for row in csv.DictReader(f):
        t = tasks.setdefault(row["task"], {"P": int(row["priority"]), "T": float(row["period_ms"]),
                                           "D": float(row["deadline_ms"]), "C": 0.0, "Rmeas": 0.0, "J": 0.0, "n": 0})
        cpu = max(0.0, float(row["cpu_us"]) / 1000.0)
        t["C"] = max(t["C"], cpu)
        t["Rmeas"] = max(t["Rmeas"], float(row["response_ms"]))
        t["J"] = max(t["J"], (float(row["start_us"]) - float(row["release_us"])) / 1000.0)
        t["n"] += 1

# Sporadic tasks: minimum inter-arrival = fault-injection spacing (sb_config.h)
for name in ("bms_irq", "safety_actuator", "edge_cmd"):
    if name in tasks and tasks[name]["T"] == 0: tasks[name]["T"] = 2000.0
# Process 3 medium-priority diagnostic dump shares CPU 0 (all threads pinned)
tasks["diag_dump(P3)"] = {"P": 40, "T": 2000.0, "D": 400.0, "C": 120.0, "Rmeas": float("nan"), "J": 0.0, "n": 0}

if cs_ms is None:
    cs_ms = 0.2 if protocol == "inherit" else 0.2
users = {"safety_actuator", "actuator_output", "publisher", "opt_controller"}   # tasks that lock the ctrl table

def blocking(name):
    if name not in users or name == "opt_controller": return 0.0
    pi = tasks[name]["P"]
    b = cs_ms                                        # one lower-priority critical section
    if protocol == "none":                           # medium tasks may preempt the holder
        b += sum(t["C"] for n, t in tasks.items() if 20 < t["P"] < pi and n not in users)
    return b

util = 0.0
print(f"Protocol: {protocol}   EMS critical section B = {cs_ms:.3f} ms   source: {path}\n")
print(f"| Task | P | T (ms) | D (ms) | C_meas (ms) | J_meas (ms) | B (ms) | R_analytic (ms) | R_measured (ms) | Schedulable |")
print(f"|---|---|---|---|---|---|---|---|---|---|")
for name, t in sorted(tasks.items(), key=lambda kv: -kv[1]["P"]):
    hp = [u for n, u in tasks.items() if u["P"] > t["P"]]
    B = blocking(name)
    R = t["J"] + t["C"] + B
    for _ in range(200):
        Rn = t["J"] + t["C"] + B + sum(math.ceil(R / u["T"]) * u["C"] for u in hp if u["T"] > 0)
        if abs(Rn - R) < 1e-9: break
        R = Rn
        if R > 10 * max(t["D"], 1): break
    ok = R <= t["D"] if t["D"] > 0 else True
    if t["T"] > 0: util += t["C"] / t["T"]
    rm = "-" if t["Rmeas"] != t["Rmeas"] else f"{t['Rmeas']:.3f}"
    print(f"| {name} | {t['P']} | {t['T']:.0f} | {t['D']:.1f} | {t['C']:.3f} | {t['J']:.3f} | {B:.3f} | {R:.3f} | {rm} | {'YES' if ok else 'NO'} |")
print(f"\nTotal CPU utilisation U = {util*100:.1f} %  (Liu & Layland bound for n tasks is >= 69.3 %)")
