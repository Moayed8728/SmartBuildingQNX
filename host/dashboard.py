#!/usr/bin/env python3
"""
dashboard.py -- MEMBER 4 host-side bridge: live dashboard + GenAI advisor.
Corresponds to the end-user "Dashboards" on an IP device in the supporting
article's IoT architecture (Carli et al. 2020, Fig. 1 and Fig. 5: indoor
temperature, humidity, CO2 and PMV gauges).

Runs on the host PC. The QNX telemetry_genai_client sends one JSON packet per
validated frame to UDP 5005 (QEMU user networking reaches the host at 10.0.2.2;
for VMware/VirtualBox set SB_HOST_IP on the target to the host-only adapter IP).

  python3 host/dashboard.py                 # live table + CSV log + rule-based advisor
  ANTHROPIC_API_KEY=... python3 host/dashboard.py --genai   # adds an LLM energy advisor

Standard library only. The GenAI call is offloaded here on purpose: the QNX edge
keeps its deterministic control path and never waits for a cloud model.
"""
import csv, json, os, socket, sys, time, urllib.request

PORT = int(os.environ.get("SB_UDP_PORT", "5005"))
USE_GENAI = "--genai" in sys.argv
MODEL = os.environ.get("SB_GENAI_MODEL", "claude-haiku-5-5")


def rule_advice(p):
    tips = []
    hot = [z for z in p["zones"] if z["occ"] and z["PMV"] > 0.5]
    if hot:
        tips.append(f"{len(hot)} occupied zone(s) above PMV +0.5")
    if any(z["CO2"] > 1000 for z in p["zones"]):
        tips.append("CO2 > 1000 ppm: increase ventilation")
    if p["price_JPY"] > 15 and p["P_bat_kW"] <= 0:
        tips.append("price peak: battery should discharge")
    if p["P_pv_kW"] > 60 and p["SOC"] < 0.85 and p["P_bat_kW"] >= 0:
        tips.append("PV surplus: consider charging")
    if p["trip"]:
        tips.append("BATTERY TRIP ACTIVE (safety override)")
    if p["sensor_fault_mask"]:
        tips.append(f"sensor fault mask 0x{p['sensor_fault_mask']:x}")
    return "; ".join(tips) or "nominal"


def genai_advice(p):
    key = os.environ.get("ANTHROPIC_API_KEY")
    if not key:
        return "(set ANTHROPIC_API_KEY to enable)"
    summary = {k: p[k] for k in ("t_sim_h", "P_grid_kW", "P_pv_kW", "P_bat_kW", "SOC", "price_JPY", "avg_PPD")}
    summary["zones_over_band"] = sum(1 for z in p["zones"] if z["occ"] and z["PMV"] > 0.5)
    body = json.dumps({
        "model": MODEL, "max_tokens": 120,
        "messages": [{"role": "user", "content":
            "You advise a smart-building energy manager (10 HVAC zones, 300 kWh battery, 100 kW PV, "
            "JEPX prices). In two short sentences, give one actionable recommendation for the facility "
            f"manager based on this telemetry: {json.dumps(summary)}"}]}).encode()
    req = urllib.request.Request("https://api.anthropic.com/v1/messages", data=body, headers={
        "x-api-key": key, "anthropic-version": "2023-06-01", "content-type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=10) as r:
            return json.loads(r.read())["content"][0]["text"].strip()
    except Exception as e:  # network errors must never affect the dashboard
        return f"(GenAI unavailable: {e.__class__.__name__})"


def main():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("0.0.0.0", PORT))
    out = open(f"telemetry_{time.strftime('%Y%m%d_%H%M%S')}.csv", "w", newline="")
    w = csv.writer(out)
    w.writerow(["recv_time", "mode", "seq", "t_sim_h", "P_grid_kW", "P_pv_kW", "P_bat_kW", "SOC",
                "price", "trip", "cost_JPY", "avg_PPD"] + [f"T{z}" for z in range(10)] + [f"u{z}" for z in range(10)])
    print(f"Listening on UDP {PORT} ... (Ctrl+C to stop)")
    n = 0
    while True:
        data, addr = s.recvfrom(4096)
        try:
            p = json.loads(data)
        except ValueError:
            continue
        n += 1
        h = p["t_sim_h"] % 24
        temps = " ".join(f"{z['T']:4.1f}" for z in p["zones"])
        co2 = sum(z["CO2"] for z in p["zones"]) / len(p["zones"])
        pmv = sum(z["PMV"] for z in p["zones"] if z["occ"]) / max(1, sum(z["occ"] for z in p["zones"]))
        print(f"[{p['mode']:9s}] {int(h):02d}:{int((h % 1) * 60):02d} grid={p['P_grid_kW']:6.1f}kW "
              f"pv={p['P_pv_kW']:5.1f} bat={p['P_bat_kW']:+6.1f} soc={p['SOC']*100:4.1f}% "
              f"price={p['price_JPY']:4.1f} CO2={co2:4.0f}ppm PMV(occ)={pmv:+.2f} | T: {temps} | {rule_advice(p)}")
        w.writerow([time.time(), p["mode"], p["seq"], p["t_sim_h"], p["P_grid_kW"], p["P_pv_kW"],
                    p["P_bat_kW"], p["SOC"], p["price_JPY"], p["trip"], p["cost_JPY"], p["avg_PPD"]]
                   + [z["T"] for z in p["zones"]] + [z["u"] for z in p["zones"]])
        out.flush()
        if USE_GENAI and n % 25 == 0:
            print("   GenAI advisor:", genai_advice(p))


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
