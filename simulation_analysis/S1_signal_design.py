"""Scenario S1: designs the improved actuated signal programs (S1_C120_shs) from the base case.

S1 keeps the phases, phase order and amber times of the base case and changes only the green times:

  1. Max greens from the demand, per junction (Webster). For the busiest hour of each junction, the lane flows of
     Demand.xml give each phase the share of green it needs: a linear program finds the smallest green fractions
     phi_i that serve every lane (lane flow / 1800 veh/h, permitted 'g' movements at half rate), Y = sum(phi_i).
     Every junction is designed at the cycle cap (120 s): max green_i = phi_i / Y * (C - amber), at least 8 s.
  2. Min greens: time to clear the red-time arrivals of the phase's busiest lane, 2 + 2 s/veh, limited to 5-15 s.
  3. Detector settings: max-gap 2.0 s (base 3.0 s) and jam-threshold 30 s.
  4. Origin weight: the A3 via Sihlhochstrasse demand counts x 1.3 when the greens are split (trade-off at K16/K17).
Short netconvert steps (fixed green < 8 s) and amber phases keep their base values.

    python simulation_analysis/S1_signal_design.py           # -> results/S1_C120_shs_signals.add.xml, S1_C120_shs_greens.csv

The tlLogic elements written here are the ones in simulation_models/scenario_1_model/AdditionalFiles.xml.
Requires scipy.
"""
import csv, importlib.util
from collections import defaultdict
from pathlib import Path
import xml.etree.ElementTree as ET
from scipy.optimize import linprog

ROOT = Path(__file__).resolve().parents[1]
BASE = ROOT / "simulation_models" / "scenario_0_model"
RES = ROOT / "simulation_analysis" / "results"
SAT, PERMITTED, STARTUP, SHORT = 1800.0, 0.5, 2.0, 8          # veh/h/lane, 'g' share, s per green, s
HOURS = (6, 7, 8)
NAME, CAP, MAX_GAP, JAM, WEIGHT = "S1_C120_shs", 120, 2.0, 30, {"A3shs": 1.3}


def junction_names():
    spec = importlib.util.spec_from_file_location("rs", ROOT / "simulation_models" / "scenario_2_model" / "RunSimulation.py")
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    return mod.JUNCTIONS


def load():
    net = ET.parse(BASE / "Network.net.xml").getroot()
    conn = defaultdict(list)                       # (from, to) -> [(tl, linkIndex, lane)]
    for c in net.findall("connection"):
        if c.get("tl") and not c.get("from").startswith(":"):
            conn[(c.get("from"), c.get("to"))].append((c.get("tl"), int(c.get("linkIndex")), f'{c.get("from")}_{c.get("fromLane")}'))
    base = {t.get("id"): t for t in ET.parse(BASE / "AdditionalFiles.xml").getroot().findall("tlLogic")
            if t.get("programID") == "base_actuated"}
    fixed = {t.get("id"): [float(p.get("duration")) for p in t.findall("phase")] for t in net.findall("tlLogic")}
    dem = ET.parse(BASE / "Demand.xml").getroot()
    routes = {r.get("id"): r.get("edges").split() for r in dem.iter("route")}
    return conn, base, fixed, dem, routes


def lane_flows(conn, dem, routes, weight):
    flow = defaultdict(float)                      # (tl, lane, hour) -> veh/h
    lane_links = defaultdict(set)                  # (tl, lane) -> link indices
    for f in dem.iter("flow"):
        h = int(float(f.get("begin"))) // 3600
        if h not in HOURS:
            continue
        n = int(f.get("number")) * weight.get(f.get("id").split("__")[0], 1.0)
        r = routes[f.get("route")]
        for a, b in zip(r, r[1:]):
            cs = conn.get((a, b), [])
            for tl, idx, lane in cs:
                flow[(tl, lane, h)] += n / len(cs)
                lane_links[(tl, lane)].add(idx)
    return flow, lane_links


def design(tl, phases, fixed, lane_links, flow, cap):
    """phases: list of (duration, state, minDur, maxDur) of the base program. Returns new phases + report."""
    act = [i for i, p in enumerate(phases) if p[3] is not None and fixed[i] >= SHORT]
    keep = sum((p[3] if p[3] is not None else p[0]) for i, p in enumerate(phases) if i not in act)  # amber + short steps
    eff = {}
    for (t, lane), idx in lane_links.items():
        if t != tl:
            continue
        e = {}
        for i in act:
            st = phases[i][1]
            v = min((1.0 if st[k] == "G" else PERMITTED if st[k] == "g" else 0.0) for k in idx if k < len(st))
            if v > 0:
                e[i] = v
        if e:
            eff[lane] = e
    best = None
    for h in HOURS:                                 # design hour = hour with the largest Y
        q = {l: flow.get((tl, l, h), 0.0) for l in eff}
        lanes = [l for l in eff if q[l] > 0]
        if not lanes:
            continue
        A = [[-eff[l].get(i, 0.0) for i in act] for l in lanes]
        b = [-q[l] / SAT for l in lanes]
        r = linprog(c=[1.0] * len(act), A_ub=A, b_ub=b, bounds=[(0, None)] * len(act), method="highs")
        if r.status != 0:
            continue
        if best is None or r.fun > best[0]:
            best = (r.fun, h, list(r.x), q)
    if best is None:                                # no demand through this controller: keep base program
        return phases, dict(Y=0, hour="", cycle=sum(p[3] or p[0] for p in phases))
    Y, h, phi, q = best
    C = cap
    G = C - keep                                    # start-up loss happens inside the green in SUMO
    share = [p / Y if Y > 0 else 1 / len(act) for p in phi]
    g = {i: max(SHORT, s * G) for i, s in zip(act, share)}
    over = sum(g.values()) - G                      # floors pushed the cycle over C: take it from the big phases
    if over > 0:
        big = [i for i in act if g[i] > SHORT]
        tot = sum(g[i] - SHORT for i in big)
        for i in big:
            g[i] -= over * (g[i] - SHORT) / tot
    out = []
    for i, (d, st, mn, mx) in enumerate(phases):
        if i not in act:
            out.append((d, st, mn, mx)); continue
        mx_new = int(round(g[i]))
        crit = max((q[l] for l in eff if eff[l].get(i) == 1.0), default=0.0)
        mn_new = int(min(15, max(5, round(STARTUP + 2.0 * crit * (C - g[i]) / 3600))))
        out.append((mx_new, st, min(mn_new, mx_new), mx_new))
    return out, dict(Y=round(Y, 3), hour=f"{h:02d}", cycle=round(keep + sum(p[3] for i, p in enumerate(out) if i in act)))


def main():
    names = junction_names()
    conn, base, fixed, dem, routes = load()
    flow, lane_links = lane_flows(conn, dem, routes, WEIGHT)
    xml, rep = ["<additional>"], []
    for tl, logic in base.items():
        ph = [(float(p.get("duration")), p.get("state"), p.get("minDur") and float(p.get("minDur")),
               p.get("maxDur") and float(p.get("maxDur"))) for p in logic.findall("phase")]
        new, info = design(tl, ph, fixed[tl], lane_links, flow, CAP)
        rep.append(dict(junction=names.get(tl, tl), **info,
                        base_max_greens=" / ".join(f"{p[3]:.0f}" for p in ph if p[3] is not None),
                        new_max_greens=" / ".join(f"{p[3]:.0f}" for p in new if p[3] is not None),
                        new_min_greens=" / ".join(f"{p[2]:.0f}" for p in new if p[2] is not None)))
        xml.append(f'    <tlLogic id="{tl}" type="actuated" programID="{NAME}" offset="{logic.get("offset", "0")}">')
        xml.append(f'        <param key="max-gap" value="{MAX_GAP}"/><param key="detector-gap" value="2.0"/><param key="show-detectors" value="false"/>')
        xml.append(f'        <param key="jam-threshold" value="{JAM}"/>')
        for d, st, mn, mx in new:
            dur = mx if mx is not None else d
            xml.append(f'        <phase duration="{dur:.0f}" state="{st}"' + (f' minDur="{mn:.0f}" maxDur="{mx:.0f}"' if mx is not None else "") + "/>")
        xml.append("    </tlLogic>")
    xml.append("</additional>")
    RES.mkdir(parents=True, exist_ok=True)
    (RES / f"{NAME}_signals.add.xml").write_text("\n".join(xml) + "\n", encoding="utf-8")
    rep.sort(key=lambda r: int("".join(ch for ch in r["junction"].split("/")[0] if ch.isdigit()) or 999))
    with open(RES / f"{NAME}_greens.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(rep[0])); w.writeheader(); w.writerows(rep)
    for r in rep:
        print(f"  {r['junction']:5s} Y={r['Y']:<6} hour {r['hour']}  cycle {r['cycle']:>4}  max {r['new_max_greens']:22s} "
              f"(base {r['base_max_greens']})  min {r['new_min_greens']}")


if __name__ == "__main__":
    main()
