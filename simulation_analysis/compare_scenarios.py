"""Runs the base case and the two scenarios on the same random seeds, summarises every run and builds the table.

    python simulation_analysis/compare_scenarios.py run            # S0, S1, S2 x 10 seeds (about 20 min on 2 cores)
    python simulation_analysis/compare_scenarios.py run --scenarios S1 --seeds 42 7 --jobs 2
    python simulation_analysis/compare_scenarios.py table          # table only, from the stored indicators

    S0  base case: actuated signals      simulation_models/scenario_0_model/Configuration.sumocfg  -> simulation_output/scenario_0/
    S1  tuned actuated control           simulation_models/scenario_1_model/Configuration.sumocfg  -> simulation_output/scenario_1/
    S2  adaptive control via TraCI       simulation_models/scenario_2_model/RunSimulation.py       -> simulation_output/scenario_2/

Requires SUMO 1.27.0: pip install eclipse-sumo==1.27.0 libsumo==1.27.0 traci==1.27.0 sumolib==1.27.0

S0 and S1 have no TraCI control; they run through libsumo only to record the same corridor safety indicators as S2.
Each run becomes one row of <S>_indicators.csv (one row per seed). Kept afterwards: the 5-min edge output of every run
(edge_output/, gzipped) and, for the base case with seed 42, tripinfo and the counts at the detector positions. The
other SUMO outputs of a run are deleted. The table goes to simulation_analysis/results/scenario_comparison.md and .csv.
"""
import argparse, csv, gzip, importlib.util, json, statistics as st, subprocess, sys, time
from collections import Counter, defaultdict
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
MODELS, OUT, RES = ROOT / "simulation_models", ROOT / "simulation_output", ROOT / "simulation_analysis" / "results"
SEEDS = [42, 7, 123, 2026, 99, 1, 2, 3, 4, 5]
SCEN = {"S0": ("scenario_0", "base case"), "S1": ("scenario_1", "tuned actuated"), "S2": ("scenario_2", "TraCI")}
KEEP = ["tripinfo.xml", "observed_edges.xml"]

ORIGINS = {"A3shs": "A3 via Sihlhochstrasse", "A3brunau": "A3 via Brunau exit", "tunnelWB": "Tunnelstrasse", "sihltal": "Sihltal",
           "bederWB": "Bederstrasse", "schimSE": "Schimmelstrasse", "sihlhSB": "Sihlhölzlistrasse", "giesshW": "Giesshübelstrasse west"}
LOCATIONS = {"Allmendstrasse to K653": ["27038301", "437752160", "38687028"], "Manessestrasse before K18": ["39013712#0", "548701320"],
             "Sihlhochstrasse before terminal": ["44774431", "210731931#0"], "Brunau exit ramp": ["24150898", "189484004#0"],
             "A3 entry (model boundary)": ["137477226"], "Tunnelstrasse": ["24043178#0"], "Giesshübelstrasse southbound": ["1507826992"]}


def xml_file(path):
    """an output file, or its gzipped copy"""
    return path if path.exists() else gzip.open(str(path) + ".gz")


def load_runsim():
    spec = importlib.util.spec_from_file_location("runsim", MODELS / "scenario_2_model" / "RunSimulation.py")
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    return mod


def run_plain(sc, seed):
    """S0 or S1 (no TraCI control) through libsumo, with the same corridor safety meter as S2"""
    import libsumo as tc
    rs = load_runsim(); name = f"{sc}_s{seed}"; folder = MODELS / (SCEN[sc][0] + "_model")
    tc.start(["sumo", "-c", str(folder / "Configuration.sumocfg"), "--seed", str(seed), "--output-prefix", name + "_",
              "--tripinfo-output.write-undeparted", "true", "--no-step-log", "true", "--no-warnings", "true"])
    meter = rs.SafetyMeter(tc)
    while tc.simulation.getMinExpectedNumber() > 0 and tc.simulation.getTime() < 32400:
        tc.simulationStep(); meter.step()
    tc.close()
    (OUT / SCEN[sc][0] / f"{name}_corridor.json").write_text(json.dumps(dict(safety=meter.result()), indent=1), encoding="utf-8")


def run_one(sc, seed):
    py = sys.executable
    cmd = {"S0": [py, __file__, "_plain", "S0"],
           "S1": [py, __file__, "_plain", "S1"],
           "S2": [py, MODELS / "scenario_2_model" / "RunSimulation.py", "--quiet"]}[sc]
    subprocess.run([str(c) for c in cmd] + ["--seed", str(seed)],
                   check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, cwd=ROOT)


def summarise(sc, seed):
    """all report indicators of one run"""
    d, name = OUT / SCEN[sc][0], f"{sc}_s{seed}"
    tl, stops, out, by_o, before = [], [], 0, defaultdict(list), 0.0
    for _, el in ET.iterparse(xml_file(d / f"{name}_tripinfo.xml")):
        if el.tag == "tripinfo":
            before += float(el.get("departDelay", 0) or 0)   # waiting before entering the network (until 09:00 if never entered)
            if float(el.get("depart")) < 0: out += 1
            else:
                x = float(el.get("timeLoss")); tl.append(x); stops.append(int(el.get("waitingCount", 0)))
                by_o[el.get("id").split("__")[0]].append(x)
            el.clear()
    s = ET.parse(d / f"{name}_statistics.xml").getroot()
    W = Counter()
    for e in ET.parse(xml_file(d / f"{name}_ind_edges.xml")).getroot().iter("edge"): W[e.get("id")] += float(e.get("waitingTime", 0)) / 3600
    saf = json.loads((d / f"{name}_corridor.json").read_text(encoding="utf-8"))["safety"]
    r = {"scenario": sc, "seed": seed,
         "Total delay (veh-h)": (sum(tl) + before) / 3600, "Time loss inside the network (veh-h)": sum(tl) / 3600,
         "Waiting before entering the network (veh-h)": before / 3600, "Mean time loss per trip (s)": st.mean(tl),
         "95th-percentile time loss (s)": sorted(tl)[int(0.95 * len(tl))], "Mean stops per trip": st.mean(stops),
         "Completed or running trips": len(tl), "Vehicles not entered at 09:00": out,
         "Collisions": int(s.find("safety").get("collisions")), "Emergency braking events": int(s.find("safety").get("emergencyBraking"))}
    for o, label in ORIGINS.items(): r[f"Mean time loss, {label} (s)"] = st.mean(by_o[o]) if by_o[o] else None
    for loc, edges in LOCATIONS.items(): r[f"Waiting, {loc} (veh-h)"] = sum(W[e] for e in edges)
    r.update({"Hard braking on the A3 corridor (>= 3 m/s2, veh-s)": saf["hard_braking_veh_s"],
              "Hard braking at more than 50 km/h (veh-s)": saf["hard_braking_above_50kmh_veh_s"],
              "Very hard braking (>= 4.5 m/s2, veh-s)": saf["very_hard_braking_veh_s"],
              "Cars that braked hard at least once": saf["cars_with_hard_braking"],
              "Speed spread between moving cars on the A3 corridor (km/h)": saf["speed_spread_kmh"]})
    return r


def indicator_file(sc):
    return OUT / SCEN[sc][0] / f"{sc}_indicators.csv"


def read_indicators(sc):
    f = indicator_file(sc)
    if not f.exists(): return {}
    with open(f, newline="", encoding="utf-8") as fh:
        return {int(r["seed"]): {k: (float(v) if v not in ("", None) else None) for k, v in r.items()} for r in csv.DictReader(fh)}


def write_indicators(sc, rows):
    R = read_indicators(sc)
    for r in rows: R[r["seed"]] = r
    order = sorted(R, key=lambda s: SEEDS.index(s) if s in SEEDS else 99 + s)
    keys = [k for k in R[order[0]] if k != "scenario"]
    with open(indicator_file(sc), "w", newline="", encoding="utf-8") as fh:
        w = csv.writer(fh); w.writerow(keys)
        for s in order:
            w.writerow(["" if R[s][k] is None else int(R[s][k]) if float(R[s][k]).is_integer() else R[s][k] for k in keys])


def gz(src, dst):
    with open(src, "rb") as a, gzip.open(dst, "wb") as b: b.write(a.read())


def job(sc, seed, keep):
    t0 = time.time(); run_one(sc, seed); r = summarise(sc, seed)
    d, name = OUT / SCEN[sc][0], f"{sc}_s{seed}"
    (d / "edge_output").mkdir(exist_ok=True)
    gz(d / f"{name}_ind_edges.xml", d / "edge_output" / f"{name}_ind_edges.xml.gz")
    if sc == "S0" and seed in keep:
        for f in KEEP: gz(d / f"{name}_{f}", d / f"{name}_{f}.gz")
    for p in d.glob(f"{name}_*"):
        if p.suffix != ".npz" and p.name.endswith((".xml", ".log", ".json", ".csv")): p.unlink()
    print(f"{sc} seed {seed}: {r['Total delay (veh-h)']:,.0f} veh-h, {r['Vehicles not entered at 09:00']} not entered, "
          f"{time.time() - t0:.0f} s", flush=True)
    return r


def table():
    R = {sc: read_indicators(sc) for sc in SCEN}
    seeds = sorted(set.intersection(*[set(v) for v in R.values()]), key=lambda s: SEEDS.index(s) if s in SEEDS else 99)
    if not seeds: sys.exit("no seed has runs for every scenario")
    keys = [k for k in R["S0"][seeds[0]] if k not in ("scenario", "seed")]
    count_like = ("Vehicles", "Collisions", "Emergency", "Completed")
    md = [f"# Base case and scenarios: mean over {len(seeds)} seeds ({', '.join(map(str, seeds))})\n",
          "Built with `simulation_analysis/compare_scenarios.py table`. SUMO 1.27.0, full demand (18,269 vehicles), 05:45-09:00,",
          "edge indicators for 06:00-09:00, trip indicators for all trips. Total delay = time loss inside the network + waiting",
          "before entering it (vehicles not entered by 09:00 count until 09:00). \"better\" = number of seeds in which the",
          "scenario is lower than S0.\n",
          "| Indicator | " + " | ".join(f"{sc} {SCEN[sc][1]}" for sc in SCEN) + " | S1 vs S0 | S2 vs S0 | better S1 / S2 |",
          "|---|" + "---:|" * (len(SCEN) + 3)]
    rows = []
    for k in keys:
        v = {sc: [R[sc][s][k] for s in seeds] for sc in SCEN}
        if any(x is None for vv in v.values() for x in vv): continue
        m = {sc: st.mean(v[sc]) for sc in SCEN}
        dec = 1 if any(c in k for c in count_like) or "km/h)" in k or "stops" in k or ("veh-h)" in k and "Total" not in k) else 0
        f = lambda x: f"{x:,.{dec}f}"
        ch = lambda sc: (f"{m[sc] - m['S0']:+.1f}" if k.startswith(count_like) else
                         (f"{100 * (m[sc] - m['S0']) / m['S0']:+.0f} %" if m["S0"] else ""))
        wins = " / ".join(str(sum(y < x for x, y in zip(v["S0"], v[sc]))) for sc in ("S1", "S2"))
        md.append(f"| {k} | " + " | ".join(f(m[sc]) for sc in SCEN) + f" | {ch('S1')} | {ch('S2')} | {wins} |")
        rows.append(dict(indicator=k, **{f"{sc}_mean": round(m[sc], 3) for sc in SCEN},
                         **{f"{sc}_seed{s}": round(x, 3) for sc in SCEN for s, x in zip(seeds, v[sc])}))
    md.append("\nTotal delay per seed (veh-h): " + "; ".join(
        f"seed {s}: " + " / ".join(f"{sc} {R[sc][s]['Total delay (veh-h)']:,.0f}" for sc in SCEN) for s in seeds) + ".")
    RES.mkdir(parents=True, exist_ok=True)
    (RES / "scenario_comparison.md").write_text("\n".join(md) + "\n", encoding="utf-8")
    with open(RES / "scenario_comparison.csv", "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
    print("\n".join(md))


def main():
    ap = argparse.ArgumentParser(); sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run"); r.add_argument("--scenarios", nargs="+", default=list(SCEN)); r.add_argument("--seeds", nargs="+", type=int, default=SEEDS)
    r.add_argument("--jobs", type=int, default=2); r.add_argument("--keep-raw", nargs="*", type=int, default=[42])
    sub.add_parser("table")
    pl = sub.add_parser("_plain"); pl.add_argument("sc", choices=["S0", "S1"]); pl.add_argument("--seed", type=int, required=True)
    a = ap.parse_args()
    if a.cmd == "_plain": run_plain(a.sc, a.seed); return
    if a.cmd == "table": table(); return
    for sc in a.scenarios: (OUT / SCEN[sc][0]).mkdir(parents=True, exist_ok=True)
    jobs = [(sc, s) for s in a.seeds for sc in a.scenarios]
    with ThreadPoolExecutor(max_workers=a.jobs) as ex:
        res = list(ex.map(lambda j: job(*j, set(a.keep_raw)), jobs))
    for sc in a.scenarios:
        write_indicators(sc, [r for (s_, _), r in zip(jobs, res) if s_ == sc])
    table()


if __name__ == "__main__":
    main()
