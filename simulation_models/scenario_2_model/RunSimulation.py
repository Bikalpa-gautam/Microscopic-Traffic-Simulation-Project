"""Scenario 2: adaptive, downstream-aware signal control with TraCI (S2).

Run from anywhere (paths are resolved from this file):

    python RunSimulation.py                     # seed 42 -> simulation_output/scenario_2/S2_s42_*
    python RunSimulation.py --seed 7            # another random seed
    python RunSimulation.py --gui               # watch it in sumo-gui (slower; needs the traci package)
    python RunSimulation.py --set T_MAX=120     # change a parameter (names in P)
    python RunSimulation.py --write-additional  # regenerate the generated part of AdditionalFiles.xml after changing
                                                # SEG_MIN, DET_IN, DET_OUT or EXT
    python RunSimulation.py --sumo "--fcd-output fcd.xml"   # further SUMO options

Requires SUMO 1.27.0 and the Python packages libsumo, traci and sumolib of the same version
(pip install eclipse-sumo==1.27.0 libsumo==1.27.0 traci==1.27.0 sumolib==1.27.0).

AdditionalFiles.xml holds the base-case programs (loaded last, so SUMO starts with them) and the S2 programs. This
script switches every signal to the S2 program at the start and then supervises it. The base case itself is
simulation_models/scenario_0_model.

Signal control (TraCI supervisor on top of the actuated base programs; it decides only WHEN a green ends):
  B  Pressure-based extension: a green that reaches its base max green may continue, up to EXT x the base max,
     while its cars can move (exit not blocked), its pressure is higher than that of every waiting green (or it
     has motorway priority, rule D) and no waiting green has been red longer than T_MAX s.
  C  Safe switching: a green is ended early only when no moving car is in its dilemma zone; a green at its max
     waits up to SAFE_HOLD s for a gap. Greens are ended through SUMO's own phase change (setPhaseDuration 0).
  D  Motorway exit protection: when the queue on the Brunau exit ramp or on the Sihlhochstrasse fills more than
     RAMP_ON of the link, the signals serving it (K662 + K653, resp. K17) keep its green and end competing greens
     after MIN_CMP s. Priority stops below RAMP_OFF.
  A  Spillback protection (end a green whose movements are all blocked downstream) is implemented but OFF: it
     increased delay with realistic switching.
Pressure of a green = max over its movements with waiting cars of (approach fill - W_DOWN x exit fill); fills are
queue / length over road segments of at least SEG_MIN m (lanes before / after short lanes are added).
"""
import argparse, collections, json, os, re, shlex, time
from pathlib import Path
import xml.etree.ElementTree as ET

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUT = ROOT / "simulation_output" / "scenario_2"
SCENARIO, TAG = 2, "S2"

P = dict(SEG_MIN=150.0,      # m, approach and exit segments are at least this long
         DET_OUT=30.0,       # m, zone after the junction that must have room (exit start zone)
         BLOCK_HALT=2,       # an exit is blocked when this many cars stand in its start zone
         DET_IN=100.0,       # m, zone before the stop line where cars are assigned to their movement
         MIN_G=6.0,          # s, the supervisor never ends a green before this
         BLOCK_CONFIRM=6.0,  # s, rule A: all movements must stay blocked this long
         EXT=2.0,            # rule B: a green may run up to EXT x the base max green
         T_MAX=150.0,        # s, rule B: max red time of a waiting green while another is extended
         SAFE_HOLD=4.0,      # s, rule C: a green at its max waits at most this long for a gap in the traffic
         W_DOWN=1.0,         # weight of the exit fill in the pressure
         RAMP_ON=0.5,        # rule D: priority starts when the queue fills this share of a motorway exit link
         RAMP_OFF=0.3,       # rule D: ... and stops when it is back below this share
         MIN_CMP=10.0,       # s, rule D: a competing green is ended after this when the exit has priority
         USE_SPILL=0, USE_EXT=1, USE_RAMP=1)   # rule A off (tested: it makes things worse)

# Motorway exit links whose queue must not reach the A3 (rule D), with the number of signals downstream that
# give them priority: the Brunau exit ramp by K662/K663/K661 and then K653/K652/K650 (depending on the branch), the
# Sihlhochstrasse by K17.
RAMPS = {"24150898": 2,      # A3 exit Brunau (489 m)
         "32278541": 1}      # Sihlhochstrasse (675 m), first link after the A3 split

# SUMO traffic-light ids -> junction names used by the City of Zurich
JUNCTIONS = {"GS_1628127499": "K661", "GS_177014893": "K663", "GS_261616156": "K662", "GS_268131746": "K651",
             "GS_28851230": "K365", "GS_34403108": "K652", "GS_cluster_260746808_469720": "K27",
             "GS_cluster_260747053_4366172": "K25", "GS_cluster_4963456279_549319415": "K26", "K18_update1": "K18",
             "K638_update1": "K638", "K656_update1": "K656",
             "cluster_10862733156_12090791110_12090821547_2179283430_#5more": "K655",
             "cluster_2172694513_260746748_48932973_5300709216_#1more": "K17",
             "cluster_260746774_260746927_5728001583": "K16", "joinedS_1782405713_38439821": "K650",
             "joinedS_261617509_cluster_2179283407_2179283415_2179283419_2179283424_#3more": "K653"}

# A3 corridor watched by the safety meter
SECTIONS = {"A3": ["137477226"],
            "SHS1": ["38867855", "17051430", "298859191", "1296210318", "537948563"],
            "SHS2": ["32278541"]}
CORRIDOR = SECTIONS["A3"] + SECTIONS["SHS1"] + SECTIONS["SHS2"] + ["24150898", "189484004#0", "44774431", "210731931#0"]
GEN_BEGIN, GEN_END = "<!-- BEGIN generated by RunSimulation.py", "<!-- END generated by RunSimulation.py -->"


def is_green(state):
    return any(c in "Gg" for c in state) and "y" not in state.lower()


def base_programs():
    """the base_actuated tlLogic elements of AdditionalFiles.xml, as text"""
    txt = (HERE / "AdditionalFiles.xml").read_text(encoding="utf-8")
    return re.findall(r'<tlLogic [^>]*programID="base_actuated".*?</tlLogic>', txt, flags=re.S)


def build_inputs():
    """network geometry, signal links and the detector definitions the supervisor needs"""
    base = [ET.fromstring(t) for t in base_programs()]
    net = ET.parse(HERE / "Network.net.xml").getroot()
    length = {l.get("id"): float(l.get("length")) for e in net.findall("edge") if e.get("function") != "internal" for l in e.findall("lane")}
    succ, pred, via_into = collections.defaultdict(set), collections.defaultdict(set), collections.defaultdict(set)
    info = {}
    for tl in base:
        majors = [dict(index=k, state=p.get("state"), max=float(p.get("maxDur"))) for k, p in enumerate(tl.findall("phase"))
                  if p.get("minDur") and p.get("maxDur") and float(p.get("maxDur")) > float(p.get("minDur")) and is_green(p.get("state"))]
        info[tl.get("id")] = dict(majors=majors, links={})
    for c in net.findall("connection"):
        if c.get("from").startswith(":"): continue
        a, b = f'{c.get("from")}_{c.get("fromLane")}', f'{c.get("to")}_{c.get("toLane")}'
        succ[a].add(b); pred[b].add(a)
        if c.get("via"): via_into[b].add(c.get("via"))
        if c.get("tl") in info: info[c.get("tl")]["links"][int(c.get("linkIndex"))] = (a, b)

    def segment(lane, nxt):
        """lanes of the segment starting at `lane`, level by level, until SEG_MIN metres are reached"""
        levels, L, cur = [[lane]], length[lane], [lane]
        while L < P["SEG_MIN"] and len(levels) < 6:
            cur = sorted({q for x in cur for q in nxt.get(x, ()) if q in length})
            if not cur: break
            levels.append(cur); L += max(length[q] for q in cur)
        return levels

    seg_in, seg_out, used = {}, {}, set()
    for d in info.values():
        for i, (a, b) in d["links"].items():
            seg_in.setdefault(a, segment(a, pred)); seg_out.setdefault(b, segment(b, succ))
    for s in list(seg_in.values()) + list(seg_out.values()):
        for lv in s: used |= set(lv)
    det = []
    for l in sorted(used):
        det.append(f'    <laneAreaDetector id="q_{l}" lane="{l}" pos="0" endPos="{length[l] - 0.1:.2f}" period="100000" file="NUL" friendlyPos="true"/>')
    for l in sorted(seg_in):
        det.append(f'    <laneAreaDetector id="in_{l}" lane="{l}" pos="{max(0.0, length[l] - P["DET_IN"]):.2f}" endPos="{length[l] - 0.1:.2f}" period="100000" file="NUL" friendlyPos="true"/>')
    for b, levels in sorted(seg_out.items()):
        start = 0.0
        for lv in levels:
            if start >= P["DET_OUT"]: break
            for l in lv:
                det.append(f'    <laneAreaDetector id="o_{b}|{l}" lane="{l}" pos="0" endPos="{min(length[l], P["DET_OUT"] - start) - 0.05:.2f}" period="100000" file="NUL" friendlyPos="true"/>')
            start += max(length[l] for l in lv)
    zone = {b: [d.split('"')[1] for d in det if d.startswith(f'    <laneAreaDetector id="o_{b}|')] for b in seg_out}
    # rule D: detectors on the motorway exit links, and the signal links that serve their traffic
    edge_lanes = collections.defaultdict(list)
    for l in length: edge_lanes[l.rsplit("_", 1)[0]].append(l)
    tl_of = collections.defaultdict(list)
    for tl, d in info.items():
        for i, (a, b) in d["links"].items(): tl_of[(a, b)].append((tl, i))
    ramp_links = collections.defaultdict(dict)    # tl -> {link index: ramp edge}
    for r, n_sig in RAMPS.items():
        for l in edge_lanes[r]:
            det.append(f'    <laneAreaDetector id="r_{l}" lane="{l}" pos="0" endPos="{length[l] - 0.1:.2f}" period="100000" file="NUL" friendlyPos="true"/>')
        front, seen = [(r, n_sig)], set()          # walk edge by edge (lanes change between junctions)
        while front:
            e, left = front.pop()
            if (e, left) in seen: continue
            seen.add((e, left))
            for a in edge_lanes[e]:
                for b in succ.get(a, ()):
                    eb = b.rsplit("_", 1)[0]
                    if (a, b) in tl_of:
                        for tl, i in tl_of[(a, b)]: ramp_links[tl][i] = r
                        if left > 1: front.append((eb, left - 1))
                    else:
                        front.append((eb, left))
    for d in info.values():
        for m in d["majors"]:
            m["green_links"] = [i for i, ch in enumerate(m["state"]) if ch in "Gg" and i in d["links"]]
        d["major_idx"] = {m["index"]: m for m in d["majors"]}
        d["in_lanes"] = sorted({a for a, b in d["links"].values()})
    return info, dict(length=length, seg_in=seg_in, seg_out=seg_out, zone=zone, via_into=via_into, det=det,
                      ramp_lanes={r: edge_lanes[r] for r in RAMPS}, ramp_links=ramp_links)


def write_additional(geo):
    """rewrites the generated block of AdditionalFiles.xml: the S2 programs (base programs with EXT x longer max
    greens, used only as an upper limit) and the supervisor's detectors"""
    def longer(mt):   # only actuated phases (minDur < maxDur) get the longer upper limit
        lo, hi = int(mt.group(1)), int(mt.group(2))
        return f'minDur="{lo}" maxDur="{round(hi * P["EXT"]) if hi > lo else hi}"'
    progs = []
    for t in base_programs():
        s2 = re.sub(r'minDur="(\d+)" maxDur="(\d+)"', longer, t)
        s2 = re.sub(r'programID="[^"]*"', 'programID="S2"', s2)
        s2 = re.sub(r'(<phase duration=")\d+(" state="[^"]*" minDur="\d+" maxDur="(\d+)")', lambda m: f'{m.group(1)}{m.group(3)}{m.group(2)}', s2)
        progs.append("    " + s2)
    block = (f"{GEN_BEGIN} (S2 programs, detectors; EXT={P['EXT']}, SEG_MIN={P['SEG_MIN']}, DET_IN={P['DET_IN']}, "
             f"DET_OUT={P['DET_OUT']}) -->\n" + "\n".join(progs) + "\n" + "\n".join(geo["det"]) + "\n    " + GEN_END)
    p = HERE / "AdditionalFiles.xml"; txt = p.read_text(encoding="utf-8")
    txt = re.sub(re.escape(GEN_BEGIN) + r".*?" + re.escape(GEN_END), lambda m: block, txt, flags=re.S)
    p.write_text(txt, encoding="utf-8")


class Controller:
    def __init__(self, tc, info, geo):
        self.tc, self.info, self.geo = tc, info, geo
        self.red_since = {tl: {m["index"]: 20700.0 for m in d["majors"]} for tl, d in info.items()}
        self.block_since, self.last_phase, self.green_start, self.extended = {}, {}, {}, {}
        self.stats = collections.defaultdict(collections.Counter)
        self.green_len = collections.defaultdict(list)
        self.maxed = collections.Counter()
        self.ramp_on = {r: False for r in RAMPS}
        self.ramp_time = collections.Counter()

    # ---------------------------------------------------------------- measurements (cached per step)
    def jam(self, lane):
        c = self.c_jam
        if lane not in c: c[lane] = self.tc.lanearea.getJamLengthMeters("q_" + lane)
        return c[lane]

    def fill(self, levels):
        """(queue m, length m) of a segment; the queue continues into the next level only while the previous is full"""
        L = self.geo["length"]; q_tot, l_tot, full = 0.0, 0.0, True
        for lv in levels:
            lmax = max(L[x] for x in lv); l_tot += lmax
            if full:
                q = max(self.jam(x) for x in lv); q_tot += q; full = q >= lmax - 8.0
        return q_tot, l_tot

    def approach_fill(self, lane):
        c = self.c_in
        if lane not in c: q, l = self.fill(self.geo["seg_in"][lane]); c[lane] = q / l
        return c[lane]

    def exit_state(self, lane):
        """(fill ratio, blocked) of the exit segment after the junction"""
        c = self.c_out
        if lane not in c:
            L, q_tot, l_tot = self.geo["length"], 0.0, 0.0
            for lv in self.geo["seg_out"][lane]:
                q_tot += max(self.jam(x) for x in lv); l_tot += max(L[x] for x in lv)
            halt = sum(self.tc.lanearea.getLastStepHaltingNumber(z) for z in self.geo["zone"][lane])
            c[lane] = (q_tot / l_tot, halt >= P["BLOCK_HALT"])
        return c[lane]

    def link_counts(self, tl):
        """cars in the zone before the stop line, per signal link they are heading for"""
        if tl in self.c_links: return self.c_links[tl]
        la, veh, n = self.tc.lanearea, self.tc.vehicle, collections.Counter()
        for lane in self.info[tl]["in_lanes"]:
            for v in la.getLastStepVehicleIDs("in_" + lane):
                nt = veh.getNextTLS(v)
                if nt and nt[0][0] == tl: n[nt[0][1]] += 1
        self.c_links[tl] = n
        return n

    def served(self, tl, m):
        """(cars that can move on green m, cars waiting for it in total)"""
        n, d = self.link_counts(tl), self.info[tl]
        tot = sum(n[i] for i in m["green_links"])
        free = sum(n[i] for i in m["green_links"] if not self.exit_state(d["links"][i][1])[1])
        return free, tot

    def pressure(self, tl, m):
        n, d, best = self.link_counts(tl), self.info[tl], None
        for i in m["green_links"]:
            if n[i] == 0: continue
            a, b = d["links"][i]
            p = self.approach_fill(a) - P["W_DOWN"] * self.exit_state(b)[0]
            best = p if best is None else max(best, p)
        return best

    def safe_to_end(self, tl, m):
        """no moving car in the dilemma zone (cannot stop comfortably at 3 m/s2 within 1 s reaction)"""
        veh, d = self.tc.vehicle, self.info[tl]
        lanes = {x for i in m["green_links"] for lv in self.geo["seg_in"][d["links"][i][0]] for x in lv}
        # whole approach segment, including cars crossing an upstream junction: at cluster junctions the lane at the
        # stop line is only ~10 m long
        ids = [v for x in lanes for v in self.tc.lanearea.getLastStepVehicleIDs("q_" + x)]
        ids += [v for x in lanes for j in self.geo["via_into"].get(x, ()) for v in self.tc.lane.getLastStepVehicleIDs(j)]
        for v in ids:
            s = veh.getSpeed(v)
            if s > 2.0:
                nt = veh.getNextTLS(v)
                if nt and nt[0][0] == tl and nt[0][2] < s * s / 6.0 + s: return False
        return True

    def end_green(self, tl, ph):
        """ends the green through SUMO's own phase change (remaining duration 0 -> the program's yellow follows).
        Jumping with setPhase() instead makes drivers meet a yellow they did not see coming (emergency braking)."""
        self.tc.trafficlight.setPhaseDuration(tl, 0.0)

    def update_ramps(self):
        for r, lanes in self.geo["ramp_lanes"].items():
            f = max(self.tc.lanearea.getJamLengthMeters("r_" + l) for l in lanes) / self.geo["length"][lanes[0]]
            self.ramp_on[r] = f >= P["RAMP_ON"] or (self.ramp_on[r] and f > P["RAMP_OFF"])
            self.ramp_time[r] += self.ramp_on[r]

    def has_priority(self, tl, m, waiting_only=False):
        rl = self.geo["ramp_links"].get(tl, {})
        if not rl: return False
        n = self.link_counts(tl)
        return any(i in rl and self.ramp_on[rl[i]] and (n[i] > 0 or not waiting_only) for i in m["green_links"])

    # ---------------------------------------------------------------- decision every second
    def step(self, t):
        self.c_jam, self.c_in, self.c_out, self.c_links = {}, {}, {}, {}
        api = self.tc.trafficlight
        if P["USE_RAMP"]: self.update_ramps()
        for tl, d in self.info.items():
            ph = api.getPhase(tl)
            if self.last_phase.get(tl) != ph:
                prev = self.last_phase.get(tl)
                if prev in d["major_idx"]:
                    self.red_since[tl][prev] = t; g = t - self.green_start.get(tl, t); self.green_len[(tl, prev)].append(g)
                    if g >= d["major_idx"][prev]["max"] - 1: self.maxed[(tl, prev)] += 1
                if ph in d["major_idx"]: self.green_start[tl] = t
                self.last_phase[tl] = ph; self.block_since.pop(tl, None); self.extended.pop(tl, None)
            m = d["major_idx"].get(ph)
            if m is None or len(d["majors"]) < 2: continue
            g = api.getSpentDuration(tl)
            if g < P["MIN_G"]: continue
            waiting = [q for q in d["majors"] if q is not m and self.served(tl, q)[1] > 0]
            free, tot = self.served(tl, m)
            # rule A: spillback protection (off by default)
            if P["USE_SPILL"] and waiting and tot > 0 and free == 0:
                self.block_since.setdefault(tl, t)
                if t - self.block_since[tl] >= P["BLOCK_CONFIRM"] and self.safe_to_end(tl, m):
                    self.stats[tl]["spillback protection"] += 1; self.end_green(tl, ph); continue
            else:
                self.block_since.pop(tl, None)
            # rule D: a motorway exit is filling up -> its green is not cut short, competing greens are
            prio_now = P["USE_RAMP"] and self.has_priority(tl, m)
            if P["USE_RAMP"] and not prio_now and g >= P["MIN_CMP"] and g < m["max"] - 1 \
                    and any(self.has_priority(tl, q, waiting_only=True) for q in waiting) and self.safe_to_end(tl, m):
                self.stats[tl]["ramp priority end"] += 1; self.end_green(tl, ph); continue
            # base max green reached: end, unless rule B extends
            if g >= m["max"] - 1:   # the switch takes effect in the next step, i.e. exactly at the base max
                keep = False
                if P["USE_EXT"] and free > 0 and g < m["max"] * P["EXT"] - 1:
                    pc = self.pressure(tl, m)
                    po = max((x for x in (self.pressure(tl, q) for q in waiting) if x is not None), default=None)
                    long_red = any(t - self.red_since[tl][q["index"]] > P["T_MAX"] for q in waiting)
                    keep = (prio_now or (pc is not None and (po is None or pc > po))) and not long_red
                if not keep and g < m["max"] * P["EXT"] - 1 and g < m["max"] + self.extended.get(tl, 0) + P["SAFE_HOLD"] \
                        and not self.safe_to_end(tl, m):
                    keep = True   # rule C: wait up to SAFE_HOLD s for a gap so that nobody is caught in the dilemma zone
                elif keep:
                    self.extended[tl] = g - m["max"] + 1
                if keep:
                    self.stats[tl]["extension s"] += 1
                else:
                    self.stats[tl]["ended at base max"] += 1; self.end_green(tl, ph)


class SafetyMeter:
    """hard braking on the A3 corridor (all scenarios are measured the same way)"""
    def __init__(self, tc):
        self.tc, self.n, self.cars = tc, collections.Counter(), set()
        self.sec = {e for s in SECTIONS.values() for e in s}
        self.sd = []

    def step(self):
        veh = self.tc.vehicle
        moving = []
        for e in CORRIDOR:
            for v in self.tc.edge.getLastStepVehicleIDs(e):
                a, sp = veh.getAcceleration(v), veh.getSpeed(v)
                if e in self.sec and sp > 5.0: moving.append(sp)
                if a <= -3.0:
                    self.n["hard"] += 1; self.cars.add(v)
                    if a <= -4.5: self.n["very_hard"] += 1
                    if sp > 50 / 3.6: self.n["hard_fast"] += 1
        if len(moving) >= 5 and int(self.tc.simulation.getTime()) % 10 == 0:
            m = sum(moving) / len(moving)
            self.sd.append((sum((x - m) ** 2 for x in moving) / len(moving)) ** 0.5 * 3.6)

    def result(self):
        return dict(hard_braking_veh_s=self.n["hard"], very_hard_braking_veh_s=self.n["very_hard"],
                    hard_braking_above_50kmh_veh_s=self.n["hard_fast"], cars_with_hard_braking=len(self.cars),
                    speed_spread_kmh=round(sum(self.sd) / len(self.sd), 2) if self.sd else None)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--name", help="output prefix (default: S2_s<seed>)")
    ap.add_argument("--gui", action="store_true", help="run in sumo-gui")
    ap.add_argument("--quiet", action="store_true", help="no SUMO warnings on screen")
    ap.add_argument("--set", action="append", default=[], metavar="NAME=VALUE", help="change a parameter")
    ap.add_argument("--write-additional", action="store_true", help="regenerate the generated part of AdditionalFiles.xml and stop")
    ap.add_argument("--sumo", default="", help="further SUMO options in one string")
    a = ap.parse_args()
    for kv in a.set:
        k, v = kv.split("=")
        P[k] = type(P[k])(float(v))
    info, geo = build_inputs()
    if a.write_additional:
        write_additional(geo); print("AdditionalFiles.xml: generated block rewritten"); return
    name = a.name or f"{TAG}_s{a.seed}"
    if a.gui:
        import traci as tc
    else:
        import libsumo as tc
    OUT.mkdir(parents=True, exist_ok=True)
    args = ["sumo-gui" if a.gui else "sumo", "-c", str(HERE / "Configuration.sumocfg"), "--seed", str(a.seed),
            "--output-prefix", name + "_", "--tripinfo-output.write-undeparted", "true", "--no-step-log", "true"]
    if a.quiet: args += ["--no-warnings", "true"]
    args += shlex.split(a.sumo)
    cwd = os.getcwd(); os.chdir(HERE); t0 = time.time()
    tc.start(args)
    for tl in info: tc.trafficlight.setProgram(tl, "S2")
    ctl = Controller(tc, info, geo)
    meter = SafetyMeter(tc)
    while tc.simulation.getMinExpectedNumber() > 0 and tc.simulation.getTime() < 32400:
        tc.simulationStep(); t = tc.simulation.getTime()
        ctl.step(t)
        meter.step()
    tc.close(); os.chdir(cwd)
    rows = ["junction,phase,state,base_max_green_s,greens,mean_green_s,longest_green_s,share_ended_at_or_after_base_max,"
            "junction_extension_seconds,junction_ramp_priority_ends"]
    for tl, d in info.items():
        for m in d["majors"]:
            gl = ctl.green_len.get((tl, m["index"]), [])
            rows.append(",".join(str(x) for x in [JUNCTIONS.get(tl, tl), m["index"], m["state"], m["max"], len(gl),
                        round(sum(gl) / len(gl), 1) if gl else "", round(max(gl)) if gl else "",
                        round(ctl.maxed[(tl, m["index"])] / len(gl), 2) if gl else "",
                        ctl.stats[tl]["extension s"], ctl.stats[tl]["ramp priority end"]]))
    (OUT / f"{name}_controller.csv").write_text("\n".join(rows) + "\n", encoding="utf-8")
    params = dict(scenario=f"S{SCENARIO}", seed=a.seed, signal_supervisor=True, P=P,
                  ramp_priority_share_of_time={r: round(ctl.ramp_time[r] / 11700, 3) for r in RAMPS})
    (OUT / f"{name}_params.json").write_text(json.dumps(params, indent=1), encoding="utf-8")
    (OUT / f"{name}_corridor.json").write_text(json.dumps(dict(safety=meter.result()), indent=1), encoding="utf-8")
    print(f"{name}: seed {a.seed}, {time.time() - t0:.0f} s -> {OUT.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
