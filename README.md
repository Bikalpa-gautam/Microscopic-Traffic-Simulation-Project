# Sihlhochstrasse: queues at the end of the A3W in Zurich

Course project for *Microscopic Modelling and Simulation of Traffic Operations*, ETH Zurich, HS 2026,
by Bikalpa Gautam and Tobias Londis.

The A3W motorway ends right in the city. Between 06:00 and 09:00 about 7,200 vehicles leave it, either at the Brunau
exit or over the Sihlhochstrasse, which comes down at Sihlhölzli on Manessestrasse. From there they meet a chain of
17 signals that are close together and are also used by traffic from the Ulmbergtunnel, the Sihltal and the
neighbourhood. When these signals can't clear the cars fast enough, the queues grow back up the exit ramps and onto
the motorway.

We built the area in SUMO and looked at where the queues form in the morning peak. We then tested two changes to the
signal control: better tuned actuated signals, and an adaptive controller via TraCI that looks at the queues
downstream before it gives more green.

![Study area](simulation_analysis/figures/fig_network_map.png)

*The modelled network. The A3 exit corridor is shaded blue, the circles are the signals, and the colour shows the
waiting time per km in the base case (mean of ten seeds).*

## Scenarios

All three scenarios use the same network, demand (18,269 vehicles, from UTD19 counts), driver model (Krauss,
`tau` = 1.0 s, `sigma` = 0.2) and random seeds. Only the signal control is different.

- `scenario_0_model`, **S0 base case**: SUMO's gap-actuated control on the netconvert phase plans, with a minimum
  green of 5 s, a maximum of twice the fixed green and a max-gap of 3 s.
- `scenario_1_model`, **S1 tuned actuated**: the same phases, but the minimum and maximum greens are designed per
  junction from the demand (Webster split on a 120 s cycle), with a max-gap of 2 s and the Sihlhochstrasse traffic
  weighted by 1.3.
- `scenario_2_model`, **S2 adaptive with TraCI**: the base programs plus a TraCI controller in `RunSimulation.py`. It
  extends a green when that direction has more pressure, only ends a green when no car is in the dilemma zone, and
  gives the Brunau ramp and the Sihlhochstrasse priority at the next signals downstream (K662/K663/K661, then
  K653/K652/K650; K17 for the Sihlhochstrasse) when their queue fills half of the link.

## Running it

You need SUMO 1.27.0 and its Python packages. The easiest way is pip:

```bash
pip install eclipse-sumo==1.27.0 libsumo==1.27.0 traci==1.27.0 sumolib==1.27.0 pandas openpyxl matplotlib pillow scipy
```

Then, from the repository root (one run takes about a minute):

```bash
sumo -c simulation_models/scenario_0_model/Configuration.sumocfg        # S0, or sumo-gui to watch it
sumo -c simulation_models/scenario_1_model/Configuration.sumocfg        # S1
python simulation_models/scenario_2_model/RunSimulation.py              # S2 with seed 42
python simulation_models/scenario_2_model/RunSimulation.py --seed 7 --gui
```

`RunSimulation.py` also takes `--set NAME=VALUE` to change a controller parameter (they are listed in `P` at the top
of the script) and `--sumo "..."` to pass extra SUMO options.

The simulation runs from 05:45 to 09:00 with a 1 s step. The first 15 minutes are a warm-up. Edge results are for
06:00 to 09:00; delay covers all trips from 05:45, including the waiting before a vehicle can enter the network. Teleporting is switched off. The randomness comes from `sigma` and the speed factor of each car;
routes and departure times are fixed.

To repeat the whole comparison (three scenarios, ten seeds each, about 20 minutes on two cores):

```bash
python simulation_analysis/compare_scenarios.py run
```

With SUMO 1.27.0 from pip on Linux we get exactly the stored results. A different SUMO build can give slightly
different numbers, so all scenarios should be run on the same installation.

## Outputs

Every run writes its SUMO outputs (tripinfo, edge data, detector counts, statistics) into
`simulation_output/scenario_<n>/`. `compare_scenarios.py` then reads them and keeps only what is needed later:

- `S0_indicators.csv` (and `S1_`, `S2_`): one row per seed with all indicators of the report. Time loss comes from
  tripinfo, grouped by the origin in the vehicle id. Waiting times at the bottlenecks come from the edge output,
  summed over the edges of each bottleneck. Collisions and emergency braking come from the statistics file, and the
  braking on the A3 corridor is read every second through TraCI or libsumo.
- `edge_output/`: the 5-minute edge data of every run (gzipped). It is used for the fundamental diagrams, the queue
  plots and the network map.
- Base case, seed 42 only: `tripinfo` and the counts at the detector positions, used for the validation.
- `*_brunau_trajectories.npz`: vehicle positions every 2 s on the Brunau exit (S0 and S2 with seed 99, S1 with seeds
  99 and 5), for the time-space and input-output plots.

`python simulation_analysis/compare_scenarios.py table` builds the comparison table from the indicator files and
writes it to `simulation_analysis/results/scenario_comparison.md` (the `.csv` has every seed).

## Figures

`simulation_analysis/Figures.ipynb` makes all figures of the report from these files in about 20 seconds and saves
them in `simulation_analysis/figures/`. The first cell installs the packages. If a trajectory file is missing, the
notebook runs that scenario again with FCD output and rebuilds it. The Google Maps picture and the two sumo-gui
screenshots for the site figure are in `figures/inputs/`.

## Demand data

`demand_model_data/researched_data/demand_data/` has two files. `utd19_zurich_study_junctions.csv.gz` is the raw
UTD19 extract for our junctions (26 October to 1 November 2015). `Sihlhochstrasse_demand_data.xlsx` goes from these
records to the model demand: data cleaning, hourly flows per detector, turning flows, the split of the tunnel
traffic, the path flows in `Demand.xml`, the OD matrix, the calibration runs and the GEH validation (61 of 66
location-hours below 5).

## Main results (mean of ten seeds)

| | S0 | S1 | S2 |
|---|---:|---:|---:|
| Total delay (veh-h) | 1,713 | 1,313 (−23 %) | 1,500 (−12 %) |
| of which waiting before entering the network (veh-h) | 3.6 | 87.5 | 3.6 |
| Seeds better than S0 | | 8 of 10 | 9 of 10 |
| Vehicles not in the network by 09:00, mean (worst seed) | 0.4 (4) | 153 (721) | 1.0 (9) |
| Waiting on the A3 at the model entry (veh-h) | 27.5 | 50.9 | 3.7 |
| Waiting on the Brunau exit ramp (veh-h) | 73.7 | 51.9 | 36.9 |

S1 cuts the delay by 35 to 56 % in seven seeds, but in the other three (2026, 4 and 5) the network locks up and the
queue spills back onto the A3. S2 saves less delay overall but keeps the queue mostly off the motorway: the waiting on
the A3 drops from 27.5 to 3.7 veh-h and is lower than in S0 in nine of ten seeds.

Total delay is the time loss inside the network plus the waiting of vehicles before they can enter it (up to 09:00
for vehicles that never enter); `compare_scenarios.py` reports both parts separately.

## Repository layout

```text
README.md
demand_model_data/researched_data/demand_data/
    Sihlhochstrasse_demand_data.xlsx
    utd19_zurich_study_junctions.csv.gz
simulation_models/
    scenario_0_model/   Configuration.sumocfg, Network.net.xml, Demand.xml, AdditionalFiles.xml
    scenario_1_model/   same files
    scenario_2_model/   same files + RunSimulation.py
simulation_output/
    scenario_0/ ... scenario_2/
simulation_analysis/
    compare_scenarios.py    runs the scenarios on the same seeds and builds the comparison table
    S1_signal_design.py     designs the S1 green times
    Figures.ipynb           all figures of the report
    results/                comparison table and S1 green times
    figures/                figures, with the input pictures in inputs/
```

`AdditionalFiles.xml` holds everything extra for a scenario: the counters at the UTD19 detector positions, the edge
and lane outputs, the signal programs and, for S2, the detectors the TraCI controller uses.

## Data sources

- Loop detector counts: UTD19, Zurich (Loder et al., 2019), https://utd19.ethz.ch, CC BY-NC-SA 4.0
- Junction numbers and detector plans: Stadt Zürich, https://www.stadtplan.stadt-zuerich.ch
- Road network: OpenStreetMap contributors, https://www.openstreetmap.org, ODbL (downloaded 4 October 2026)
- Aerial picture in the site figure: Google Maps (map data: Google)
