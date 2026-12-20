# Base case and scenarios: mean over 10 seeds (42, 7, 123, 2026, 99, 1, 2, 3, 4, 5)

Built with `simulation_analysis/compare_scenarios.py table`. SUMO 1.27.0, full demand (18,269 vehicles), 05:45-09:00,
edge indicators for 06:00-09:00, trip indicators for all trips. Total delay = time loss inside the network + waiting
before entering it (vehicles not entered by 09:00 count until 09:00). "better" = number of seeds in which the
scenario is lower than S0.

| Indicator | S0 base case | S1 tuned actuated | S2 TraCI | S1 vs S0 | S2 vs S0 | better S1 / S2 |
|---|---:|---:|---:|---:|---:|---:|
| Total delay (veh-h) | 1,713 | 1,313 | 1,500 | -23 % | -12 % | 8 / 9 |
| Time loss inside the network (veh-h) | 1,709.5 | 1,225.5 | 1,496.8 | -28 % | -12 % | 8 / 9 |
| Waiting before entering the network (veh-h) | 3.6 | 87.5 | 3.6 | +2303 % | -2 % | 5 / 4 |
| Mean time loss per trip (s) | 337 | 245 | 295 | -27 % | -12 % | 8 / 9 |
| 95th-percentile time loss (s) | 1,268 | 1,029 | 1,065 | -19 % | -16 % | 7 / 8 |
| Mean stops per trip | 11.2 | 7.8 | 9.7 | -31 % | -14 % | 8 / 9 |
| Completed or running trips | 18,268.6 | 18,115.7 | 18,268.0 | -152.9 | -0.6 | 3 / 2 |
| Vehicles not entered at 09:00 | 0.4 | 153.3 | 1.0 | +152.9 | +0.6 | 1 / 0 |
| Collisions | 0.0 | 0.1 | 0.1 | +0.1 | +0.1 | 0 / 0 |
| Emergency braking events | 0.3 | 0.2 | 0.2 | -0.1 | -0.1 | 2 / 2 |
| Mean time loss, A3 via Sihlhochstrasse (s) | 372 | 177 | 342 | -52 % | -8 % | 8 / 5 |
| Mean time loss, A3 via Brunau exit (s) | 515 | 444 | 365 | -14 % | -29 % | 7 / 10 |
| Mean time loss, Tunnelstrasse (s) | 513 | 362 | 486 | -29 % | -5 % | 9 / 6 |
| Mean time loss, Sihltal (s) | 331 | 350 | 297 | +6 % | -10 % | 7 / 9 |
| Mean time loss, Bederstrasse (s) | 51 | 67 | 52 | +30 % | +2 % | 7 / 5 |
| Mean time loss, Schimmelstrasse (s) | 68 | 51 | 68 | -25 % | +0 % | 10 / 4 |
| Mean time loss, Sihlhölzlistrasse (s) | 140 | 134 | 155 | -5 % | +11 % | 7 / 2 |
| Mean time loss, Giesshübelstrasse west (s) | 60 | 76 | 62 | +26 % | +2 % | 3 / 4 |
| Waiting, Allmendstrasse to K653 (veh-h) | 139.5 | 130.9 | 135.2 | -6 % | -3 % | 7 / 9 |
| Waiting, Manessestrasse before K18 (veh-h) | 109.8 | 55.3 | 108.8 | -50 % | -1 % | 8 / 6 |
| Waiting, Sihlhochstrasse before terminal (veh-h) | 92.6 | 33.4 | 86.4 | -64 % | -7 % | 8 / 3 |
| Waiting, Brunau exit ramp (veh-h) | 73.7 | 51.9 | 36.9 | -30 % | -50 % | 7 / 9 |
| Waiting, A3 entry (model boundary) (veh-h) | 27.5 | 50.9 | 3.7 | +85 % | -86 % | 7 / 9 |
| Waiting, Tunnelstrasse (veh-h) | 16.5 | 14.3 | 16.8 | -14 % | +2 % | 10 / 4 |
| Waiting, Giesshübelstrasse southbound (veh-h) | 5.7 | 6.2 | 5.8 | +7 % | +2 % | 1 / 2 |
| Hard braking on the A3 corridor (>= 3 m/s2, veh-s) | 37,640 | 21,932 | 31,011 | -42 % | -18 % | 9 / 9 |
| Hard braking at more than 50 km/h (veh-s) | 5,700 | 4,642 | 4,803 | -19 % | -16 % | 10 / 10 |
| Very hard braking (>= 4.5 m/s2, veh-s) | 3,625 | 2,787 | 3,343 | -23 % | -8 % | 10 / 7 |
| Cars that braked hard at least once | 7,065 | 6,275 | 6,957 | -11 % | -2 % | 10 / 7 |
| Speed spread between moving cars on the A3 corridor (km/h) | 11.2 | 8.4 | 9.4 | -25 % | -16 % | 8 / 7 |

Total delay per seed (veh-h): seed 42: S0 1,492 / S1 967 / S2 1,507; seed 7: S0 1,824 / S1 922 / S2 1,498; seed 123: S0 1,813 / S1 857 / S2 1,717; seed 2026: S0 1,705 / S1 1,679 / S2 1,483; seed 99: S0 1,870 / S1 826 / S2 1,459; seed 1: S0 1,884 / S1 859 / S2 1,334; seed 2: S0 1,486 / S1 973 / S2 1,414; seed 3: S0 1,660 / S1 852 / S2 1,612; seed 4: S0 1,736 / S1 2,472 / S2 1,563; seed 5: S0 1,662 / S1 2,725 / S2 1,416.
