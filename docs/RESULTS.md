# Results

Every number below traces to a file in this repository or to a command you can run. Status values:
**Reproduced** (re-run or regenerated on a second machine), **Partially** (same order of magnitude, or only part of the claim re-run), **Source data missing** (the number appears in the README but no log or script in this repository produces it).

## Claims

| Claim | Value | Source in repo | Command | Status |
| --- | --- | --- | --- | --- |
| Recovery resumed the interrupted leg and finished the mission | 11/12 recoverable relocation runs | `benchmarks/recovery/results/warehouse/{runs.csv,faults.csv,records.tar.gz,report.md}` | `report.py` on the extracted records | **Reproduced.** The regenerated report matches `report.md` table for table |
| Gate held after ambiguous or repeated faults | 6/6 symmetric, 6/6 repeated | same | same | **Reproduced** (same regeneration) |
| Relocations detected / false or unverified reopenings | 53/53 and 0/17 | same | same | **Reproduced** (same regeneration) |
| Full 30-pair benchmark | 30 pairs, 60 runs, seeds 17, 23, 41, 53, 67, 89 | `benchmarks/recovery/run.py` | see below | Not re-run in full (about 75 min with 2 jobs). One pair re-run, see next row |
| Nominal mission, AMCL XY RMSE | 4.97–5.93 cm per run, median 5.61 cm (11 completed nominal runs) | `runs.csv`, column `xy_rmse_m`, `scenario=nominal`, `outcome=completed` | `run.py --scenarios nominal --seeds 53` | **Reproduced** (one pair, seed 53) |
| Delivery bay reached in 20.35 s; AMCL XY RMSE 5.0 cm over 88 matched samples; settled pose 5.0 cm from goal | as stated | none | none | **Source data missing.** The benchmark's nominal runs (about 280 matched samples, 64–66 s for all three stops) agree in order of magnitude only |
| Scan agreement 639/639, minimum 0.9666; shifted map median 0.1413 over 10 scans | as stated | none | none | **Source data missing** |
| Recovered in 2.58 s; 52 zero commands; 3.0 cm and 0.018 rad from ground truth | as stated | `demo/recovery-bag.tar.gz` holds a recording of a similar run, not this trial | `demo/analyze_bag.py` | **Partially.** Bag analysis not re-run |
| Odometry error: rolling track 0.410 m gives 11.10° peak yaw and 193.3 mm; 0.365 m gives <0.01° and <0.1 mm | as stated | `scripts/smoke.py`, `scripts/trajectory.py` | `smoke.py --trajectory` | **Partially.** Unit test passes; measurement not re-run |
| Saved map size | 278 × 199 cells | `benchmarks/recovery/symmetric/warehouse.pgm` header | `head -c 20 warehouse.pgm` | **Reproduced** (file header). Cell-for-cell restore by Map Server not re-checked |

## Re-run on a second machine

Ubuntu 24.04.4, ROS 2 Jazzy, Gazebo Sim 8.11.0, Intel i7-13700H, headless.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --base-paths src --packages-up-to aisleops_mission \
  --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3 -DCMAKE_BUILD_TYPE=Release
source install/local_setup.bash
bash scripts/check.sh                              # all checks pass
/usr/bin/python3 scripts/smoke.py --warehouse      # all checks pass, about 6 s
/usr/bin/python3 benchmarks/recovery/run.py --output /tmp/aisleops-nominal \
  --scenarios nominal --seeds 53 --jobs 1          # about 2.5 min for the pair
```

| Nominal, seed 53 | Published | Re-run |
| --- | ---: | ---: |
| Hold-only duration / XY RMSE | 64.626 s / 5.61 cm | 64.284 s / 5.40 cm |
| Recovery duration / XY RMSE | 65.508 s / 4.97 cm | 65.118 s / 4.98 cm |

The values differ in the last digits because the Jazzy AMCL particle filter seeds itself from wall time.

Regenerate the published report from the archived records:

```bash
record_dir=$(mktemp -d)
tar -xzf benchmarks/recovery/results/warehouse/records.tar.gz -C "$record_dir"
/usr/bin/python3 benchmarks/recovery/report.py "$record_dir"
```

`runs.csv` contains one degenerate row (`nominal,89,recover,needs_help`, one matched pose, `xy_rmse_m` about 4e-11). Exclude failed runs when averaging RMSE.

## Earlier benchmark (original transport)

Moved here unchanged from the README. The newer loopback-transport rerun in the README supersedes it. Relative links were adjusted for this folder.

The original benchmark completed **30 valid pairs (60 runs)** across Gazebo seeds 17, 23, 41, 53, 67 and 89.

The run-level CSV records delivery, full mission completion and fault counts for each scenario, seed and mode. The relocation-level CSV records each injected fault and the measured detection, stop and recovery times. Timestamps ending in `_ns` use simulation time in nanoseconds. A blank timing cell marks an event without a recorded measurement. [Runs CSV](../benchmarks/recovery/runs.csv) · [Injected faults CSV](../benchmarks/recovery/faults.csv)

| Scenario | Hold-only delivered | Recovery delivered | Hold-only completed | Recovery completed |
| --- | ---: | ---: | ---: | ---: |
| Nominal | 5/6 | 6/6 | 5/6 | 6/6 |
| Relocation during receiving | 0/6 | 5/6 | 0/6 | 4/6 |
| Relocation during delivery | 0/6 | 5/6 | 0/6 | 3/6 |
| Symmetric warehouse | 0/6 | 0/6 | 0/6 | 0/6 |
| Repeated relocation | 0/6 | 0/6 | 0/6 | 0/6 |
| **Total** | **5/30** | **16/30** | **5/30** | **13/30** |

Recovery increased the observed delivery rate by **36.7 percentage points** and mission completion by **26.7 points**. All **52 injected relocations** were detected. In both modes the median was **0.240 s** from relocation to confirmed loss, **0.012 s** from loss to zero command and **1.25 s** from relocation to wheel settling. The **18 verified reopenings** took a median **2.67 s** from confirmed loss (P95 **2.69 s**). At reopening the median AMCL position error was **1.87 cm** (P95 **4.59 cm**) and median yaw error was **0.59°** (P95 **1.47°**).

The benchmark observed **0 false resumes in 18 reopenings** and false stops in **2/30 hold-only** and **6/30 recovery-enabled** runs. All eight false stops reported `localization_stale` without a matching relocation. This prevented injection of the first planned relocation in one hold-only run and the second relocation in one recovery-enabled run. All six symmetric trials with recovery reported `NEEDS_HELP ambiguous_pose`. The five recovery-enabled repeat trials that received both relocations reported `NEEDS_HELP retry_limit` after the second relocation.

A follow-up with loopback transport repeated all five scenarios on seeds 53, 67 and 89. The same 30 trial slots had **eight `localization_stale` stops** in the original run and **zero** in the follow-up. Recovery completed **9/15** missions and hold-only completed **3/15**. One hold-only run timed out waiting for the Nav2 planner to acknowledge a goal before the relocation was injected.
