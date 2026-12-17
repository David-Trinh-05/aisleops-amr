# AisleOps runtime and shutdown study

A delivery can finish while a navigation process crashes during cleanup. The benchmark now records the mission outcome, the lifecycle service response and the collision monitor process exit separately. In 40 startup trials the original group interrupt produced six segmentation faults. With a managed stop and a single interrupt to the launch owner, the collision monitor exited cleanly in all 16 attempts. One of those attempts failed to start the mission.

## What changed at shutdown?

The old benchmark sent SIGINT to the entire launch process group. Logs showed `collision_monitor` receiving a signal while ROS Launch was also forwarding SIGINT. In a failing case, scan destruction and a transform lookup appeared during cleanup. The logs do not identify a particular faulty memory access in Nav2.

I tested two changes in stages. The first asks the Nav2 lifecycle manager to deactivate, clean up and shut down its nodes. The second sends one SIGINT to ROS Launch so it can signal its own children. The [runner](../benchmarks/recovery/run.py) ends the mission client first and freezes mission events before spinning the shutdown service. The [service request](../benchmarks/recovery/runtime.py) allows one second for discovery and eight for the reply. The [process helper](../benchmarks/recovery/process.py) still bounds the launch wait and can kill its own process group after ten seconds.

| Teardown at four concurrent launches | Trials | First goal accepted | Lifecycle acknowledged | Exit 0 | SIGINT (−2) | SIGSEGV (−11) |
|---|---:|---:|---:|---:|---:|---:|
| Original group interrupt | 16 | 16 | Not requested | 3 | 7 | 6 |
| Lifecycle then group interrupt | 8 | 8 | 8 | 0 | 8 | 0 |
| Lifecycle then launch owner only | 16 | 15 | 14 | 16 | 0 | 0 |

[All 40 records](../benchmarks/recovery/results/runtime/teardown.csv) · Each four-process group contains two nominal/89 and two deliver/41 starts. The first four batches alternated the original and intermediate approaches in A–B–B–A order. Batch 5 tested the single-owner approach. Batches 6 and 7 repeated the final and original paths using the same source fingerprint. That last comparison alone yielded 0/8 versus 4/8 SIGSEGV exits. Earlier batches include development versions of the teardown code. Process load and AMCL randomness were uncontrolled.

Batch 6, trial 1 timed out during startup. The planner server logged a timeout responding to a lifecycle change. The runner never sent a shutdown request in that trial. Trial 7 reached its first goal but the shutdown request timed out. Both collision monitor processes exited with status 0. A clean child exit does not certify that all nodes came up, that lifecycle shutdown succeeded or that every other child exited cleanly. This mitigation applies to the benchmark and container supervisor. Directly interrupting an independently launched ROS graph is outside the experiment.

## Runtime measurements

The [two C++ processes](architecture.md) publish one diagnostic window per wall second on `localization/runtime`. These three separate recovery-mode trials ran sequentially on an i7-13700H with ROS 2 Jazzy. Simulation time measures mission duration. Wall time measures callback work and CPU usage.

| Run | Result | Monitor / gate mean CPU | Monitor / gate peak RSS (MiB) | Monitor / gate mean callback (µs) | Monitor / gate max callback (µs) |
|---|---|---:|---:|---:|---:|
| [Nominal 89](../benchmarks/recovery/results/runtime/nominal.json) | Completed in 65.38 s | 9.00% / 9.16% | 42.65 / 42.65 | 245.50 / 5.64 | 1392.99 / 230.74 |
| [Deliver 41](../benchmarks/recovery/results/runtime/deliver.json) | Recovered and completed in 60.37 s | 9.46% / 9.00% | 42.80 / 42.80 | 260.62 / 6.47 | 1393.15 / 678.34 |
| [Repeat 41](../benchmarks/recovery/results/runtime/repeat.json) | Held after the second relocation | 8.06% / 8.09% | 42.38 / 42.38 | 233.68 / 6.18 | 517.09 / 229.14 |

[Nominal windows](../benchmarks/recovery/results/runtime/nominal.csv) · [Delivery windows](../benchmarks/recovery/results/runtime/deliver.csv) · [Repeat windows](../benchmarks/recovery/results/runtime/repeat.csv)

The three trials received lifecycle acknowledgements and clean collision monitor exits. Each reported zero false or unverified reopenings. These checks do not replace the [30-pair study](../benchmarks/recovery/results/warehouse/report.md). A separate LiDAR gap test had one lifecycle timeout before startup. On rerun the two-second gap produced zero commands during HOLD and the mission halted on the receiving leg.

- CPU is elapsed process CPU time divided by steady wall time, weighted by window duration. 100% represents one logical CPU. This includes ROS middleware work in the process. Gazebo and other Nav2 nodes are excluded.
- Peak RSS is the Linux process high-water mark from `getrusage`. It can reflect the common launcher footprint across exec. Equal peaks do not imply equal live allocations. Do not sum these peaks into a system memory estimate.
- Each process measures callback execution from entry through return using the steady clock. The monitor times scan evaluation after the TF filter releases the scan. The gate times agreement handling. These are execution durations, excluding transport, executor queuing and time waiting for TF. Means weight individual callback calls. Maxima are the largest observed durations across the recorded windows.
- The monitor's input age tracks scan receipt. The gate's age tracks its last health refresh, including a verified recovery release. This field is absent before the first relevant event. Diagnostic messages do not feed the motion policy.

## Repeat the checks

Follow the [source build](../benchmarks/recovery/README.md#run-from-a-clone) first. Use the standalone commands below to inspect the published data, compare the two retained teardown paths or collect new telemetry.

```bash
cd benchmarks/recovery
/usr/bin/python3 summarize_runtime.py results/runtime/{nominal,deliver,repeat}.csv
study=$(mktemp -d)
/usr/bin/python3 startup.py --jobs 4 --rounds 2 --output "$study/managed"
# Optional historical control. This deliberately repeats the old interrupt sequence
# in the isolated simulation and may trigger a collision monitor crash.
/usr/bin/python3 startup.py --jobs 4 --rounds 2 --signal-only --output "$study/control"
/usr/bin/python3 run.py --jobs 1 --scenarios deliver --seeds 41 --output "$study/paired"
/usr/bin/python3 summarize_runtime.py "$study"/paired/deliver/41/recover/attempt-*/runtime.csv
```

The historical control is confined to the startup runner. The intermediate double-interrupt experiment is recorded only. Use `ros2 topic echo /aisleops/localization/runtime` to inspect the default warehouse namespace in a running simulation.
