# Why did a mission report a retry before its first goal?

Two recovery-enabled trials in the [30-pair warehouse benchmark](../benchmarks/recovery/results/warehouse/report.md) ended with `NEEDS_HELP receive retry_limit`. Neither recorded a `STARTED` event or a relocation. There are two questions here. What made the gate close, and why did the mission blame the retry budget?

## Reading the event order

| Trial | OPEN | HOLD | Gate reason | First mission event |
|---|---:|---:|---|---:|
| nominal / 89 | 0.816 s | 1.784 s | localization_stale | HOLD receive at 3.802 s |
| deliver / 41 | 0.816 s | 4.502 s | localization_unavailable | HOLD receive at 4.614 s |

These are simulation timestamps from the [archived trial records](../benchmarks/recovery/results/warehouse/records.tar.gz). They cannot measure a steady-clock watchdog interval.

```mermaid
flowchart LR
    S[LiDAR] --> M[Scan map monitor]
    T[Map and TF] --> M
    M -->|scan_agreement| G[Velocity gate]
    N[Nav2] -->|velocity commands| G
    G -->|guarded velocity| B[Gazebo bridge]
    G -->|latched gate state| D[Delivery mission]
    D -->|goal and cancel| N
    D -->|mission status| G
```

The [monitor](../src/aisleops_localization/src/scan_map_monitor.cpp) reports scan health. The [gate](../src/aisleops_mission/src/localization_gate.cpp) latches a hold when localization becomes unavailable or fresh health updates stop for 750 ms of steady time. The [mission](../src/aisleops_mission/src/delivery_mission.cpp) subscribes with transient-local durability, so it can receive a hold that predates its own startup.

The old mission used the same `can_retry=false` for a hold during startup and a second interruption on a retried leg. Both reported `retry_limit`. The mission now distinguishes startup, first attempt and retry. In recovery mode, a hold while waiting for initial readiness publishes `NEEDS_HELP receive startup_localization_stale` or `NEEDS_HELP receive startup_localization_unavailable` for these two inputs. A second interruption on the same leg still reports `retry_limit`. The gate remains closed. The patch changes diagnostic attribution and preserves the watchdog thresholds.

## Does running four simulations reproduce the holds?

I ran the pre-fix mission at `0207056` on an i7-13700H with ROS 2 Jazzy. Each batch contained two instances of each scenario in recovery mode. A trial ended on the first accepted goal (`STARTED receive`), failure or deadline. No relocation was injected. Each configuration had two batches with fresh processes and isolated namespaces.

| Concurrent trials | nominal / 89 started | deliver / 41 started | Median wall time to STARTED | Largest observed gap between reports |
|---|---:|---:|---:|---:|
| [1](../benchmarks/recovery/results/startup/jobs-1.jsonl) | 4/4 | 4/4 | 6.348 s | 425 ms |
| [4](../benchmarks/recovery/results/startup/jobs-4.jsonl) | 4/4 | 4/4 | 7.284 s | 559 ms |

**Neither early hold recurred.** These 16 starts do not establish why the original gate closed. The serial group ran first, background load was uncontrolled and the Gazebo seed does not fix AMCL randomness. The recorder measures receipt of any diagnostic message, including unavailable ones. Its largest observed gap differs from the gate's age of the last acceptable health update. Each transition stores elapsed milliseconds from recorder construction, simulation nanoseconds and the event label.

During teardown, after the first goal was acknowledged and SIGINT was sent, the Nav2 collision monitor exited with code −11 in one serial run (index 0) and four concurrent runs (indices 1, 2, 5, 6). The startup counts end before teardown. These trials do not measure completed deliveries or clean shutdowns.

## Reproduce

Follow the [build instructions](../benchmarks/recovery/README.md#run-from-a-clone) and source the workspace. Run the two configurations separately. Each output directory must be new.

```bash
study=$(mktemp -d)
for jobs in 1 4; do
    /usr/bin/python3 benchmarks/recovery/startup.py --jobs "$jobs" --rounds 2 --output "$study/jobs-$jobs"
done
/usr/bin/python3 tests/startup_hold.py
```

The [regression test](../tests/startup_hold.py) launches the C++ gate and mission in isolated ROS namespaces without Nav2. It opens the gate with tracking reports, then either stops sending reports or publishes an unavailable state. It starts the mission after the hold, checks the precise event sequence and restores tracking. The gate must remain latched and continue sending zeros. Before the fix, the stale case failed with `NEEDS_HELP receive retry_limit`. This test reproduces the reporting bug independently of the cause of the Gazebo holds.
