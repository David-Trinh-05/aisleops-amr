# C++ architecture review

## Control and observation paths

```mermaid
flowchart LR
    sensors[LiDAR, map, TF] --> monitor[ScanMapMonitor]
    sensors --> search[ScanPoseSearch]
    monitor -->|agreement| gate[LocalizationGate]
    nav[Nav2 collision monitor] -->|cmd_vel_guard_in| gate
    gate -->|cmd_vel_guarded| robot[Gazebo bridge]
    mission[DeliveryMission] -->|goal or cancel| nav
    mission -->|recover or resume| gate
    gate -->|gate_state| mission
    gate --> recovery[PoseRecovery]
    recovery -->|SearchPose| search
    recovery -->|initial pose| amcl[AMCL]
    amcl -->|estimates| recovery
    monitor -.-> metrics[Runtime diagnostics]
    gate -.-> metrics
    metrics -.-> recorder[Trial recorder]
```

The [launch file](../launch/warehouse.launch.py) wires the guarded path. There is one owner of the guarded velocity publisher. Search and recovery supply evidence to that owner. Only the gate decides when to forward commands. The recorder subscribes to evidence and cannot issue a release through the diagnostic topic.

## Ownership and test boundaries

| Component | Responsibility | Failure behavior and test |
|---|---|---|
| [ScanMapMonitor](../src/aisleops_localization/src/scan_map_monitor.cpp) | Owns the map, TF buffer, message filter and [scan-health state](../src/aisleops_localization/src/scan_health.hpp). | Invalid data or missing input changes health. [Health tests](../tests/scan_health.cpp) cover gaps, duplicates and clock reset. |
| [Pose search](../src/aisleops_localization/src/pose_search.hpp) | Scores pose candidates against the occupancy grid independently of ROS. | Retains competing peaks. [Grid test](../tests/pose_search.cpp) checks pose error and separation. |
| [LocalizationGate](../src/aisleops_mission/src/localization_gate.cpp) | Owns command validation, the watchdog and optional recovery. | Stale evidence latches a hold. [Gate tests](../tests/gate_evidence.py) check stale proof, queued commands and terminal holds. |
| [PoseRecovery](../src/aisleops_mission/src/pose_recovery.hpp) | Owns pending service calls, seed, AMCL verification and [pose consensus](../src/aisleops_mission/src/pose_evidence.hpp). | Rejects stale or inconsistent evidence. [Consensus tests](../tests/pose_consensus.cpp) include yaw wrap and slow drift. |
| [DeliveryMission](../src/aisleops_mission/src/delivery_mission.cpp) | Owns the active route, action client and one retry per leg. | Startup holds preserve their diagnostic cause. [Startup tests](../tests/startup_hold.py) verify the gate stays latched. |
| [RuntimeMetrics](../src/aisleops_localization/include/aisleops_localization/runtime_metrics.hpp) | Owns counters in each monitored process. Timers publish snapshots through a separate topic. | [Checks](../tests/test_runtime.py) validate aggregation, timeouts and process exit parsing. |

## Maintenance decisions

1. **Keep the single-threaded executors.** The gate, recovery state, timestamps and counters are mutated by callbacks on the same executor. Two simultaneous callback groups could race a terminal hold against release. A parallel design would need explicit serialization of gate transitions and a test for a simultaneous resume and loss. The [recorded callback durations](runtime.md) give no reason to add that complexity today.
2. **Keep the clocks separate.** Use ROS time for TF lookup and message age. Use steady time for command expiry, health silence, service deadlines and callback duration. A paused simulator should not keep an earlier velocity command alive.
3. **Keep exactly one shutdown owner.** The mission client exits first. The lifecycle manager deactivates the Nav2 stack. ROS Launch forwards the final interrupt. The process supervisor applies a bounded fallback. Missing exit evidence stays unknown.
4. **Watch the remaining coupling.** Gate and mission status still use strings. A spelling change can break a consumer. If more clients are added, introduce a versioned status message and keep a compatibility publisher until the recorder, mission and tests migrate together. The current patch keeps existing topic names and watchdog thresholds.
