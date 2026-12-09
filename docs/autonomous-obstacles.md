# Autonomous obstacle mode

Opt-in with `lidar:=true`. The existing manual mission remains unchanged by default.

## Data path

Gazebo Fortress GPU LiDAR (360 samples, 10 Hz) → dedicated `ros_gz_bridge` → `/warehouse/scan` → `ObstacleSupervisor` inside `MissionController`. The supervisor uses timestamp-aligned IMU-assisted odometry, not simulator world truth. TF: `world → odom → warehouse_robot/base_link → warehouse_robot/base_link/lidar`. The static world transform uses the known spawn; this is not SLAM. Dynamic TF is emitted during active odometry processing. `/warehouse/autonomy_state` is a transient-local status topic; RViz has a separate LiDAR display configuration. The mission controller remains the sole velocity publisher.

## Decision and motion gates

- Full-circle scan geometry, finite ranges or positive infinity (no return), matching frame and strictly advancing timestamp. Missing, invalid or stale data stops motion; faults during a mission latch.
- At most 0.4 s simulation scan age, 0.7 s arrival age, 75 ms scan/odometry skew. The last fresh aligned observation may bridge callback ordering, not a sensor outage.
- A 0.40 m capsule around the active graph edge detects returns in the travel corridor; a second hit is required to classify the edge. The live pose-to-target corridor is checked too; an obstruction there without a matching graph-edge hit stops rather than guessing a closure.
- Detected closures accumulate for the mission; no automatic reopening. Existing manual services remain subject to the same gates. An explicit operator pause cancels automatic recovery.
- Replanning uses the existing atomic pause/resume contract and preserves completed request IDs. Mid-edge recovery is limited to the prior graph corridor, requires verified rest before moving, checks the return corridor against fresh full-circle scans, limits recovery speed to 0.10 m/s and verifies rest again at the node. Invalid pose, obstructed return, or unreachable remaining mission causes a hold.
- Autonomy requires low-speed control limits (0.15 m/s, 0.60 rad/s, 0.05 m goal tolerance, 0.35 rad turn threshold or stricter).

## One-command validation

Requirements: Linux, Podman, Git, an internet connection for the initial image build and sufficient resources for Gazebo software rendering. The runner sets a 5-CPU limit, a 4 GiB memory limit and two Mesa software-rendering threads. A slower or heavily loaded host can trigger the existing freshness watchdog; do not loosen it to make a demonstration pass.

From the repository root:

```bash
bash scripts/run_autonomous_demo.sh
```

The default is `mid_edge`. Other supported arguments are:

| Case | Expected outcome |
| --- | --- |
| `mid_edge` | Physical obstacle appears during return; recover, replan and reach depot |
| `detour` | Existing physical obstacle detected before entry; complete alternative route |
| `normal` | Complete without an obstacle or false closure |
| `unreachable` | No viable route; remain stopped |
| `scan_loss` | Stop on missing scans during normal travel; do not restart after transport restoration |
| `recovery_scan_loss` | Interrupt the LiDAR during active mid-edge recovery; require a latched fault and no renewed velocity after restoration |

For example, `bash scripts/run_autonomous_demo.sh scan_loss` checks the fail-closed behavior. A user session on a rootless server without a systemd user manager can select Podman's supported alternate cgroup manager with `PODMAN_CGROUP_MANAGER=cgroupfs`. This is not required for a normal desktop Podman installation.

The runner copies the source into a temporary snapshot, builds inside a disposable container, and retains results in a printed temporary directory on the host. Existing workspace build products and desktop windows are not used. `source-status.txt` identifies local edits; `source-sha256.txt` fingerprints the inputs. The result is a PASS only if the validator exits successfully; a missing or failed result is not proof of completion. Review `<case>/result.json`, the raw logs and physical samples, and `validation.log`.

## Reproduction

For an interactive visual run, build/source the existing Humble workspace. A functioning rendering context is required for GPU LiDAR even in headless mode (e.g. isolated Xvfb with Mesa software rendering in the validation environment). For visual demonstration:

```bash
ros2 launch warehouse_control warehouse_demo.launch.py \
  headless:=false rviz:=true lidar:=true obstacle_case:=detour \
  'pickup_nodes:=["r1c0"]'
```

Use a new isolated ROS domain and Ignition partition for each validation case. Do not start a second controller. The validator uses the physical Gazebo pose stream solely as an independent observer; it never sends commands or supplies a closure to the mission controller.

```bash
python3 scripts/validate_autonomous_obstacles.py --case mid_edge --output /tmp/warehouse-mid-edge-fresh
```

Other cases: `normal`, `detour`, `unreachable`, `scan_loss`, `recovery_scan_loss`. The mid-edge case inserts a physical obstacle after the pickup during the return; both scan-loss cases suspend and restore only the isolated LiDAR bridge. The recovery variant first confirms a nonzero recovery command. Existing tests cover the original manual mode.

## Scope

Fixed map and simulated static-height obstacles within the LiDAR plane; no arbitrary moving-object prediction, map updates, SLAM, multi-robot coordination, or certified collision-free/hardware safety. Physical clearance is evaluated on sampled simulator trajectories. Pose alignment uses the ideal IMU-assisted odometry and is not a guarantee of correct localization under real noise. A stopped mission with no feasible route is a valid fail-closed outcome.

## Qualification on 2026-12-08

The autonomous scenarios were demonstrated across the final motion-logic revisions. The table identifies the successful evidence; it does not imply that every trial passed on the same commit.

| Scenario | Verified outcome | Evidence |
| --- | --- | --- |
| Normal | Depot error 4.92 cm, no false closure | Stricter source tree |
| Static detour | 20,022 physical samples, no sampled collisions, 4.86 cm depot error | Final commit `0da5e09` |
| Unreachable | Remained stopped for 5.012 s | Stricter source tree |
| Mid-edge recovery | 13,111 physical samples, no sampled collisions, 4.74 cm depot error | Final diagnostic revision |
| Scan loss | Stopped; restored scan stream did not restart motion | Stricter source tree |
| Graphical mid-edge recovery | 14,598 physical samples, no sampled collisions, 4.82 cm depot error; launch and recorder exited 0 | Final commit `0da5e09` |

The stricter source tree (`2012058b0c0160703ee8ac2fe4429a78bcf87c14`) passed 987 regression tests (14 new), with no failures, errors or skips. Both legacy manual integration scenarios passed. The final diagnostic revision added freshness logging without changing motion logic. The pre-guard revision also passed all five physical scenarios.

Earlier concurrent VPS trials stopped on the freshness guard. The precise timing cause was not isolated. The static detour subsequently passed in isolation, without relaxing any guard.

[Original qualification evidence](autonomy-validation-20261208.json) · [Final isolated and graphical results](autonomy-final-results.json) · [81-second demo](videos/warehouse-autonomous-demo.mp4).

Simulation evidence is not a continuous collision-freedom proof or a real-hardware safety certification.

## One-command reproduction on 2026-12-09

A clean container build and the default mid-edge scenario passed using the new runner on a rootless VPS: all four packages built, 13,567 physical pose samples, zero sampled collisions, 4.86 cm depot error, 5.014 s verified final rest and exit code 0. See [the recorded result and source fingerprints](one-command-validation-20261209.json). This verifies the default runner path, not every optional argument on every host.

## Recovery fault regression (2026-12-09)

A scan interruption during active recovery exposed a terminal-state overwrite in the shared control tick: a safety callback set FAULT, but the normal tick tail restored RECOVERING while the recovery flag was still set. The fix returns immediately with zero velocity whenever the command calculation latches a terminal state. No sensing or motion thresholds changed.

The original controller emitted 126 nonzero commands more than 0.1 simulation seconds after the observed fault in the physical trial. The fixed controller emitted zero by the same measurement, including after scan restoration, and remained stationary for 5.012 simulation seconds (2,101 physical pose samples; no sampled collisions). The complete regression suite passed 988 tests; all three physical fail-closed checks passed. The added recovery_scan_loss case runs in the default CI smoke suite. [Before/after evidence and source fingerprints](recovery-fault-validation-20261209.json).

## Full hosted qualification (2026-12-09)

All six scenarios subsequently passed on main commit ad1a3d3 in a single hosted workflow, with 988 successful regression tests. See [the full qualification and measurement table](validation.md#full-six-scenario-hosted-qualification-december-9) and [the retained JSON record](full-ci-validation-20261209.json). Earlier experiments above retain their original revision scope.
