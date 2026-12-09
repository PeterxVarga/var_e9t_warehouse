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

## Reproduction

Build/source the existing Humble workspace. A functioning rendering context is required for GPU LiDAR even in headless mode (e.g. isolated Xvfb with Mesa software rendering in the validation environment). For visual demonstration:

```bash
ros2 launch warehouse_control warehouse_demo.launch.py \
  headless:=false rviz:=true lidar:=true obstacle_case:=detour \
  'pickup_nodes:=["r1c0"]'
```

Use a new isolated ROS domain and Ignition partition for each validation case. Do not start a second controller. The validator uses the physical Gazebo pose stream solely as an independent observer; it never sends commands or supplies a closure to the mission controller.

```bash
python3 scripts/validate_autonomous_obstacles.py --case mid_edge --output /tmp/warehouse-mid-edge-fresh
```

Other cases: `normal`, `detour`, `unreachable`, `scan_loss`. The mid-edge case inserts a physical obstacle after the pickup during the return; the scan-loss case suspends and restores only the isolated LiDAR bridge. Existing tests cover the original manual mode.

## Scope

Fixed map and simulated static-height obstacles within the LiDAR plane; no arbitrary moving-object prediction, map updates, SLAM, multi-robot coordination, or certified collision-free/hardware safety. Physical clearance is evaluated on sampled simulator trajectories. Pose alignment uses the ideal IMU-assisted odometry and is not a guarantee of correct localization under real noise. A stopped mission with no feasible route is a valid fail-closed outcome.

## Qualification on 2026-12-08

See [versioned validation evidence](autonomy-validation-20261208.json) for the source trees, environment, measured results and failed attempts.

- The pre-guard revision passed all five physical scenarios. The stricter revision passed 987 regression tests (including 14 new tests), with no failures, errors or skips.
- Normal travel, unreachable-route hold and scan-loss hold passed on the stricter revision. The final diagnostic revision, with identical motion logic, also passed the full mid-edge obstacle, recovery, replanning and depot-return scenario (13,111 physical pose samples, zero sampled collisions, 4.74 cm depot error).
- Full static-detour completion passed in isolation on commit `0da5e09`: 20,022 physical samples, no sampled collisions, 4.86 cm depot error, 5.007 s final rest. Earlier concurrent VPS attempts stopped on the freshness guard. The exact timing cause was not isolated; no guard was relaxed.
- Both legacy manual integration scenarios passed. The graphical mid-edge recovery on commit `0da5e09` also passed: 14,598 physical samples, no sampled collisions, 4.82 cm depot error, 5.008 s final rest; launch and recorder exited 0. [Final evidence](autonomy-final-results.json) · [81-second demo](videos/warehouse-autonomous-demo.mp4).
- Simulation evidence is not a continuous collision-freedom proof or a real-hardware safety certification.
