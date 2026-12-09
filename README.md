# Autonomous warehouse robot

ROS 2 Python project by Varga Péter, Széchenyi István University (2026/27/1).
Course: [Autonóm járművek és robotok programozása (GKNB_AUTM078)](https://sze-info.github.io/ajr/).

[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-34aec5)](https://docs.ros.org/en/humble/)
[![ROS 2 validation](https://github.com/PeterxVarga/var_e9t_warehouse/actions/workflows/ros2-validation.yml/badge.svg?branch=main)](https://github.com/PeterxVarga/var_e9t_warehouse/actions/workflows/ros2-validation.yml)

**ENG:** A differential-drive robot visits pickup points in a simulated warehouse and returns to its depot. The project compares FIFO, nearest neighbor and 2-opt ordering. The robot can detect physical obstacles with a simulated LiDAR, stop, recover to a graph node and autonomously replan. Manual closure services remain available.

**HUN:** Autonóm raktárrobot szimulációja. A robot komissiózási pontokat keres fel, majd visszatér a depóba. A projekt három útvonaltervezési stratégiát hasonlít össze, és LiDAR-alapú akadályérzékeléssel önállóan újratervez. A kézi folyosólezárás továbbra is használható.

![Autonomous recovery and replanning in Gazebo and RViz](docs/images/warehouse-autonomous-demo.gif)

[Watch the autonomous demo (81 s, MP4)](docs/videos/warehouse-autonomous-demo.mp4). Actual simulated motion; accelerated sections are labeled. A test harness inserts a physical obstacle during the return leg. No operator closure or robot command is supplied.

## Quick start: reproduce autonomous obstacle handling

On Linux with Podman and Git, clone this repository and run:

```bash
git clone https://github.com/PeterxVarga/var_e9t_warehouse.git
cd var_e9t_warehouse
bash scripts/run_autonomous_demo.sh
```

This builds the container and ROS workspace, starts an isolated Gazebo server with a virtual display for GPU LiDAR, and runs the same physical mid-edge obstacle scenario as in the video. No desktop session or manual robot control is needed. The script prints the evidence directory; a successful run ends with `PASS` and the path to `result.json`. The output contains simulation logs, sampled physical poses and commands, the source fingerprints and container image ID.

The default runner passed a fresh build and full mission on 2026-12-09 ([evidence](docs/one-command-validation-20261209.json)). See [validation cases and requirements](docs/autonomous-obstacles.md#one-command-validation) or [interactive run instructions](docs/usage.md).

## How it works

The fixed aisle graph has 20 nodes and 22 edges. Dijkstra computes graph paths; FIFO, nearest neighbor and 2-opt determine request order. The robot returns to the depot after serving its requests. Optional LiDAR mode checks fresh scan returns against the active aisle, stops, recovers to a known node if needed, and replans while preserving completed requests. Unreachable routes or unavailable scan data stop further motion.

[Planning routes](docs/system.md#planning) · [Autonomy and safety gates](docs/autonomous-obstacles.md) · [Manual closure example](docs/integrated-warehouse-demo.md).

## Packages

| Package | Description |
| --- | --- |
| [warehouse_sim](src/warehouse_sim) | Gazebo world, robot model and ROS bridge |
| [warehouse_planning](src/warehouse_planning) | Warehouse graph, Dijkstra search and pickup ordering |
| [warehouse_control](src/warehouse_control) | Odometry, waypoint tracking, mission execution and RViz markers |
| [warehouse_interfaces](src/warehouse_interfaces) | Custom messages and services |

## Architecture and ROS 2 communication

The controller uses the IMU-assisted odometry topic in the integrated launch. The planner is a Python library called by the controller, not a separate ROS node.

```mermaid
flowchart LR
    G[Gazebo: robot, world, IMU, LiDAR] --> B[warehouse_bridge]
    G --> L[warehouse_lidar_bridge]
    L -->|/warehouse/scan| C
    B -->|/warehouse/odom| E[heading_odometry]
    B -->|/warehouse/imu| E
    E -->|/warehouse/imu_odom| C
    B -->|/clock| E
    B -->|/clock| C
    subgraph Control[Mission control: single node]
      C[mission_controller]
      S[Obstacle supervisor]
      C --- S
    end
    P[warehouse_planning library] --- C
    O[Operator] -->|Pause / resume services| C
    C -->|/warehouse/cmd_vel| B
    B --> G
    C -->|/warehouse/mission_plan_markers| R[RViz]
    S -->|/tf and /tf_static| R
    L -->|/warehouse/scan| R
    S -->|/warehouse/autonomy_state| A[Status observer]
```

[ROS 2 interfaces, QoS, TF and implementation details](docs/system.md) · [Launch arguments](docs/usage.md#launch-arguments).

## Results

| Strategy | Planned distance | Mission duration (simulation s) |
| --- | ---: | ---: |
| FIFO | 32 m | 264.805–267.367 |
| NN | 28 m | 234.541–237.472 |
| NN + 2-opt | 24 m | 197.582–199.987 |

For the tested three-request mission, NN + 2-opt reduced planned distance by 25% compared with FIFO. In a separate 100-mission offline benchmark it reached the exact graph optimum in 94 cases.

| Validation | Recorded result |
| --- | --- |
| Regression tests (full hosted CI) | 988/988; zero failures, errors or skips |
| Physical autonomous scenarios (full hosted CI) | 6/6 passed on one source revision; 33,228 physical samples, zero sampled collisions |
| Graphical mid-edge recovery | 14,598 physical samples, zero sampled collisions, 4.82 cm depot error |
| One-command mid-edge reproduction | Passed fresh build and full mission |

[Full CI qualification](docs/full-ci-validation-20261209.json) · [Recovery fault before/after evidence](docs/recovery-fault-validation-20261209.json) · [Measurement methods, source revisions and limitations](docs/validation.md) · [Ordering benchmark](docs/ordering-comparison.md) · [GitHub Actions](https://github.com/PeterxVarga/var_e9t_warehouse/actions/workflows/ros2-validation.yml).

## Scope

Known warehouse map, low-speed planar simulated obstacles, simulated pickup service and ideal IMU. LiDAR is opt-in; manual closures remain the default. The project is not SLAM, general dynamic navigation or certified hardware safety. Earlier concurrent simulation trials hit the freshness guard; the precise timing cause remains unresolved ([qualification record](docs/autonomous-obstacles.md#qualification-on-2026-12-08)).

## Documentation

- [Run and reproduce](docs/usage.md)
- [Architecture and ROS 2 interfaces](docs/system.md)
- [LiDAR, recovery and replanning](docs/autonomous-obstacles.md)
- [Validation and results](docs/validation.md)
- [Documentation index and historical engineering records](docs/README.md)

## References

- [ROS 2 Humble documentation](https://docs.ros.org/en/humble/)
- [Gazebo Fortress: building a robot](https://gazebosim.org/docs/fortress/building_robot/)
- [ROS and Gazebo integration](https://gazebosim.org/docs/fortress/ros2_integration/)
- [Dijkstra (1959), A note on two problems in connexion with graphs](https://doi.org/10.1007/BF01386390)
- [Rosenkrantz et al. (1977), An analysis of several heuristics for the traveling salesman problem](https://doi.org/10.1137/0206041)
- [Croes (1958), A method for solving traveling-salesman problems](https://doi.org/10.1287/opre.6.6.791)

The algorithm papers are background references.

The graph planner and mission logic are implemented in this repository; ROS and Gazebo provide the middleware and simulation components. ChatGPT and Codex assisted with parts of the implementation, tests and documentation.

License: [BSD-3-Clause](LICENSE).
