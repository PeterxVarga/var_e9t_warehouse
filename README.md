# Autonomous warehouse robot

ROS 2 Python project by Varga Péter, Széchenyi István University (2026/27/1).
Course: [Autonóm járművek és robotok programozása (GKNB_AUTM078)](https://sze-info.github.io/ajr/).

[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-34aec5)](https://docs.ros.org/en/humble/)
[![ROS 2 validation](https://github.com/PeterxVarga/var_e9t_warehouse/actions/workflows/ros2-validation.yml/badge.svg?branch=main)](https://github.com/PeterxVarga/var_e9t_warehouse/actions/workflows/ros2-validation.yml)

**ENG:** A differential-drive robot visits pickup points in a simulated warehouse and returns to its depot. The project compares FIFO, nearest neighbor and 2-opt ordering. The robot can detect physical obstacles with a simulated LiDAR, stop, recover to a graph node and autonomously replan. Manual closure services remain available.

**HUN:** Autonóm raktárrobot szimulációja. A robot komissiózási pontokat keres fel, majd visszatér a depóba. A projekt három útvonaltervezési stratégiát hasonlít össze, és LiDAR-alapú akadályérzékeléssel önállóan újratervez. A kézi folyosólezárás továbbra is használható.

![Autonomous recovery and replanning in Gazebo and RViz](docs/images/warehouse-autonomous-demo.gif)

[Watch the autonomous demo (81 s, MP4)](docs/videos/warehouse-autonomous-demo.mp4). Actual simulated motion; accelerated sections are labeled. A test harness inserts a physical obstacle during the return leg. No operator closure or robot command is supplied.

## Packages

| Package | Description |
| --- | --- |
| [warehouse_sim](src/warehouse_sim) | Gazebo world, robot model and ROS bridge |
| [warehouse_planning](src/warehouse_planning) | Warehouse graph, Dijkstra search and pickup ordering |
| [warehouse_control](src/warehouse_control) | Odometry, waypoint tracking, mission execution and RViz markers |
| [warehouse_interfaces](src/warehouse_interfaces) | Custom messages and services |

## Quick start: reproduce autonomous obstacle handling

On Linux with Podman and Git, clone this repository and run:

```bash
git clone https://github.com/PeterxVarga/var_e9t_warehouse.git
cd var_e9t_warehouse
bash scripts/run_autonomous_demo.sh
```

This builds the container and ROS workspace, starts an isolated Gazebo server with a virtual display for GPU LiDAR, and runs the same physical mid-edge obstacle scenario as in the video. No desktop session or manual robot control is needed. The script prints the evidence directory; a successful run ends with `PASS` and the path to `result.json`. The output contains simulation logs, sampled physical poses and commands, the source fingerprints and container image ID.

The default runner passed a fresh isolated build and full mission on 2026-12-09 ([recorded result](docs/one-command-validation-20261209.json)). For other scenarios and environment requirements, see [autonomous obstacle validation](docs/autonomous-obstacles.md#one-command-validation).

## Build and run

The project uses ROS 2 Humble and Gazebo Fortress. The container setup was tested on Fedora with rootless Podman.

```bash
git clone https://github.com/PeterxVarga/var_e9t_warehouse.git
cd var_e9t_warehouse
podman build -f Containerfile -t localhost/var-e9t-warehouse:humble .
podman run --rm -it --name warehouse-demo-interactive \
  --network private --ipc private \
  -e ROS_DOMAIN_ID=171 -e ROS_LOCALHOST_ONLY=1 \
  -e IGN_PARTITION=warehouse_demo_interactive \
  -v "$PWD:/workspace:Z" localhost/var-e9t-warehouse:humble bash
```

Inside the container:

```bash
cd /workspace
source /opt/ros/humble/setup.bash
colcon build --packages-up-to warehouse_control
source install/setup.bash
ros2 launch warehouse_control warehouse_demo.launch.py \
  headless:=true rviz:=false strategy:=nn-2opt \
  'pickup_nodes:=["r1c2","r2c0","r2c4"]'
```

For the graphical version with Gazebo and RViz, see the [desktop demo instructions](docs/warehouse-demo-video-walkthrough.md). Stop the current launch before starting another mission.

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

| Topic | Message type |
| --- | --- |
| `/warehouse/odom` | `nav_msgs/msg/Odometry` |
| `/warehouse/imu` | `sensor_msgs/msg/Imu` |
| `/warehouse/imu_odom` | `nav_msgs/msg/Odometry` |
| `/warehouse/cmd_vel` | `geometry_msgs/msg/Twist` |
| `/warehouse/mission_plan_markers` | `visualization_msgs/msg/MarkerArray` |
| `/clock` | `rosgraph_msgs/msg/Clock` |
| `/warehouse/scan` (LiDAR mode) | `sensor_msgs/msg/LaserScan` |
| `/warehouse/autonomy_state` (LiDAR mode) | `std_msgs/msg/String` |
| `/tf`, `/tf_static` (LiDAR mode) | `tf2_msgs/msg/TFMessage` |

| Service | Type |
| --- | --- |
| `/warehouse/pause_mission` | `std_srvs/srv/Trigger` |
| `/warehouse/resume_mission` | `warehouse_interfaces/srv/ResumeMission` |
| `/warehouse/resume_mission_with_closures` | `warehouse_interfaces/srv/ResumeMissionWithClosures` |

Launch arguments:

| Argument | Default | Description |
| --- | --- | --- |
| `strategy` | `fifo` | `fifo`, `nn` or `nn-2opt` |
| `pickup_nodes` | `["r1c0","r1c0","r0c0"]` | List of pickup requests |
| `headless` | `true` | Disable Gazebo GUI |
| `rviz` | `false` | Open RViz |
| `startup_timeout` | `30.0` | Odometry estimator startup timeout (wall seconds) |
| `lidar` | `false` | Enable scan-based autonomous obstacle handling |
| `obstacle_case` | `none` | Optional physical fixtures: `detour` or `unreachable` |

## Route planning

The warehouse is represented by a graph with 20 nodes and 22 edges. Dijkstra finds the shortest path between two nodes on this graph.

- FIFO visits requests in their original order.
- Nearest neighbor selects the closest remaining request using graph distance.
- NN + 2-opt improves the nearest-neighbor tour by reversing parts of its order when this reduces total distance.

All three strategies include the return to the depot.

![Three planned routes on the warehouse graph](docs/images/warehouse-route-comparison.svg)

[Planning and control details](docs/system.md) include source-file links and the individual leg lengths.

## Autonomous obstacle handling

The optional LiDAR mode checks the active aisle against fresh, pose-aligned scans. It stops before an obstruction, identifies the blocked graph edge and, if necessary, returns along a checked corridor to the preceding node. The existing mission planner then finds a replacement route without repeating completed requests. An unreachable mission or invalid sensor coverage prevents further motion.

In a built workspace with a graphical rendering context:

```bash
ros2 launch warehouse_control warehouse_demo.launch.py \
  headless:=false rviz:=true lidar:=true obstacle_case:=detour \
  'pickup_nodes:=["r1c0"]'
```

This example places a physical box in Gazebo. The planner is not given its position or a closure in advance. The recorded mid-edge scenario inserts the box while the robot is moving. See [autonomous obstacle mode](docs/autonomous-obstacles.md) for reproduction and limits. GPU LiDAR needs a rendering context even in headless mode.

Manual closures remain the default for compatibility. [Manual demo video](docs/videos/warehouse-demo.mp4) · [service walkthrough](docs/warehouse-demo-video-walkthrough.md).

## Results

The same three pickup requests were tested with each strategy in three headless simulation runs on 2026-10-20.

| Strategy | Planned distance | Mission duration (simulation s) |
| --- | ---: | ---: |
| FIFO | 32 m | 264.805–267.367 |
| NN | 28 m | 234.541–237.472 |
| NN + 2-opt | 24 m | 197.582–199.987 |

The optimized route was 25% shorter than FIFO in this example. In a separate offline benchmark of 100 generated missions with 4–8 requests, NN + 2-opt reached the exact graph optimum in 94 cases. Its median planning time was 2.29 ms.

![Route length and exact-optimum comparison](docs/images/ordering-results.svg)

See the [benchmark method and results](docs/ordering-comparison.md). In a separate headless detour trial on 2026-11-22, all three requests were served and the measured depot position error was 0.0489 m.

### Final integration results (2026-12-08)

| Check | Result |
| --- | --- |
| Regression suite | 987 tests; zero failures, errors or skips |
| Legacy manual scenarios | 2/2 passed |
| Autonomous headless scenarios | 5/5 demonstrated across the final motion logic revisions |
| Isolated static obstacle detour | 20,022 physical pose samples; zero sampled collisions; 4.86 cm depot error |
| Graphical mid-edge recovery | 14,598 physical pose samples; zero sampled collisions; 4.82 cm depot error |
| Graphical shutdown and capture | Both exited 0 |

The final static-detour and graphical runs used source commit `0da5e09`. Prior parallel VPS trials stopped on the freshness guard; the exact timing cause was not isolated. The isolated retry passed without relaxing the guard. See [final results](docs/autonomy-final-results.json) and [earlier qualification evidence](docs/autonomy-validation-20261208.json).

The project simulates pickup service and uses an ideal IMU. Manual closures are the default; optional LiDAR mode is limited to the mapped warehouse and low-speed planar simulated obstacles. Real-hardware safety and general dynamic navigation are outside the scope. RViz shows planned routes, not measured trajectories, together with live LiDAR returns. Sampled collision checks are not a real-hardware safety certification.

## Tests and documentation

[GitHub Actions](https://github.com/PeterxVarga/var_e9t_warehouse/actions/workflows/ros2-validation.yml) builds the same container and ROS workspace, runs the regression suite and checks two physical LiDAR fail-closed scenarios (unreachable route and scan loss) on pushes to main and pull requests. A manually dispatched workflow can run all five autonomous scenarios. Downloadable run artifacts contain the source commit, image ID, test XML and simulator evidence. CI results are separate from the recorded graphical demonstration.


```bash
colcon test --packages-select warehouse_planning warehouse_control \
  --return-code-on-test-failure
colcon test-result --verbose
```

- [Project documentation and validation index](docs/README.md)
- [Integrated demo and service examples](docs/integrated-warehouse-demo.md)
- [Ordering benchmark](docs/ordering-comparison.md)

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
