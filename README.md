# Warehouse robot route planning

ROS 2 Python project by Varga Péter, Széchenyi István University (2026/27/1).
Course: [Autonóm járművek és robotok programozása (GKNB_AUTM078)](https://sze-info.github.io/ajr/).

[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-34aec5)](https://docs.ros.org/en/humble/)

**ENG:** A differential-drive robot visits pickup points in a simulated warehouse and returns to its depot. The project compares FIFO, nearest neighbor and 2-opt ordering. The route can be replanned when an operator closes an aisle.

**HUN:** Autonóm raktárrobot szimulációja. A robot komissiózási pontokat keres fel, majd visszatér a depóba. A projekt három útvonaltervezési stratégiát hasonlít össze, és kezeli a folyosók kézi lezárását.

![Warehouse simulation in Gazebo](docs/images/warehouse-demo-gazebo.png)

## Packages

| Package | Description |
| --- | --- |
| [warehouse_sim](src/warehouse_sim) | Gazebo world, robot model and ROS bridge |
| [warehouse_planning](src/warehouse_planning) | Warehouse graph, Dijkstra search and pickup ordering |
| [warehouse_control](src/warehouse_control) | Odometry, waypoint tracking, mission execution and RViz markers |
| [warehouse_interfaces](src/warehouse_interfaces) | Custom messages and services |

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

## ROS 2 communication

The controller uses the IMU-assisted odometry topic in the integrated launch. The planner is a Python library called by the controller, not a separate ROS node.

```mermaid
flowchart LR
    G[Gazebo] --> B[warehouse_bridge]
    B -->|/warehouse/odom| E[heading_odometry]
    B -->|/warehouse/imu| E
    E -->|/warehouse/imu_odom| C[mission_controller]
    B -->|/clock| E
    B -->|/clock| C
    P[warehouse_planning library] --- C
    O[Operator] -->|Pause / resume services| C
    C -->|/warehouse/cmd_vel| B
    B --> G
    C -->|/warehouse/mission_plan_markers| R[RViz]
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

## Replanning

The robot can pause at a pickup point. The operator supplies a closed graph edge and the controller plans a new route for the remaining requests. If no valid route exists, the robot stays paused.

![Accepted detour in RViz](docs/images/warehouse-demo-rviz-detour.png)

Green: new planned route. Red: manually closed edge. Follow the [demo walkthrough](docs/warehouse-demo-video-walkthrough.md) to reproduce this example.

## Optional autonomous obstacle handling

Enable the simulated 360-degree LiDAR, TF chain and obstacle supervisor:

```bash
ros2 launch warehouse_control warehouse_demo.launch.py \
  headless:=false rviz:=true lidar:=true obstacle_case:=detour \
  'pickup_nodes:=["r1c0"]'
```

The obstacle is a physical box in Gazebo, not a preconfigured closed edge. The controller checks the scan against its active aisle segment, pauses, and replans from the previous graph node. If it has entered the aisle, it can return along a scan-checked corridor before restarting. No viable route or missing scan data prevents further motion. The existing manual demo remains the default. See [autonomous obstacle mode](docs/autonomous-obstacles.md).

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

The project simulates pickup service and uses an ideal IMU. Manual closures are the default; optional LiDAR mode is limited to the mapped warehouse and low-speed planar simulated obstacles. Real-hardware safety and general dynamic navigation are outside the scope. RViz shows plans, not measured trajectories.

## Tests and documentation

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
