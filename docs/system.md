# How the project works

## Planning

The [warehouse graph](../src/warehouse_planning/config/warehouse_graph.json) has 20 nodes and 22 undirected edges. Nodes are in the Gazebo world coordinate system and edges follow the aisles. The [world](../src/warehouse_sim/worlds/warehouse.sdf) has three shelf rows; the planner checks nodes and edges against the static geometry before use.

| File | Role |
| --- | --- |
| [roadmap.py](../src/warehouse_planning/warehouse_planning/roadmap.py) | Load and validate graph, find shortest paths using Dijkstra, remove closed edges |
| [ordering.py](../src/warehouse_planning/warehouse_planning/ordering.py) | Nearest-neighbor ordering and 2-opt |
| [mission.py](../src/warehouse_planning/warehouse_planning/mission.py) | Join individual graph paths into a depot-return mission |
| [compare_ordering.py](../src/warehouse_planning/warehouse_planning/compare_ordering.py) | Compare strategies against exhaustive ordering |

Dijkstra solves the path between two nodes, not the order of visiting all requests. FIFO keeps the input order. Nearest neighbor selects the nearest remaining request; 2-opt reverses subsequences and accepts the first strictly shorter full tour, including the return. It is a heuristic, not a guarantee of the global optimum.

![Actual graph routes for the three strategies](images/warehouse-route-comparison.svg)

Original requests: 1 = `r1c2`, 2 = `r2c0`, 3 = `r2c4`; depot = `r0c0`. The diagram uses the route nodes returned by the repository's Python planner. The geometry and all three distances were checked again offline on 2026-12-07; this was not a ROS or Gazebo motion test.

| Strategy | Request order | Leg lengths (m) | Total (m) |
| --- | --- | --- | ---: |
| FIFO | 1, 2, 3 | 6 + 6 + 8 + 12 | 32 |
| NN | 2, 1, 3 | 4 + 6 + 6 + 12 | 28 |
| NN + 2-opt | 2, 3, 1 | 4 + 8 + 6 + 6 | 24 |

The exhaustive reference is 24 m (six permutations). Different request orders can have the same optimal distance. To reproduce the routes in a built ROS workspace:

```bash
ros2 run warehouse_planning compare_ordering --pickups r1c2 r2c0 r2c4 --exact --json
```

## Control and communication

The [simulation launch](../src/warehouse_sim/launch/simulation.launch.py) starts Gazebo and the `warehouse_bridge` node. The [heading odometry node](../src/warehouse_control/warehouse_control/heading_odometry_node.py) combines wheel displacement and simulated IMU orientation. The [mission controller](../src/warehouse_control/warehouse_control/mission_controller.py) follows planned waypoints using the [control calculation](../src/warehouse_control/warehouse_control/control.py), sends velocity commands, tracks request completion and handles operator services.

- The IMU and wheel odometry subscriptions use the sensor-data QoS profile (best effort). The controller's odometry subscriber uses best effort and depth 1.
- Velocity commands use reliable, volatile QoS, depth 1. RViz plan markers use reliable, transient-local QoS, depth 1, so a late subscriber can receive the latest plan.
- The planner uses the world frame; the controller and RViz plan markers use `odom` with the known spawn transform. A complete TF tree is not published.
- The controller checks fresh feedback and commands zero on a detected fault. This is not a drive-side watchdog and does not guarantee stopping if the command bridge fails.
- Pause and resume use request/response services. A resume with closures checks the stopped pose, fresh odometry, the declared node and a valid replacement plan before continuing.

See the [integrated demo](integrated-warehouse-demo.md) for the actual service commands and the [benchmark](ordering-comparison.md) for measurement details.

## Implementation and sources

The repository contains Python implementations of graph planning, ordering, mission logic, odometry and waypoint control, plus the warehouse and robot SDF models. ROS 2 supplies communication and runtime infrastructure; Gazebo supplies simulation, the DiffDrive plugin and IMU sensor. The algorithm papers in the [README](../README.md#references) are background references, not claims that their source code was copied. ChatGPT and Codex assisted with parts of the implementation, tests and documentation.
