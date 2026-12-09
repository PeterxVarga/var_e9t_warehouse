# Running the warehouse robot

For automated physical verification from a clean clone, start with the [one-command validator](autonomous-obstacles.md#one-command-validation). This page describes interactive runs and the regression suite.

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

For the graphical version with Gazebo and RViz, see the [desktop demo instructions](warehouse-demo-video-walkthrough.md). Stop the current launch before starting another mission.

## Launch arguments

| Argument | Default | Description |
| --- | --- | --- |
| `strategy` | `fifo` | `fifo`, `nn` or `nn-2opt` |
| `pickup_nodes` | `["r1c0","r1c0","r0c0"]` | List of pickup requests |
| `headless` | `true` | Disable Gazebo GUI |
| `rviz` | `false` | Open RViz |
| `startup_timeout` | `30.0` | Odometry estimator startup timeout (wall seconds) |
| `lidar` | `false` | Enable scan-based autonomous obstacle handling |
| `obstacle_case` | `none` | Optional physical fixtures: `detour` or `unreachable` |

## Autonomous obstacle handling

The optional LiDAR mode checks the active aisle against fresh, pose-aligned scans. It stops before an obstruction, identifies the blocked graph edge and, if necessary, returns along a checked corridor to the preceding node. The existing mission planner then finds a replacement route without repeating completed requests. An unreachable mission or invalid sensor coverage prevents further motion.

In a built workspace with a graphical rendering context:

```bash
ros2 launch warehouse_control warehouse_demo.launch.py \
  headless:=false rviz:=true lidar:=true obstacle_case:=detour \
  'pickup_nodes:=["r1c0"]'
```

This example places a physical box in Gazebo. The planner is not given its position or a closure in advance. The recorded mid-edge scenario inserts the box while the robot is moving. See [autonomous obstacle mode](autonomous-obstacles.md) for reproduction and limits. GPU LiDAR needs a rendering context even in headless mode.

Manual closures remain the default for compatibility. [Manual demo video](videos/warehouse-demo.mp4) · [service walkthrough](warehouse-demo-video-walkthrough.md).

## Run the regression suite

In the built, sourced workspace:

```bash
colcon test --packages-select warehouse_planning warehouse_control \
  --return-code-on-test-failure
colcon test-result --verbose
```
