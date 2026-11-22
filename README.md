# Warehouse robot route optimization with ROS 2

This project plans and executes pickup routes for a differential-drive robot in a
simulated warehouse. ROS 2 Humble controls the robot in Gazebo Fortress, using a
validated aisle graph, wheel distance and simulated IMU heading feedback.
Available pickup-order strategies are **FIFO**, **nearest neighbor (NN)** and
**NN + 2-opt**. The robot services each request and returns to its depot.
An operator can pause the mission, declare a *logical* aisle closure and
resume on a validated detour.

**Scope:** simulation, not a physical warehouse deployment. Closures are entered
by an operator; there is no automatic obstacle detection or physical barrier
inserted into Gazebo. RViz displays planned routes, not measured trajectories.
The simulated IMU heading is ideal; robot localization and collision safety
are not proven for real hardware.

## Run the integrated demo

The ROS 2 Humble / Gazebo Fortress container was exercised with rootless Podman
on Linux (Fedora host). From the repository root, build the local image if it is
not present:

```bash
podman build -f Containerfile -t localhost/var-e9t-warehouse:humble .
```

**Terminal 1 — dedicated headless demo container:**

```bash
podman run --rm -it --name warehouse-demo-interactive \
  --network private --ipc private \
  -e ROS_DOMAIN_ID=171 -e ROS_LOCALHOST_ONLY=1 \
  -e IGN_PARTITION=warehouse_demo_interactive \
  -v "$PWD:/workspace:Z" localhost/var-e9t-warehouse:humble bash
```

Inside this container, prepare the installed ROS packages:

```bash
cd /workspace
source /opt/ros/humble/setup.bash
colcon build --packages-up-to warehouse_control
source install/setup.bash
```

**Terminal 2 — attach to the same container and start the operator helper
*before* starting the mission:**

```bash
podman exec -it warehouse-demo-interactive bash
source /opt/ros/humble/setup.bash
source /workspace/install/setup.bash
cd /workspace
python3 scripts/warehouse_demo_assistant.py
```

Back in **terminal 1**, launch the mission:

```bash
ros2 launch warehouse_control warehouse_demo.launch.py \
  headless:=true rviz:=false strategy:=fifo \
  'pickup_nodes:=["r1c0","r1c0","r0c0"]'
```

The helper requests a pause after the first pickup completes. At its prompt,
manually type **`r0c0 r1c0`** to request the closure; the controller checks
stationary fresh odometry, the declared node and the replacement route before
resuming. Do not start a second controller in the same ROS domain. Stop the
launch with Ctrl+C and allow its child processes to exit.

For the **graphical Gazebo + RViz launch**, terminal setup and exact recording
sequence, follow the
[operator demo walkthrough](docs/warehouse-demo-video-walkthrough.md).
The [integrated launch reference](docs/integrated-warehouse-demo.md) also
includes direct pause/resume service commands. **No recorded video is included.**

## Screenshots from a real GUI simulation

![Gazebo warehouse with the robot following the detour beside the shelf rows](docs/images/warehouse-demo-gazebo.png)

*Gazebo Fortress: robot moving through the simulated warehouse during the
2026-11-22 GUI run.*

![RViz plan with the accepted green detour around the red manually closed aisle](docs/images/warehouse-demo-rviz-detour.png)

*RViz: accepted green route and red manually closed logical edge. The
visualization is a plan, not an observed physical track.*

## Measured results

For the same pickup requests (`r1c2`, `r2c0`, `r2c4`), the **2026-10-20
IMU-backed controller campaign** recorded three fresh headless runs per
strategy. The first numeric column is **planned graph distance**, while the
second is **measured mission duration in simulation seconds**; the figures are
not interchangeable and are not wall-clock execution times.

| Strategy | Planned graph distance | Mission duration (sim s, 3 runs) |
|---|---:|---:|
| FIFO | 32 m | 264.805–267.367 |
| NN | 28 m | 234.541–237.472 |
| NN + 2-opt | 24 m | 197.582–199.987 |

That campaign passed 627 planning/control package tests and the stated
simulation acceptance gates. Its limits and earlier raw-wheel NN failure
are recorded below; these results apply to the tested IMU-remapped
configuration only.

On **2026-11-22**, a separate *fresh headless* integrated detour trial passed
pause/rest, accepted closure, ten-node detour, all three original request IDs,
depot return, sampled physical position and a 5.001 s final stop.
The measured physical depot error was **0.0489 m**. A different
*GUI Gazebo/RViz* run with the operator helper reached `REACHED` after
all three requests; test input was supplied programmatically, rather than
typed by a human. Another fresh headless case rejected an unreachable closure
set and remained `PAUSED` with zero commands. These are three distinct
sources of evidence, not one combined experiment. Raw evidence remains local
and excluded from the submission.

See the [reproducible 100-mission ordering benchmark](docs/ordering-comparison.md)
for exact graph-distance references and offline planning-time measurements.

## AI use

OpenAI Codex and ChatGPT were used to generate and edit parts of the
documentation and to assist with parts of the implementation and testing.
All reported outcomes refer to stated checks; AI-generated text is not
substituted for test evidence.

## Technical reference

The [detailed technical notes](docs/warehouse-technical-reference.md) retain
implementation steps, validation tables, historical (including failed)
measurements, and cited ROS/Gazebo resources. The separately preserved local
accuracy-diagnosis report and raw logs are not included in the submission.
