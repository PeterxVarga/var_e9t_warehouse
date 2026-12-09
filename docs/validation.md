# Validation and results

This page distinguishes offline graph benchmarks, physical simulation and hosted continuous integration. All physical measurements are from Gazebo, not real hardware.

## Route-ordering comparison

The same three pickup requests were tested in three headless runs per strategy on 2026-10-20.

| Strategy | Planned distance | Mission duration (simulation s) |
| --- | ---: | ---: |
| FIFO | 32 m | 264.805–267.367 |
| NN | 28 m | 234.541–237.472 |
| NN + 2-opt | 24 m | 197.582–199.987 |

The optimized route was 25% shorter than FIFO in this example. In the separate offline 100-mission benchmark (4–8 requests), NN + 2-opt reached the exact graph optimum in 94 cases; median planning time was 2.29 ms. These are illustrative measured outcomes, not guarantees of optimum or real-time performance.

![Route length and exact-optimum comparison](images/ordering-results.svg)

[Full benchmark methodology and reproduction](ordering-comparison.md) · [Graph routes and leg lengths](system.md#planning).

## Autonomous physical qualification

An earlier headless manual detour on 2026-11-22 served all three requests with a recorded depot position error of 0.0489 m ([original README record](https://github.com/PeterxVarga/var_e9t_warehouse/blob/0233adb3234e5630f809858bd4a6a1e32b78127e/README.md#results)). The following table covers the subsequent qualification.

| Experiment | Recorded result | Evidence |
| --- | --- | --- |
| Legacy manual integration (December 8) | 2/2 scenarios passed, 4.76 cm depot error in detour | [Manual result](final-validation.md) |
| Autonomous headless scenarios (December 8) | 5/5 demonstrated across the final motion-logic revisions | [Per-scenario evidence and revision scope](autonomous-obstacles.md#qualification-on-2026-12-08) |
| Static obstacle detour (December 8) | 20,022 physical samples, zero sampled collisions, 4.86 cm depot error | [Final results](autonomy-final-results.json) |
| Graphical mid-edge recovery (December 8) | 14,598 samples, zero sampled collisions, 4.82 cm depot error; clean launch and recorder exit | [Final results](autonomy-final-results.json) |
| One-command mid-edge reproduction (December 9) | 4 packages built, 13,567 samples, zero sampled collisions, 4.86 cm depot error, exit 0 | [Source fingerprints and result](one-command-validation-20261209.json) |

The static detour and recorded graphical run used commit `0da5e09`. Earlier parallel VPS trials stopped on the freshness guard; the precise timing cause was not isolated. The isolated retry passed without relaxing the guard. RViz displays the accepted plan, not a measured trajectory, with actual scan returns.

[Autonomous demo (81 s)](videos/warehouse-autonomous-demo.mp4) · [Original qualification attempts](autonomy-validation-20261208.json).

## Hosted continuous integration

The workflow runs automatically on pushes to main and pull requests. The default smoke suite builds the project, executes the regression tests and validates three physical fail-closed scenarios (unreachable route, scan loss during travel, scan loss during active recovery). Select full_simulation when manually dispatching the workflow to run all six autonomous scenarios. See the [workflow definition](../.github/workflows/ros2-validation.yml).

The [December 9 GitHub Actions run](https://github.com/PeterxVarga/var_e9t_warehouse/actions/runs/48288953524) completed all four package builds and 987 regression tests (458 planning, 529 control, zero failures, errors or skips). Both physical smoke cases passed: unreachable-route hold and scan-loss hold. The downloaded XML and JSON reports were independently checked; [the retained result](ci-validation-20261209.json) records the source tree, image ID, report checksums and physical outcomes. Downloadable raw workflow artifacts are retained for 30 days.

[Current CI runs](https://github.com/PeterxVarga/var_e9t_warehouse/actions/workflows/ros2-validation.yml) · [Run instructions](usage.md#run-the-regression-suite).

## Recovery-fault correction (December 9)

A targeted ROS callback test and physical simulation reproduced unintended recovery motion after LiDAR loss. The corrected shared control tick preserves terminal states. On the fixed candidate, the full 988-test regression suite and all three physical fail-closed checks passed in an isolated VPS container. The recovery-loss experiment observed zero nonzero commands after fault and scan restoration, versus 126 in the original full command log (same 0.1 simulation-second offset). See [before/after measurements](recovery-fault-validation-20261209.json). The earlier successful completion scenarios and graphical recording remain evidence of their respective source revisions, not a new complete six-case run.

## Full six-scenario hosted qualification (December 9)

The [complete GitHub Actions run](https://github.com/PeterxVarga/var_e9t_warehouse/actions/runs/48295426348) qualified commit ad1a3d352fc6557e5875b9fe3b2ad2fb0ddc2031: all four packages built, 988 regression tests passed (458 planning and 530 control), and all six physical cases passed with clean launch and runner exits. The downloaded XML, per-case JSON and recovery command log were checked independently.

| Case | Physical pose samples | Verified rest (simulation s) | Depot error |
| --- | ---: | ---: | ---: |
| Normal | 2,451 | 5.012 | 4.87 cm |
| Static detour | 17,283 | 5.008 | 4.89 cm |
| Unreachable | 442 | 5.010 | N/A (hold) |
| Mid-edge recovery | 10,749 | 5.001 | 4.90 cm |
| Scan loss | 445 | 5.011 | N/A (fault) |
| Recovery scan loss | 1,858 | 5.008 | N/A (fault) |

Across 33,228 physical samples there were no sampled collisions with static obstacles or injected fixtures. After the recovery-loss fault and scan restoration, no new nonzero motion commands were observed. The complete [retained qualification record](full-ci-validation-20261209.json) includes the exact source tree, image ID, per-scenario results and report/log checksums. Original raw artifacts are downloadable until their retention expires (2027-01-08).

## Limits

The project uses a known map, ideal simulated IMU and simulated pickup service. The LiDAR mode is restricted to low-speed planar obstacle handling. A sampled clearance check does not prove continuous collision freedom or hardware safety. An unreachable mission or missing valid sensor data is expected to stop the robot, not to complete the mission.

[Historical engineering records](history.md).
