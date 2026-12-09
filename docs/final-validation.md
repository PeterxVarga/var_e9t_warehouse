# Final validation – 2026-12-08

Source: `32c7cabeb03dae9da30437247b67060404a5a856` (main before the video/documentation update).

## Headless integration – Fedora / ROS 2 Humble / Gazebo Fortress

- Build: 4 packages completed.
- `colcon test`: 973 tests, 0 errors, 0 failures, 0 skipped.
- `scripts/validate_warehouse_demo.py`: detour and unreachable cases passed.
- Detour: all three request IDs completed, 18 m replacement plan, depot error 0.047597 m, 5.011 s observed final rest, no collisions in sampled poses.
- Unreachable: the replacement route was rejected; the robot remained paused with zero commands and unchanged accepted markers.
- Both headless launches exited with code 0.

## Separate graphical recording – VPS

The same source was built in an isolated Humble container with a virtual X display. The demo helper observed the first pickup, pause, scripted operator input `r0c0 r1c0`, accepted detour and completion of all three requests, including return to the depot. The video contains actual captured frames with labeled speed changes; RViz visualizes plans, not traveled trajectories. The GIF shows an excerpt of the accepted detour.

The recording completed before shutdown. Closing a modified RViz display layout opened an unsaved-changes dialog and the cleanup step timed out; clean GUI shutdown was not verified. The independent physical checks above are from the headless run, not the recording.

[MP4 demo](videos/warehouse-demo.mp4) · [GIF preview](images/warehouse-demo.gif)
