# Project documentation

Start with the [main README](../README.md) for the package overview, build commands, ROS interfaces and results.

## Using the project

- [One-command autonomous validation](autonomous-obstacles.md#one-command-validation): reproduce the physical obstacle experiment without a desktop session.

- [How the project works](system.md): algorithms, actual routes, source files, ROS communication and limits.
- [Autonomous obstacle mode](autonomous-obstacles.md): LiDAR, TF, recovery, replanning, reproduction and safety limits.
- [Final autonomous results](autonomy-final-results.json): isolated detour and recorded graphical recovery.
- [Autonomous demo (MP4)](videos/warehouse-autonomous-demo.mp4) and [manual demo (MP4)](videos/warehouse-demo.mp4).

- [Integrated warehouse demo](integrated-warehouse-demo.md): launch arguments, ROS service calls and validation.
- [Graphical demo walkthrough](warehouse-demo-video-walkthrough.md): Gazebo, RViz and the interactive operator helper.
- [Ordering comparison](ordering-comparison.md): fixed examples, 100 generated missions and benchmark reproduction.
- [Mission closures](mission-closures.md): replanning API and service behavior.

## Historical experiments and reproducibility

The following notes preserve the original development experiments, including earlier configurations and failed trials. For current usage, follow the README and integrated demo and autonomous obstacle mode above rather than historical commands.

- [Earlier detailed technical reference](warehouse-technical-reference.md) (pre-LiDAR development reference)
- [Odometry diagnostics](odometry-diagnostics.md)
- [Route following](route-following-validation.md)
- [IMU odometry integration](imu-odometry-integration.md)
- [Mission execution](mission-execution-validation.md)
- [Mission pause](mission-pause-validation.md)
- [Mission resume](mission-resume-validation.md)
- [Closure validation](mission-closures-validation.md)
- [Estimator shutdown](imu-estimator-shutdown.md)
- [Earlier manual validation](final-validation.md)
- [Autonomy qualification attempts](autonomy-validation-20261208.json), including failed trials

The JSON result files beside these notes contain recorded measurements from the corresponding experiments. They are retained for reproducibility.
