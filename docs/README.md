# Project documentation

Start with the [main README](../README.md) for the package overview, build commands, ROS interfaces and results.

## Using the project

- [How the project works](system.md): algorithms, actual routes, source files, ROS communication and limits.

- [Integrated warehouse demo](integrated-warehouse-demo.md): launch arguments, ROS service calls and validation.
- [Graphical demo walkthrough](warehouse-demo-video-walkthrough.md): Gazebo, RViz and the interactive operator helper.
- [Ordering comparison](ordering-comparison.md): fixed examples, 100 generated missions and benchmark reproduction.
- [Mission closures](mission-closures.md): replanning API and service behavior.

## Development and experiments

The following notes preserve the original development experiments, including earlier configurations and failed trials. For current usage, follow the README and integrated demo above rather than historical commands.

- [Detailed technical reference](warehouse-technical-reference.md)
- [Odometry diagnostics](odometry-diagnostics.md)
- [Route following](route-following-validation.md)
- [IMU odometry integration](imu-odometry-integration.md)
- [Mission execution](mission-execution-validation.md)
- [Mission pause](mission-pause-validation.md)
- [Mission resume](mission-resume-validation.md)
- [Closure validation](mission-closures-validation.md)
- [Estimator shutdown](imu-estimator-shutdown.md)

The JSON result files beside these notes contain recorded measurements from the corresponding experiments. They are retained for reproducibility.
