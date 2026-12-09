# Historical experiments and engineering reference

These records document earlier development stages, including unsuccessful trials and configurations that have since been superseded. They are retained at their original paths for reproducibility and existing links. For current instructions use the [usage guide](usage.md); for current validation see the [evidence index](validation.md).

## Technical history

| Record | Scope |
| --- | --- |
| [Detailed technical reference](warehouse-technical-reference.md) | Earlier implementation examples and development measurements (pre-LiDAR) |
| [Route following](route-following-validation.md) | Pre-calibration physical error and original results |
| [Wheel odometry diagnostics](odometry-diagnostics.md) | Calibration, independent physical pose checks and repeat trials |
| [IMU integration](imu-odometry-integration.md) | Earlier estimator integration experiments |
| [Estimator shutdown](imu-estimator-shutdown.md) | Repeated-interrupt reproduction and cleanup validation |
| [Mission execution](mission-execution-validation.md) | Earlier FIFO execution qualification |
| [Mission pause](mission-pause-validation.md) | Checkpoint, rest and fault behavior |
| [Mission resume](mission-resume-validation.md) | Resume service contract and original validation |
| [Closure validation](mission-closures-validation.md) | Earlier logical closure trials |
| [Manual demonstration validation](final-validation.md) | December 8 legacy source and recording evidence |
| [Autonomy qualification attempts](autonomy-validation-20261208.json) | Earlier and stricter revisions, including failed concurrent trials |

## Stored numerical evidence

- [Odometry diagnostics](odometry-diagnostics-results.json)
- [Route following](route-following-validation-results.json)
- [IMU integration](imu-odometry-integration-results.json)
- [Mission execution](mission-execution-results.json)

The accompanying documents explain the scope and provenance of these records. A successful older experiment is not a new test of the latest commit.
