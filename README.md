# imu-calib-ros

A small ROS 2 (rclpy) node for stationary IMU calibration. It records a burst of
raw inertial samples while the robot is at rest, estimates accelerometer and
gyroscope bias, validates the measured gravity magnitude, and republishes
corrected `sensor_msgs/msg/Imu` messages.

Stationary bias calibration is the first step before any state estimator or
controller trusts an IMU. Doing it in node keeps the procedure repeatable and
lets you re-run it after mounting changes without external tooling.

## Frames and topics

| Direction | Topic | Type | Frame |
| --- | --- | --- | --- |
| Input | `/imu/data_raw` | `sensor_msgs/msg/Imu` | `imu_link` (header preserved) |
| Output | `/imu/data_calibrated` | `sensor_msgs/msg/Imu` | `imu_link` (header preserved) |

The node assumes the sensor frame is `imu_link`. It does not transform frames;
orientation in the incoming message is passed through unchanged. Only
`angular_velocity` and `linear_acceleration` are bias-corrected.

Service `~/start_calibration` (`std_srvs/srv/Trigger`) resets the estimator and
begins a new stationary collection window.

## Parameters

| Parameter | Default | Description |
| --- | --- | --- |
| `imu_topic` | `/imu/data_raw` | Input IMU topic |
| `output_topic` | `/imu/data_calibrated` | Calibrated IMU topic |
| `sample_count` | `400` | Samples collected per calibration run |
| `calibration_timeout_s` | `5.0` | Maximum gap in seconds between samples during calibration (positive float) |
| `gravity_tolerance` | `0.15` | Allowed deviation of mean gravity magnitude from `9.80665` m/s^2 |

If no sample arrives within this interval at startup, after a manual restart,
or during collection, the node warns once and discards the partial window.
The next sample starts a fresh window. The timeout uses a steady clock and
does not invalidate a completed calibration.

## Install

Requires ROS 2 (Humble or newer) with `rclpy`, `sensor_msgs`, and `std_srvs`.

```bash
mkdir -p ~/ros2_ws/src
cp -r imu-calib-ros ~/ros2_ws/src/
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select imu_calib_ros
source install/setup.bash
```

## Usage

```bash
ros2 launch imu_calib_ros imu_calibration.launch.py
```

Leave the robot stationary until the log reports `calibration complete`. To
re-run without restarting the node:

```bash
ros2 service call /imu_calibration/start_calibration std_srvs/srv/Trigger
```

Override the launch arguments when needed:

```bash
ros2 launch imu_calib_ros imu_calibration.launch.py \
  imu_topic:=/imu/data_raw sample_count:=800 publishing_topic:=/imu/calibrated
```

The estimator can also be used without ROS:

```python
from imu_calib.calibration import StaticBiasEstimator

est = StaticBiasEstimator()
for sample in samples:  # (ax, ay, az, gx, gy, gz)
    est.add(*sample)
result = est.result()
print(result.accel_bias, result.gyro_bias, result.gravity_magnitude)
```

## Layout

```
imu-calib-ros/
├── imu_calib/
│   ├── __init__.py
│   ├── calibration.py   # bias/covariance estimation, gravity check
│   └── node.py          # rclpy node, topics and service
├── launch/
│   └── imu_calibration.launch.py
├── package.xml
├── setup.py
└── README.md
```

## License

MIT, see [LICENSE](LICENSE).
