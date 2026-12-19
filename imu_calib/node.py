"""ROS 2 node that calibrates IMU bias while the robot is stationary."""
from __future__ import annotations

from math import isfinite

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger

from imu_calib.calibration import CalibrationResult, StaticBiasEstimator


class ImuCalibrationNode(Node):
    """Collects resting samples, estimates bias, then republishes corrected IMU data."""

    def __init__(self) -> None:
        super().__init__("imu_calibration")
        self.declare_parameter("imu_topic", "/imu/data_raw")
        self.declare_parameter("output_topic", "/imu/data_calibrated")
        self.declare_parameter("sample_count", 400)
        self.declare_parameter("calibration_timeout_s", 5.0)
        self.declare_parameter("gravity_tolerance", 0.15)

        imu_topic = self.get_parameter("imu_topic").value
        output_topic = self.get_parameter("output_topic").value
        sample_count = int(self.get_parameter("sample_count").value)
        self.gravity_tolerance = float(self.get_parameter("gravity_tolerance").value)

        self.estimator = StaticBiasEstimator(expected_samples=sample_count)
        self.result: CalibrationResult | None = None

        timeout = float(self.get_parameter("calibration_timeout_s").value)
        if not isfinite(timeout) or timeout < 1e-9:
            raise ValueError("calibration_timeout_s must be finite and at least 1 ns")
        self._timeout = self.create_timer(
            timeout, self._on_timeout, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )

        self.subscription = self.create_subscription(Imu, imu_topic, self._on_imu, 50)
        self.publisher = self.create_publisher(Imu, output_topic, 50)
        self.create_service(Trigger, "~/start_calibration", self._on_start_calibration)

        self.get_logger().info(
            f"listening on {imu_topic}, publishing calibrated data on {output_topic}"
        )

    def _on_timeout(self) -> None:
        self._timeout.cancel()
        self.get_logger().warning(
            f"IMU calibration timed out after {self.estimator.sample_count} samples, "
            "restarting collection when data resumes"
        )
        self.estimator.reset()

    def _on_start_calibration(self, request, response):
        self.result = None
        self.estimator.reset()
        self._timeout.reset()
        self.get_logger().info("calibration started; keep the IMU stationary")
        response.success = True
        response.message = (
            f"collecting {self.estimator.expected_samples} stationary samples"
        )
        return response

    def _on_imu(self, msg: Imu) -> None:
        accel = (
            msg.linear_acceleration.x,
            msg.linear_acceleration.y,
            msg.linear_acceleration.z,
        )
        gyro = (
            msg.angular_velocity.x,
            msg.angular_velocity.y,
            msg.angular_velocity.z,
        )

        if self.result is None:
            # A resumed subscription can run before an already due timer.
            if self._timeout.is_ready():
                self._on_timeout()
            completed = self.estimator.add(*accel, *gyro)
            if completed is None:
                self._timeout.reset()
                return
            self._timeout.cancel()
            self.result = completed
            self._report_result(completed)

        corrected_accel, corrected_gyro = self.estimator.apply(
            self.result, accel, gyro
        )
        out = Imu()
        out.header = msg.header
        out.orientation = msg.orientation
        out.orientation_covariance = msg.orientation_covariance
        out.linear_acceleration.x, out.linear_acceleration.y, out.linear_acceleration.z = (
            corrected_accel
        )
        out.linear_acceleration_covariance = msg.linear_acceleration_covariance
        out.angular_velocity.x, out.angular_velocity.y, out.angular_velocity.z = (
            corrected_gyro
        )
        out.angular_velocity_covariance = msg.angular_velocity_covariance
        self.publisher.publish(out)

    def _report_result(self, result: CalibrationResult) -> None:
        ab = result.accel_bias
        gb = result.gyro_bias
        self.get_logger().info(
            "calibration complete: "
            f"accel_bias=({ab[0]:+.4f}, {ab[1]:+.4f}, {ab[2]:+.4f}) "
            f"gyro_bias=({gb[0]:+.5f}, {gb[1]:+.5f}, {gb[2]:+.5f}) "
            f"gravity={result.gravity_magnitude:.4f} m/s^2"
        )
        if result.gravity_error > self.gravity_tolerance:
            self.get_logger().warning(
                f"gravity magnitude deviates by {result.gravity_error:.4f} m/s^2; "
                "check mounting and motion during calibration"
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ImuCalibrationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
