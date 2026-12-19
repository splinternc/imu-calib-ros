"""Launch the stationary IMU calibration node."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    imu_topic = LaunchConfiguration("imu_topic")
    output_topic = LaunchConfiguration("output_topic")
    sample_count = LaunchConfiguration("sample_count")
    calibration_timeout_s = ParameterValue(
        LaunchConfiguration("calibration_timeout_s"), value_type=float
    )
    gravity_tolerance = LaunchConfiguration("gravity_tolerance")

    return LaunchDescription(
        [
            DeclareLaunchArgument("imu_topic", default_value="/imu/data_raw"),
            DeclareLaunchArgument(
                "output_topic", default_value="/imu/data_calibrated"
            ),
            DeclareLaunchArgument("sample_count", default_value="400"),
            DeclareLaunchArgument("calibration_timeout_s", default_value="5.0"),
            DeclareLaunchArgument("gravity_tolerance", default_value="0.15"),
            Node(
                package="imu_calib_ros",
                executable="imu_calibration_node",
                name="imu_calibration",
                output="screen",
                parameters=[
                    {
                        "imu_topic": imu_topic,
                        "output_topic": output_topic,
                        "sample_count": sample_count,
                        "calibration_timeout_s": calibration_timeout_s,
                        "gravity_tolerance": gravity_tolerance,
                    }
                ],
            ),
        ]
    )
