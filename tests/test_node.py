"""Exercise the calibration timer with ROS messages and a real executor."""
import time
import unittest
from importlib.util import find_spec

if find_spec("rclpy") is not None:
    import rclpy
    from sensor_msgs.msg import Imu
    from std_srvs.srv import Trigger

    from imu_calib.node import ImuCalibrationNode


@unittest.skipUnless(find_spec("rclpy"), "requires ROS 2")
class CalibrationTimeoutTest(unittest.TestCase):
    def setUp(self):
        rclpy.init(args=[
            "--ros-args", "-p", "sample_count:=3",
            "-p", "calibration_timeout_s:=0.2", "-p", "use_sim_time:=true",
        ])
        self.addCleanup(rclpy.shutdown)
        self.node = ImuCalibrationNode()
        self.addCleanup(self.node.destroy_node)
        self.sample = Imu()
        self.sample.linear_acceleration.z = 9.80665

    def test_silence_discards_partial_window_and_collection_resumes(self):
        self.node._on_imu(self.sample)
        deadline = time.monotonic() + 3
        while self.node.estimator.sample_count and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.assertEqual(self.node.estimator.sample_count, 0)
        self.assertTrue(self.node._timeout.is_canceled())

        self.node._on_imu(self.sample)
        self.assertFalse(self.node._timeout.is_canceled())
        self.node._on_imu(self.sample)
        self.assertIsNone(self.node.result)
        self.node._on_imu(self.sample)
        self.assertEqual(self.node.result.sample_count, 3)
        self.assertTrue(self.node._timeout.is_canceled())

        self.node._on_start_calibration(Trigger.Request(), Trigger.Response())
        self.assertFalse(self.node._timeout.is_canceled())
        self.assertIsNone(self.node.result)
        self.assertEqual(self.node.estimator.sample_count, 0)

    def test_resumed_sample_before_timer_callback_starts_a_new_window(self):
        self.node._on_imu(self.sample)
        time.sleep(0.25)  # Leave the expired timer pending without spinning.
        self.node._on_imu(self.sample)
        self.assertEqual(self.node.estimator.sample_count, 1)
