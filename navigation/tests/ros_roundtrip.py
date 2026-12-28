"""WSL ROS test with temporary synthetic data, no ROS graph or real hardware."""

import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import rosbag2_py as bag
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from navigation.diagnostics import TOPICS, inspect
from navigation.tests.test_offline import sample


class BagTest(unittest.TestCase):
    def test_upstream_odom_callback(self):
        from unittest.mock import Mock

        from builtin_interfaces.msg import Time
        from robot_odom.imu_extractor import ImuExtractor
        from unitree_go.msg import SportModeState

        owner = Mock()
        owner.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=91)
        state = SportModeState()
        state.stamp.sec = 90
        state.velocity[0] = 0.25
        state.imu_state.quaternion[0] = 1.0
        ImuExtractor.sportmode_callback(owner, state)
        odom = owner.odom_publisher.publish.call_args.args[0]
        imu = owner.imu_publisher.publish.call_args.args[0]
        self.assertEqual(odom.twist.twist.linear.x, 0.25)
        self.assertEqual(imu.orientation.w, 1.0)
        self.assertEqual(odom.header.frame_id, "imu_link")
        self.assertEqual(odom.header.stamp.sec, 91)
        self.assertNotEqual(odom.header.stamp.sec, state.stamp.sec)
        self.assertEqual(odom.child_frame_id, "")

    def test_livox_schema(self):
        try:
            from livox_ros_driver2.msg import CustomMsg, CustomPoint
        except ImportError:
            self.skipTest("source the offline interface build to verify Livox schema")
        self.assertEqual(CustomMsg.get_fields_and_field_types()["timebase"], "uint64")
        self.assertEqual(CustomPoint.get_fields_and_field_types()["offset_time"], "uint32")

    def test_mock(self):
        with TemporaryDirectory() as folder:
            path = str(Path(folder) / "mock")
            writer = bag.SequentialWriter()
            writer.open(
                bag.StorageOptions(uri=path, storage_id="mcap"), bag.ConverterOptions("", "")
            )
            data = sample().messages(monotonic_to_ros_ns=1000000000)
            data["/ignored_fixture"] = String(data="excluded")
            data["/livox/imu"] = Imu()
            data["/robot_odom"] = String(data="wrong type")
            for i, (topic, msg) in enumerate(data.items()):
                kind = "std_msgs/msg/String" if isinstance(msg, String) else TOPICS[topic]
                opts = {"name": topic, "type": kind, "serialization_format": "cdr"}
                try:
                    meta = bag.TopicMetadata(id=i, **opts)
                except TypeError:
                    meta = bag.TopicMetadata(**opts)
                writer.create_topic(meta)
                writer.write(topic, serialize_message(msg), 11005000000)
            imu = data["/livox/imu"]
            imu.header.frame_id = "mock_imu"
            imu.header.stamp.sec = 12
            writer.write("/livox/imu", serialize_message(imu), 12000000000)
            del writer
            r = inspect(path, "mock", shared_clock=True, stationary=True)
            self.assertEqual(r["excluded_count"], 1)
            self.assertFalse(r["enable_wheel_odom"])
            self.assertEqual(r["max_arrival_pair_skew_ms"], 2.0)
            topics = r["topics"]
            self.assertEqual(topics["/robot_odom"]["error"], "wrong_type")
            self.assertEqual(topics["/livox/lidar"]["error"], "missing")
            self.assertEqual(topics["/livox/imu"]["counts"]["bad_stamp"], 1)
            depth = topics["/camera/aligned_depth_to_color/image_raw"]
            self.assertEqual(depth["valid_depth_ratio"], 1.0)
            self.assertEqual(depth["max_record_lag_ms"], 3.0)
            self.assertEqual(topics["/camera/color/camera_info"]["profile"]["k"][0], 10.0)
            self.assertEqual(topics["/camera/color/image_raw"]["profile"]["encoding"], "bgr8")
