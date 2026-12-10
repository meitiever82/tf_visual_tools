"""Integration test for generic, system-independent TF manipulation."""
import os
import subprocess
import time
import unittest

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
import tf2_ros


class GenericTFTest(unittest.TestCase):
    """Verify generic GUI commands on an arbitrary parent/child frame."""

    @classmethod
    def setUpClass(cls):
        """Start the generic GUI and publisher in an isolated domain."""
        domain = os.environ.get('ROS_DOMAIN_ID')
        if domain is None or domain == '0':
            raise RuntimeError('Run this test in an isolated ROS domain')
        cls.process = subprocess.Popen(
            ['ros2', 'launch', 'tf_visual_tools', 'tf_publisher.launch.py'],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        rclpy.init()
        cls.node = rclpy.create_node('generic_tf_test')
        cls.buffer = tf2_ros.Buffer()
        cls.listener = tf2_ros.TransformListener(cls.buffer, cls.node)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        cls.enable = cls.node.create_publisher(
            TransformStamped, '/rviz_tf_enable', qos)
        cls.update = cls.node.create_publisher(
            TransformStamped, '/rviz_tf_update', qos)
        cls.remove = cls.node.create_publisher(
            TransformStamped, '/rviz_tf_remove', qos)

    @classmethod
    def tearDownClass(cls):
        """Stop the generic GUI, publisher, and test listener."""
        cls.listener.unregister()
        cls.node.destroy_node()
        rclpy.shutdown()
        cls.process.terminate()
        try:
            cls.process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            cls.process.kill()
            cls.process.wait()

    def command(self, publisher, x):
        """Publish an arbitrary TF command and verify its x translation."""
        message = TransformStamped()
        message.header.frame_id = 'robot_base'
        message.child_frame_id = 'sensor_frame'
        message.transform.translation.x = x
        message.transform.rotation.w = 1.0
        end = time.monotonic() + 5
        while time.monotonic() < end:
            publisher.publish(message)
            rclpy.spin_once(self.node, timeout_sec=0.1)
            try:
                actual = self.buffer.lookup_transform(
                    'robot_base', 'sensor_frame', rclpy.time.Time())
                if abs(actual.transform.translation.x - x) < 1e-8:
                    return
            except tf2_ros.TransformException:
                pass
        self.fail(f'Generic TF did not reach x={x}')

    def test_arbitrary_frame_update(self):
        """Check enable, update, and removal without vehicle assumptions."""
        self.command(self.enable, 1.75)
        self.command(self.update, 2.5)
        received = []
        subscription = self.node.create_subscription(
            TFMessage, '/tf',
            lambda message: received.extend(
                item.child_frame_id for item in message.transforms), 10)
        message = TransformStamped()
        message.header.frame_id = 'robot_base'
        message.child_frame_id = 'sensor_frame'
        message.transform.rotation.w = 1.0
        self.remove.publish(message)
        end = time.monotonic() + 1.0
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.node.destroy_subscription(subscription)
        self.assertNotIn('sensor_frame', received)


if __name__ == '__main__':
    unittest.main()
