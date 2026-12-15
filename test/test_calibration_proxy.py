"""Isolated ROS_DOMAIN_ID integration test for the generic TF proxy."""
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import unittest
from ament_index_python.packages import get_package_prefix

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_msgs.msg import TFMessage
from tf_visual_tools.srv import Snapshot
import tf2_ros


class CalibrationProxyTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if int(os.environ.get('ROS_DOMAIN_ID', '0')) == 0:
            raise RuntimeError('Use an isolated nonzero ROS domain')
        rclpy.init()
        cls.node = rclpy.create_node('calibration_proxy_test')
        cls.buffer = tf2_ros.Buffer()
        cls.listener = tf2_ros.TransformListener(cls.buffer, cls.node)
        control_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        cls.create_pub = cls.node.create_publisher(
            TransformStamped, '/rviz_tf_calibration_create', control_qos)
        cls.update_pub = cls.node.create_publisher(
            TransformStamped, '/rviz_tf_calibration_update', control_qos)
        cls.enable_pub = cls.node.create_publisher(
            TransformStamped, '/rviz_tf_calibration_enable', control_qos)
        cls.remove_pub = cls.node.create_publisher(
            TransformStamped, '/rviz_tf_calibration_remove', control_qos)
        cls.original_dynamic_pub = cls.node.create_publisher(TFMessage, '/tf_original', 10)
        cls.original = subprocess.Popen(
            [get_package_prefix('tf2_ros') + '/lib/tf2_ros/static_transform_publisher',
             '--x', '1.0', '--y', '2.0', '--z', '3.0', '--roll', '0.0', '--pitch', '0.0',
             '--yaw', '0.0', '--frame-id', 'base_link', '--child-frame-id', 'lidar',
             '--ros-args', '-r', '/tf:=/tf_original', '-r', '/tf_static:=/tf_static_original'])
        cls.proxy = subprocess.Popen(
            [get_package_prefix('tf_visual_tools') + '/lib/tf_visual_tools/tf_publisher_node',
             '--ros-args', '-r', '__node:=tf_calibration_proxy_test',
             '-p', 'manage_existing_tf:=true'])
        cls.directory = tempfile.TemporaryDirectory()
        time.sleep(2)

    @classmethod
    def tearDownClass(cls):
        for process in [cls.proxy, cls.original]:
            process.send_signal(signal.SIGINT)
        for process in [cls.proxy, cls.original]:
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        cls.listener.unregister()
        cls.node.destroy_node()
        rclpy.shutdown()
        cls.directory.cleanup()

    def command(self, publisher, parent, child, x):
        message = TransformStamped()
        message.header.frame_id = parent
        message.child_frame_id = child
        message.transform.translation.x = float(x)
        message.transform.rotation.w = 1.0
        for _ in range(10):
            publisher.publish(message)
            rclpy.spin_once(self.node, timeout_sec=0.05)
        return message

    def wait_x(self, parent, child, value, duration=4):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            try:
                transform = self.buffer.lookup_transform(parent, child, rclpy.time.Time())
                if abs(transform.transform.translation.x - value) < 1e-7:
                    return transform
            except tf2_ros.TransformException:
                pass
        self.fail(f'{parent}/{child} did not reach {value}')

    def dynamic(self, parent, child, x):
        message = TransformStamped()
        message.header.stamp = self.node.get_clock().now().to_msg()
        message.header.frame_id = parent
        message.child_frame_id = child
        message.transform.translation.x = float(x)
        message.transform.rotation.w = 1.0
        return message

    def publish_dynamic(self, parent, child, x, count=10):
        message = TFMessage(transforms=[self.dynamic(parent, child, x)])
        for _ in range(count):
            self.original_dynamic_pub.publish(message)
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def snapshot(self, service, path, expected=True):
        client = self.node.create_client(Snapshot, '/tf_visual_tools/' + service)
        self.assertTrue(client.wait_for_service(timeout_sec=2))
        future = client.call_async(Snapshot.Request(path=str(path)))
        end = time.monotonic() + 5
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.node.destroy_client(client)
        self.assertTrue(future.done())
        result = future.result()
        self.assertEqual(result.success, expected, result.message)
        return result

    def test_static_update_restore_and_complete_snapshot(self):
        self.wait_x('base_link', 'lidar', 1.0)
        self.publish_dynamic('world', 'base_link', 12)
        self.wait_x('world', 'base_link', 12)
        changed = self.command(self.enable_pub, 'base_link', 'lidar', 1.25)
        self.wait_x('base_link', 'lidar', 1.25)
        changed.transform.translation.y = 2.5
        self.update_pub.publish(changed)
        end = time.monotonic() + 2
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        path = Path(self.directory.name) / 'tree.tf'
        saved = self.snapshot('save_snapshot', path)
        self.assertEqual(len(saved.original), 2)
        lines = [line for line in path.read_text().splitlines()
                 if line and not line.startswith('#')]
        self.assertEqual(len(lines), 2)
        self.assertTrue(any(
            line.startswith('1 1 base_link lidar ') and float(line.split()[4]) == 1.0
            for line in lines))
        self.assertTrue(any(line.startswith('0 0 world base_link ') for line in lines))
        self.command(self.remove_pub, 'base_link', 'lidar', 0)
        self.wait_x('base_link', 'lidar', 1.0)
        loaded = self.snapshot('load_snapshot', path)
        self.assertEqual(len(loaded.original), 2)
        self.wait_x('base_link', 'lidar', 1.25)
        self.command(self.remove_pub, 'base_link', 'lidar', 0)
        self.wait_x('base_link', 'lidar', 1.0)
        incomplete = Path(self.directory.name) / 'incomplete.tf'
        incomplete.write_text(lines[0] + '\n')
        self.assertIn('exactly', self.snapshot('load_snapshot', incomplete, False).message)
        duplicate = Path(self.directory.name) / 'duplicate.tf'
        duplicate.write_text('\n'.join(lines + [lines[0]]) + '\n')
        self.assertIn('Duplicate', self.snapshot('load_snapshot', duplicate, False).message)
        # Unknown frames cannot create new proxy branches.
        self.assertFalse(self.buffer.can_transform('unknown', 'sensor', rclpy.time.Time()))
        self.command(self.remove_pub, 'base_link', 'lidar', 0)
        self.wait_x('base_link', 'lidar', 1.0)

    def test_dynamic_override_latest_restore_and_timestamp(self):
        self.publish_dynamic('world_dynamic', 'base_dynamic', 4)
        self.wait_x('world_dynamic', 'base_dynamic', 4)
        self.command(self.enable_pub, 'world_dynamic', 'base_dynamic', 5)
        changed = self.wait_x('world_dynamic', 'base_dynamic', 5)
        self.publish_dynamic('world_dynamic', 'base_dynamic', 7, count=2)
        self.wait_x('world_dynamic', 'base_dynamic', 5)
        self.command(self.remove_pub, 'world_dynamic', 'base_dynamic', 0)
        self.wait_x('world_dynamic', 'base_dynamic', 7)
        self.command(self.enable_pub, 'world_dynamic', 'base_dynamic', 6)
        current = self.node.get_clock().now().nanoseconds
        changed = self.wait_x('world_dynamic', 'base_dynamic', 6)
        stamp = changed.header.stamp.sec * 10**9 + changed.header.stamp.nanosec
        self.assertGreaterEqual(stamp, current - 10**9)
        self.command(self.remove_pub, 'world_dynamic', 'base_dynamic', 0)
        self.wait_x('world_dynamic', 'base_dynamic', 7)

    def test_static_is_not_periodically_republished(self):
        self.wait_x('base_link', 'lidar', 1.0)
        received = []
        qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        subscription = self.node.create_subscription(
            TFMessage, '/tf_static', lambda msg: received.extend(msg.transforms), qos)
        end = time.monotonic() + 1.5
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.node.destroy_subscription(subscription)
        # Late-joiner receives one retained message; there must not be a 50 Hz stream.
        self.assertLessEqual(len(received), 1)

    def test_static_override_then_restore_message_sequence(self):
        """
        Assert the published sequence, not just the eventual value.

        A transient-local subscriber is handed the latched history on discovery,
        so the retained messages must be drained before any command is sent.
        Judging by the first value seen after a command would mistake that
        history for a fresh publication and report a restore that never happened.

        Each phase also has to run until the subscription goes quiet: a command
        is published repeatedly for reliability, and its messages are still
        queued after the first callback. Clearing the list at that point would
        leak the previous phase's values into the next assertion.
        """
        self.wait_x('base_link', 'lidar', 1.0)
        received = []
        qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        subscription = self.node.create_subscription(
            TFMessage, '/tf_static',
            lambda msg: received.extend(
                item.transform.translation.x for item in msg.transforms
                if item.child_frame_id == 'lidar'), qos)

        def settle(duration=2.0, quiet=0.4):
            """Spin until nothing new arrives for `quiet` seconds."""
            end = time.monotonic() + duration
            last = time.monotonic()
            count = -1
            while time.monotonic() < end:
                rclpy.spin_once(self.node, timeout_sec=0.05)
                if len(received) != count:
                    count = len(received)
                    last = time.monotonic()
                elif time.monotonic() - last >= quiet:
                    break

        try:
            # Drain the retained history before measuring any new publication.
            settle()
            received.clear()
            self.command(self.enable_pub, 'base_link', 'lidar', 3.5)
            settle()
            self.assertTrue(received, 'override was never published on /tf_static')
            self.assertEqual(set(received), {3.5})
            received.clear()
            self.command(self.remove_pub, 'base_link', 'lidar', 0)
            settle()
            # Restore must republish the cached original, not the override value.
            self.assertTrue(received, 'removal never restored the original value')
            self.assertEqual(set(received), {1.0})
        finally:
            self.node.destroy_subscription(subscription)

    def test_legacy_topics_and_snapshot_mismatch_are_rejected(self):
        self.publish_dynamic('legacy_parent', 'legacy_child', 8)
        self.wait_x('legacy_parent', 'legacy_child', 8)
        legacy = self.node.create_publisher(TransformStamped, '/rviz_tf_enable', 10)
        self.command(legacy, 'legacy_parent', 'legacy_child', 99)
        time.sleep(0.2)
        with self.assertRaises(AssertionError):
            self.wait_x('legacy_parent', 'legacy_child', 99, duration=0.5)
        self.command(self.create_pub, 'unknown', 'sensor', 99)
        self.command(self.enable_pub, 'unknown', 'sensor', 99)
        self.assertFalse(self.buffer.can_transform('unknown', 'sensor', rclpy.time.Time()))
        path = Path(self.directory.name) / 'mismatch.tf'
        self.snapshot('save_snapshot', path)
        lines = [line for line in path.read_text().splitlines()
                 if line and not line.startswith('#')]
        static = next(line for line in lines if line.startswith('1 '))
        parts = static.split()
        parts[4] = '1.75'
        path.write_text('\n'.join([line if not line.startswith('1 ') else ' '.join(parts)
                                   for line in lines]) + '\n')
        self.assertIn('Static original', self.snapshot('load_snapshot', path, False).message)
        parts[0] = '0'
        path.write_text('\n'.join([line if not line.startswith('1 ') else ' '.join(parts)
                                   for line in lines]) + '\n')
        self.assertIn('static/dynamic type', self.snapshot('load_snapshot', path, False).message)


if __name__ == '__main__':
    unittest.main()
