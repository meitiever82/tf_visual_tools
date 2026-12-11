"""Isolated ROS_DOMAIN_ID integration test for the TF calibration proxy."""
import os
import signal
import subprocess
import time
import unittest
from ament_index_python.packages import get_package_prefix

import rclpy
from geometry_msgs.msg import TransformStamped
from tf2_msgs.msg import TFMessage
import tf2_ros


class CalibrationProxyTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('calibration_proxy_test')
        cls.buffer = tf2_ros.Buffer()
        cls.listener = tf2_ros.TransformListener(cls.buffer, cls.node)
        control_qos = rclpy.qos.QoSProfile(depth=1, durability=rclpy.qos.DurabilityPolicy.TRANSIENT_LOCAL)
        cls.legacy_create_pub = cls.node.create_publisher(TransformStamped, '/rviz_tf_create', 10)
        cls.legacy_enable_pub = cls.node.create_publisher(TransformStamped, '/rviz_tf_enable', 10)
        cls.create_pub = cls.node.create_publisher(TransformStamped, '/rviz_tf_calibration_create', control_qos)
        cls.update_pub = cls.node.create_publisher(TransformStamped, '/rviz_tf_calibration_update', control_qos)
        cls.enable_pub = cls.node.create_publisher(TransformStamped, '/rviz_tf_calibration_enable', control_qos)
        cls.remove_pub = cls.node.create_publisher(TransformStamped, '/rviz_tf_calibration_remove', control_qos)
        cls.original_dynamic_pub = cls.node.create_publisher(TFMessage, '/tf_original', 10)
        env = os.environ.copy()
        cls.original = subprocess.Popen(
            [get_package_prefix('tf2_ros') + '/lib/tf2_ros/static_transform_publisher',
             '--x', '1.0', '--y', '2.0', '--z', '3.0',
             '--roll', '0.0', '--pitch', '0.0', '--yaw', '0.0',
             '--frame-id', 'base_link', '--child-frame-id', 'lidar',
             '--ros-args', '-r', '/tf:=/tf_original',
             '-r', '/tf_static:=/tf_static_original'], env=env)
        cls.proxy = subprocess.Popen(
            [get_package_prefix('tf_visual_tools') + '/lib/tf_visual_tools/tf_publisher_node', '--ros-args',
             '-r', '__node:=tf_calibration_proxy_test',
             '-p', 'manage_existing_tf:=true', '-p', 'managed_children:=[lidar]'], env=env)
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

    def wait_tf(self):
        end = time.monotonic() + 5
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            try:
                return self.buffer.lookup_transform('base_link', 'lidar', rclpy.time.Time())
            except tf2_ros.TransformException:
                pass
        self.fail('TF was not available')

    def test_original_then_override(self):
        before = self.wait_tf()
        self.assertAlmostEqual(before.transform.translation.x, 1.0, places=5)
        created = TransformStamped()
        created.header.frame_id = 'base_link'
        created.child_frame_id = 'lidar'
        created.transform.translation.x = 100.0
        created.transform.rotation.w = 1.0
        for _ in range(10):
            self.create_pub.publish(created)
            self.legacy_create_pub.publish(created)
            self.legacy_enable_pub.publish(created)
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.assertAlmostEqual(self.wait_tf().transform.translation.x, 1.0, places=5)
        created.transform.translation.x = 101.0
        for _ in range(5):
            self.update_pub.publish(created)
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.assertAlmostEqual(self.wait_tf().transform.translation.x, 1.0, places=5)
        end = time.monotonic() + 5
        while time.monotonic() < end:
            self.enable_pub.publish(before)
            before.transform.translation.x = 1.25
            rclpy.spin_once(self.node, timeout_sec=0.1)
            try:
                changed = self.buffer.lookup_transform('base_link', 'lidar', rclpy.time.Time())
                if abs(changed.transform.translation.x - 1.25) < 1e-5:
                    break
            except tf2_ros.TransformException:
                pass
        else:
            self.fail('Override was not created')
        changed.transform.translation.y = 2.5
        end = time.monotonic() + 5
        while time.monotonic() < end:
            self.update_pub.publish(changed)
            updated = self.wait_tf()
            if abs(updated.transform.translation.y - 2.5) < 1e-5:
                break
        else:
            self.fail('Override was not updated')
        self.assertAlmostEqual(updated.transform.translation.x, 1.25, places=5)
        self.assertAlmostEqual(updated.transform.translation.y, 2.5, places=5)
        end = time.monotonic() + 5
        while time.monotonic() < end:
            self.remove_pub.publish(updated)
            restored = self.wait_tf()
            if abs(restored.transform.translation.x - 1.0) < 1e-5:
                self.assertAlmostEqual(restored.transform.translation.y, 2.0, places=5)
                updated.transform.translation.x = 500.0
                self.update_pub.publish(updated)
                time.sleep(0.3)
                self.assertAlmostEqual(self.wait_tf().transform.translation.x, 1.0, places=5)
                return
            time.sleep(0.1)
        self.fail('Removing the override did not restore the original TF')

    def test_dynamic_forwarding(self):
        message = TFMessage()
        dynamic = TransformStamped()
        dynamic.header.stamp = self.node.get_clock().now().to_msg()
        dynamic.header.frame_id = 'world'
        dynamic.child_frame_id = 'base_link'
        dynamic.transform.translation.x = 12.0
        dynamic.transform.rotation.w = 1.0
        message.transforms = [dynamic]
        end = time.monotonic() + 5
        while time.monotonic() < end:
            self.original_dynamic_pub.publish(message)
            rclpy.spin_once(self.node, timeout_sec=0.1)
            try:
                actual = self.buffer.lookup_transform('world', 'base_link', rclpy.time.Time())
                if abs(actual.transform.translation.x - 12.0) < 1e-6:
                    return
            except tf2_ros.TransformException:
                pass
        self.fail('Dynamic original TF was not forwarded')


if __name__ == '__main__':
    unittest.main()
