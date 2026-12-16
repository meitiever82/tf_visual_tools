#!/usr/bin/env python3
"""
Publish the whole Airy static TF tree from one node, like the vehicle publisher.

Author: Steve GUO.
"""

import math

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from tf2_msgs.msg import TFMessage

# name: (parent, child, default 'x y z roll pitch yaw' or 'x y z qx qy qz qw')
EDGES = {
    'map_to_odom': ('map', 'odom', '0 0 0 0 0 0'),
    'odom_to_base': ('odom', 'base_link', '0 0 0 0 0 0'),
    'base_to_imu': ('base_link', 'imu_link', '0.0 0.0 0.0 3.1415 0.0 -1.5708'),
    'imu_to_lidar': ('imu_link', 'rslidar',
                     '0.004250 0.004180 -0.004460 0.709757 -0.704427 0.004992 -0.001454'),
}


def quaternion_from_rpy(roll, pitch, yaw):
    """Match tf2::Quaternion::setRPY."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def make_transform(node, parent, child, text):
    values = [float(value) for value in text.split()]
    if len(values) == 6:
        quaternion = quaternion_from_rpy(*values[3:])
    elif len(values) == 7:
        quaternion = values[3:]
    else:
        raise ValueError(f'{parent}->{child}: expected 6 or 7 numbers, got {text!r}')
    norm = math.sqrt(sum(value * value for value in quaternion))
    message = TransformStamped()
    message.header.stamp = node.get_clock().now().to_msg()
    message.header.frame_id = parent
    message.child_frame_id = child
    translation = message.transform.translation
    translation.x, translation.y, translation.z = values[:3]
    rotation = message.transform.rotation
    rotation.x, rotation.y, rotation.z, rotation.w = (value / norm for value in quaternion)
    return message


def main():
    rclpy.init()
    node = rclpy.create_node('airy_static_tf_publisher')
    # tf2_ros hard-codes /tf_static, but the calibration proxy has to receive
    # this tree on /tf_static_original, so the topic is a parameter.
    topic = node.declare_parameter('tf_static_topic', '/tf_static').value
    publisher = node.create_publisher(
        TFMessage, topic,
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                   history=HistoryPolicy.KEEP_LAST))
    transforms = []
    for name, (parent, child, default) in EDGES.items():
        text = node.declare_parameter(name, default).value
        transforms.append(make_transform(node, parent, child, text))
        node.get_logger().info(f'{parent} -> {child}: {text}')
    publisher.publish(TFMessage(transforms=transforms))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
