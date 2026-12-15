#!/usr/bin/env python3
"""Publish the whole Airy dynamic TF tree from one node at a fixed rate."""
import math

from geometry_msgs.msg import TransformStamped
import rclpy
from rclpy.executors import ExternalShutdownException
from tf2_msgs.msg import TFMessage

# name: (parent, child, 'x y z roll pitch yaw' or 'x y z qx qy qz qw')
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


def make_transform(parent, child, text):
    values = [float(value) for value in text.split()]
    if len(values) == 6:
        quaternion = quaternion_from_rpy(*values[3:])
    elif len(values) == 7:
        quaternion = values[3:]
    else:
        raise ValueError(f'{parent}->{child}: expected 6 or 7 numbers, got {text!r}')
    norm = math.sqrt(sum(value * value for value in quaternion))
    message = TransformStamped()
    message.header.frame_id = parent
    message.child_frame_id = child
    translation = message.transform.translation
    translation.x, translation.y, translation.z = values[:3]
    rotation = message.transform.rotation
    rotation.x, rotation.y, rotation.z, rotation.w = (value / norm for value in quaternion)
    return message


def main():
    rclpy.init()
    node = rclpy.create_node('airy_dynamic_tf_publisher')
    # tf2_ros.TransformBroadcaster hard-codes /tf, but the calibration proxy has
    # to receive this tree on /tf_original, so the topic is a parameter.
    topic = node.declare_parameter('tf_topic', '/tf').value
    period = node.declare_parameter('period', 0.02).value
    publisher = node.create_publisher(TFMessage, topic, 100)
    transforms = []
    for name, (parent, child, default) in EDGES.items():
        text = node.declare_parameter(name, default).value
        transforms.append(make_transform(parent, child, text))
        node.get_logger().info(f'{parent} -> {child}: {text}')

    def publish():
        stamp = node.get_clock().now().to_msg()
        for transform in transforms:
            transform.header.stamp = stamp
        publisher.publish(TFMessage(transforms=transforms))

    node.create_timer(period, publish)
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
