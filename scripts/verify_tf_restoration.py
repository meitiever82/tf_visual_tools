#!/usr/bin/env python3
"""Read-only snapshot or comparison of a publisher's effective parameters and TF."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import rclpy
from rcl_interfaces.srv import GetParameters, ListParameters
from rclpy.parameter import Parameter
import tf2_ros
from rcl_interfaces.msg import Parameter as ParameterMsg
import yaml


def dump(node):
    rclpy.init()
    client_node = rclpy.create_node('calibration_parameter_snapshot')
    try:
        client = client_node.create_client(GetParameters, node + '/get_parameters')
        if not client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('Original parameter service is not available: ' + node)
        # Use the same DDS participant for listing and reading. Starting a
        # separate ros2 CLI participant can fail graph discovery on this host.
        list_client = client_node.create_client(ListParameters, node + '/list_parameters')
        if not list_client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError('Parameter list service is not available: ' + node)
        list_future = list_client.call_async(ListParameters.Request())
        deadline = time.monotonic() + 5.0
        while not list_future.done() and time.monotonic() < deadline:
            rclpy.spin_once(client_node, timeout_sec=0.1)
        if not list_future.done() or list_future.result() is None:
            raise RuntimeError('Parameter list request timed out: ' + node)
        names = list(list_future.result().result.names)
        if not names:
            raise RuntimeError('No parameters reported by ' + node)
        future = client.call_async(GetParameters.Request(names=names))
        deadline = time.monotonic() + 5.0
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(client_node, timeout_sec=0.1)
        if not future.done() or future.result() is None:
            raise RuntimeError('Parameter request timed out: ' + node)
        values = {}
        for name, value in zip(names, future.result().values):
            message = ParameterMsg(name=name, value=value)
            values[name] = Parameter.from_parameter_msg(message).value
        return {node: {'ros__parameters': values}}
    finally:
        client_node.destroy_node()
        rclpy.shutdown()


def snapshot(node):
    rclpy.init()
    node_handle = rclpy.create_node('calibration_tf_snapshot')
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer, node_handle)
    transforms = {}
    try:
        for child in ('top_lidar_frame', 'left_lidar_frame', 'right_lidar_frame'):
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline:
                rclpy.spin_once(node_handle, timeout_sec=0.1)
                try:
                    tf = buffer.lookup_transform('base_link', child, rclpy.time.Time())
                    break
                except tf2_ros.TransformException:
                    continue
            else:
                raise RuntimeError(f'Cannot read base_link -> {child}')
            t, q = tf.transform.translation, tf.transform.rotation
            transforms[child] = {'translation': [t.x, t.y, t.z], 'quaternion': [q.x, q.y, q.z, q.w]}
    finally:
        listener.unregister()
        node_handle.destroy_node()
        rclpy.shutdown()
    return {'parameters': dump(node), 'transforms': transforms}


def equivalent(actual, expected):
    # Isolated remapping changes the node name and generated QoS override keys.
    # Restore compares canonical topic names, irrespective of this node's name.
    def canonical(parameters):
        node_parameters = next(iter(parameters.values()))['ros__parameters'].copy()
        for original, isolated in [('tf', 'tf_original'), ('tf_static', 'tf_static_original')]:
            prefix = 'qos_overrides./' + isolated + '.'
            for key in list(node_parameters):
                if key.startswith(prefix):
                    node_parameters['qos_overrides./' + original + '.' + key[len(prefix):]] = node_parameters.pop(key)
        return node_parameters
    differences = {'parameters': canonical(actual['parameters']) != canonical(expected['parameters'])}
    for child in expected['transforms']:
        differences[child] = not (
            np.allclose(actual['transforms'][child]['translation'],
                        expected['transforms'][child]['translation'], atol=1e-9, rtol=0) and
            # q and -q represent the same rotation; compare absolute dot products.
            abs(abs(np.dot(actual['transforms'][child]['quaternion'],
                           expected['transforms'][child]['quaternion'])) - 1.0) <= 1e-6)
    return differences


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--snapshot', type=Path)
    parser.add_argument('--verify', type=Path)
    parser.add_argument('--node', default='/perception/preprocess/static_tf_publisher')
    parser.add_argument('--compare-node', help='Snapshot this node in memory and compare with --verify')
    args = parser.parse_args()
    if bool(args.snapshot) == bool(args.verify):
        parser.error('select exactly one of --snapshot and --verify')
    if args.snapshot:
        args.snapshot.write_text(yaml.safe_dump(snapshot(args.node), sort_keys=False))
        print(args.snapshot)
        return
    expected = yaml.safe_load(args.verify.read_text())
    if args.compare_node:
        actual = json.loads(json.dumps(snapshot(args.compare_node)))
        report_differences(actual, expected)
        return
    actual = None
    for attempt in range(10):
        try:
            actual = json.loads(json.dumps(snapshot(args.node)))
            break
        except (RuntimeError, subprocess.SubprocessError):
            if attempt == 9:
                raise
            time.sleep(0.5)
    report_differences(actual, expected)


def report_differences(actual, expected):
    differences = equivalent(actual, expected)
    if any(differences.values()):
        for group in ('parameters', *expected['transforms']):
            if differences[group]:
                print(f'Restored {group} differ:', file=sys.stderr)
                print('EXPECTED:', json.dumps(expected.get(group, expected['transforms'].get(group)), indent=2), file=sys.stderr)
                print('ACTUAL:', json.dumps(actual.get(group, actual['transforms'].get(group)), indent=2), file=sys.stderr)
        raise RuntimeError('Restored publisher parameters/TF differ from baseline')
    print('Verified restored effective parameters and all three original LiDAR TF values.')


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, subprocess.SubprocessError, KeyError, TypeError, ValueError, yaml.YAMLError) as exc:
        sys.exit(f'ERROR: {exc}')
