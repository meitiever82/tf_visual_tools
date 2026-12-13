#!/usr/bin/env python3
"""Read-only snapshot of complete dynamic/static TF trees and node parameters."""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import rclpy
from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.srv import GetParameters, ListParameters
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from tf2_msgs.msg import TFMessage
import yaml


def dump(node):
    rclpy.init()
    client_node = rclpy.create_node('calibration_parameter_snapshot')
    try:
        client = client_node.create_client(GetParameters, node + '/get_parameters')
        list_client = client_node.create_client(ListParameters, node + '/list_parameters')
        if (not client.wait_for_service(timeout_sec=5.0) or
                not list_client.wait_for_service(timeout_sec=5.0)):
            raise RuntimeError('Parameter services are not available: ' + node)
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
            values[name] = Parameter.from_parameter_msg(ParameterMsg(name=name, value=value)).value
        return {node: {'ros__parameters': values}}
    finally:
        client_node.destroy_node()
        rclpy.shutdown()


def snapshot(node, isolated_topics=False, expected=None, observe_seconds=5.0):
    rclpy.init()
    handle = rclpy.create_node('calibration_tf_snapshot')
    transforms = {}

    def receive(message, is_static):
        for tf in message.transforms:
            t, q = tf.transform.translation, tf.transform.rotation
            key = tf.header.frame_id + '/' + tf.child_frame_id
            if key in transforms and transforms[key]['is_static'] != is_static:
                raise RuntimeError('Same TF edge is both static and dynamic: ' + key)
            transforms[key] = {
                'parent': tf.header.frame_id, 'child': tf.child_frame_id,
                'is_static': is_static, 'translation': [t.x, t.y, t.z],
                'quaternion': [q.x, q.y, q.z, q.w],
            }

    suffix = '_original' if isolated_topics else ''
    dynamic = handle.create_subscription(
        TFMessage, '/tf' + suffix, lambda msg: receive(msg, False), 100)
    static_qos = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    static = handle.create_subscription(
        TFMessage, '/tf_static' + suffix, lambda msg: receive(msg, True), static_qos)
    # A baseline observes the full configured window. Verification first waits
    # for every baseline edge, then collects a short settling window for extras.
    settling_deadline = None
    deadline = time.monotonic() + observe_seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(handle, timeout_sec=0.1)
        if expected and settling_deadline is None and all(
                key in transforms and transforms[key]['is_static'] == value['is_static']
                for key, value in expected.items()):
            settling_deadline = min(deadline, time.monotonic() + 0.5)
        if settling_deadline is not None and time.monotonic() >= settling_deadline:
            break
    handle.destroy_subscription(dynamic)
    handle.destroy_subscription(static)
    handle.destroy_node()
    rclpy.shutdown()
    if not transforms:
        raise RuntimeError('No dynamic or static TF received for snapshot')
    return {'parameters': dump(node), 'transforms': transforms}


def equivalent(actual, expected, compare_dynamic_values=True):
    def canonical(parameters):
        node_parameters = next(iter(parameters.values()))['ros__parameters'].copy()
        for original, isolated in [('tf', 'tf_original'), ('tf_static', 'tf_static_original')]:
            prefix = 'qos_overrides./' + isolated + '.'
            for key in list(node_parameters):
                if key.startswith(prefix):
                    renamed = 'qos_overrides./' + original + '.' + key[len(prefix):]
                    node_parameters[renamed] = node_parameters.pop(key)
        return node_parameters

    differences = {
        'parameters': canonical(actual['parameters']) != canonical(expected['parameters'])}
    actual_transforms = actual['transforms']
    expected_transforms = expected['transforms']
    if actual_transforms.keys() != expected_transforms.keys():
        differences['tree'] = True
        return differences
    for key, wanted in expected_transforms.items():
        observed = actual_transforms[key]
        # Backward compatibility with the previous child-only, static-only fixture format.
        if 'parent' not in wanted:
            differences[key] = not (
                np.allclose(observed['translation'], wanted['translation'], atol=1e-9, rtol=0) and
                abs(abs(np.dot(observed['quaternion'], wanted['quaternion'])) - 1.0) <= 1e-6)
            continue
        differences[key] = not (
            observed['parent'] == wanted['parent'] and observed['child'] == wanted['child'] and
            observed['is_static'] == wanted['is_static'] and
            (not wanted['is_static'] and not compare_dynamic_values or
             np.allclose(observed['translation'], wanted['translation'], atol=1e-9, rtol=0) and
             abs(abs(np.dot(observed['quaternion'], wanted['quaternion'])) - 1.0) <= 1e-6))
    return differences


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--snapshot', type=Path)
    parser.add_argument('--verify', type=Path)
    parser.add_argument('--node', required=True)
    parser.add_argument('--compare-node', help='Compare this node with --verify')
    parser.add_argument('--isolated-topics', action='store_true')
    parser.add_argument('--ignore-dynamic-values', action='store_true')
    parser.add_argument('--observe-seconds', type=float, default=5.0)
    args = parser.parse_args()
    if bool(args.snapshot) == bool(args.verify):
        parser.error('select exactly one of --snapshot and --verify')
    if args.snapshot:
        args.snapshot.write_text(yaml.safe_dump(snapshot(
            args.node, observe_seconds=args.observe_seconds), sort_keys=False))
        print(args.snapshot)
        return
    expected = yaml.safe_load(args.verify.read_text())
    actual = None
    differences = None
    for attempt in range(3):
        try:
            actual = json.loads(json.dumps(snapshot(
                args.compare_node or args.node, args.isolated_topics, expected['transforms'])))
            differences = equivalent(actual, expected, not args.ignore_dynamic_values)
            if not any(differences.values()):
                print('Verified effective parameters and complete dynamic/static TF tree.')
                return
        except (RuntimeError, subprocess.SubprocessError):
            if attempt == 2 and not args.compare_node:
                raise
            time.sleep(0.5)
    if actual is None or differences is None:
        raise RuntimeError('Unable to read complete TF snapshot')
    if any(differences.values()):
        print('EXPECTED:', json.dumps(expected, indent=2), file=sys.stderr)
        print('ACTUAL:', json.dumps(actual, indent=2), file=sys.stderr)
        raise RuntimeError('Restored publisher parameters or complete TF tree differ: ' +
                           ', '.join(key for key, value in differences.items() if value))
    print('Verified effective parameters and complete dynamic/static TF tree.')


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, subprocess.SubprocessError, KeyError, TypeError,
            ValueError, yaml.YAMLError) as exc:
        sys.exit(f'ERROR: {exc}')
