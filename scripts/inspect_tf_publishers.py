#!/usr/bin/env python3
"""Check expected formal and isolated TF publishers in this ROS domain."""
import argparse
from pathlib import Path
import sys
import time

import rclpy
import yaml


def expected_topics(path):
    if not path:
        return set()
    document = yaml.safe_load(path.read_text())
    transforms = document.get('transforms', {})
    if not transforms:
        raise ValueError('Expected TF snapshot has no transforms')
    return {('/tf_static' if item['is_static'] else '/tf') for item in transforms.values()}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--require-exclusive', action='store_true')
    parser.add_argument('--require-isolated-node', default='')
    parser.add_argument('--allow-formal-node', default='')
    parser.add_argument('--require-source', default='')
    parser.add_argument('--forwarded-only', action='store_true')
    parser.add_argument('--expected-snapshot', type=Path)
    args = parser.parse_args()
    expected = expected_topics(args.expected_snapshot)
    if (args.require_exclusive or args.forwarded_only) and not args.require_isolated_node:
        parser.error('exclusive checks require --require-isolated-node')
    if (args.require_source or args.require_isolated_node) and not expected:
        parser.error('source checks require --expected-snapshot with at least one TF')
    rclpy.init()
    node = rclpy.create_node('tf_topology_inspection')
    try:
        deadline = time.monotonic() + 10
        errors = []
        while time.monotonic() < deadline:
            graph = {}
            unknown = False
            errors = []
            for name, types in node.get_topic_names_and_types():
                if name in ('/tf', '/tf_static', '/tf_original', '/tf_static_original'):
                    if types != ['tf2_msgs/msg/TFMessage']:
                        errors.append(f'{name}: expected tf2_msgs/msg/TFMessage, got {types}')
                    publishers = node.get_publishers_info_by_topic(name)
                    graph[name] = sorted(f'{item.node_namespace.rstrip("/")}/{item.node_name}'
                                         for item in publishers)
                    unknown |= any(item.startswith('_NODE_') for item in graph[name])
            if unknown:
                errors.append('DDS has not resolved all publisher identities')
            for topic in expected:
                formal = graph.get(topic, [])
                isolated = graph.get(topic + '_original', [])
                if args.require_source and formal != [args.require_source]:
                    errors.append(f'{topic}: expected only {args.require_source}, got {formal}')
                if args.require_isolated_node and isolated != [args.require_isolated_node]:
                    errors.append(
                        f'{topic}_original: expected only '
                        f'{args.require_isolated_node}, got {isolated}')
            formal = graph.get('/tf', []) + graph.get('/tf_static', [])
            if args.require_exclusive:
                allowed = {'/tf_calibration_proxy'}
                if args.allow_formal_node:
                    allowed.add(args.allow_formal_node)
                    if args.allow_formal_node not in formal:
                        errors.append('Original formal publisher disappeared before takeover')
                if any(item not in allowed for item in formal):
                    errors.append(f'Unexpected formal publishers: {formal}')
            if args.forwarded_only:
                if not formal or any(item != '/tf_calibration_proxy' for item in formal):
                    errors.append(f'Formal TF is not exclusively proxied: {formal}')
                for topic in expected:
                    if graph.get(topic) != ['/tf_calibration_proxy']:
                        errors.append(f'{topic}: proxy publisher is missing')
            if not errors:
                for name, publishers in graph.items():
                    print(name, publishers)
                return
            rclpy.spin_once(node, timeout_sec=0.1)
        raise RuntimeError('; '.join(errors) + '; graph=' + repr(graph))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, ValueError, KeyError, TypeError, yaml.YAMLError) as exc:
        sys.exit(f'ERROR: {exc}')
