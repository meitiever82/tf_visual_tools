#!/usr/bin/env python3
"""Set one scalar ROS parameter through a direct service client."""
import argparse
import sys
import time

import rclpy
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('node')
    parser.add_argument('name')
    parser.add_argument('value')
    parser.add_argument('--timeout', type=float, default=10.0)
    args = parser.parse_args()
    if args.value not in ('true', 'false'):
        parser.error('value must be true or false')
    rclpy.init()
    node = rclpy.create_node('calibration_parameter_setter')
    try:
        client = node.create_client(SetParameters, args.node + '/set_parameters')
        deadline = time.monotonic() + args.timeout
        while not client.wait_for_service(timeout_sec=0.1):
            if time.monotonic() >= deadline:
                raise RuntimeError('Parameter service is unavailable: ' + args.node)
        request = SetParameters.Request()
        request.parameters = [Parameter(args.name, Parameter.Type.BOOL,
                                        args.value == 'true').to_parameter_msg()]
        future = client.call_async(request)
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if not future.done():
            future.cancel()
            raise RuntimeError('Parameter request timed out: ' + args.node)
        response = future.result()
        if response is None or len(response.results) != 1 or not response.results[0].successful:
            reason = ''
            if response is not None and response.results:
                reason = ': ' + response.results[0].reason
            raise RuntimeError('Parameter was rejected: ' + args.name + reason)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, ValueError) as exc:
        sys.exit(f'ERROR: {exc}')
