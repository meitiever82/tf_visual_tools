#!/usr/bin/env python3
"""Rebuild an original publisher argv without leaking takeover remappings."""
import argparse
import os
from pathlib import Path
import shutil
import sys


def resolve_command(command):
    """Resolve argv[0] like exec does: bare names are looked up in PATH."""
    if '/' not in command:
        command = shutil.which(command) or command
    return os.path.realpath(command)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cmdline', type=Path, required=True)
    parser.add_argument('--executable', required=True)
    parser.add_argument('--node', required=True)
    parser.add_argument('--parameters', required=True)
    parser.add_argument('--isolated', action='store_true')
    parser.add_argument('--isolated-node')
    parser.add_argument('--original-node')
    args = parser.parse_args()
    argv = [os.fsdecode(value) for value in args.cmdline.read_bytes().split(b'\0') if value]
    if not argv or resolve_command(argv[0]) != os.path.realpath(args.executable):
        raise ValueError('Saved executable differs from the selected publisher')
    namespace, basename = (args.original_node or args.node).rsplit('/', 1)
    output = []
    index = 1
    in_ros = False
    insert_at = None
    while index < len(argv):
        arg = argv[index]
        if not in_ros:
            output.append(arg)
            if arg == '--ros-args':
                in_ros = True
                insert_at = len(output)
            index += 1
            continue
        if arg == '--':
            output.append(arg)
            output.extend(argv[index + 1:])
            break
        if arg in ('--params-file', '-p', '--param', '-r', '--remap'):
            if index + 1 >= len(argv):
                raise ValueError('Incomplete original ROS argument: ' + arg)
            value = argv[index + 1]
            if (arg in ('--params-file', '-p', '--param') or
                    value.startswith(('__node:=', '__ns:=', '/tf:=', '/tf_static:='))):
                index += 2
                continue
        output.append(arg)
        index += 1
    isolated_basename = args.isolated_node.rsplit('/', 1)[-1] if args.isolated_node else basename
    if insert_at is None:
        output.extend(['--ros-args'])
        insert_at = len(output)
    takeover = ['-r', '__node:=' + isolated_basename]
    if namespace:
        takeover.extend(['-r', '__ns:=' + namespace])
    takeover.extend(['--params-file', args.parameters])
    if args.isolated:
        takeover.extend(['-r', '/tf:=/tf_original', '-r', '/tf_static:=/tf_static_original'])
    output[insert_at:insert_at] = takeover
    output.insert(0, args.executable)
    sys.stdout.buffer.write(b'\0'.join(os.fsencode(value) for value in output) + b'\0')


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError) as exc:
        sys.exit(f'ERROR: {exc}')
