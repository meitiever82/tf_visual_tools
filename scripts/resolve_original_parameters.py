#!/usr/bin/env python3
"""Resolve an existing ROS publisher's effective parameters to one namespaced YAML."""
import os
from pathlib import Path
import re
import subprocess
import sys

import yaml
from verify_tf_restoration import snapshot


def main():
    if len(sys.argv) != 4:
        sys.exit('Usage: resolve_original_parameters.py PID NODE_NAME OUTPUT.yaml')
    pid, node_name, output = sys.argv[1:]
    source = Path(f'/proc/{pid}/cmdline')
    original_cwd = Path(f'/proc/{pid}/cwd').resolve()
    argv = [os.fsdecode(value) for value in source.read_bytes().split(b'\0') if value]
    params = []
    index = 0
    in_ros = False
    while index < len(argv):
        if argv[index] == '--ros-args':
            in_ros = True
            index += 1
        elif in_ros and argv[index] == '--':
            break
        elif in_ros and argv[index] == '--params-file':
            if index + 1 >= len(argv):
                raise ValueError('Missing argument after --params-file')
            params.append((original_cwd / argv[index + 1]).resolve())
            index += 2
        else:
            index += 1
    missing = [str(path) for path in params if not path.is_file()]
    if missing:
        raise ValueError('Missing original parameter files: ' + ', '.join(missing))
    effective = snapshot(node_name)['parameters'][node_name]['ros__parameters']
    # Preserve all non-calibration parameters too, but take effective calibration values.
    merged = {}
    for path in params:
        document = yaml.safe_load(path.read_text())
        if not isinstance(document, dict):
            continue
        for key in document:
            # Humble rclcpp matches wildcard sections in YAML insertion order.
            expression = re.sub(r'\*\*|\*|.', lambda match: {
                '**': r'(?:/\w+)*', '*': r'/\w+'}.get(
                    match.group(), re.escape(match.group())), '/' + key.lstrip('/'))
            if not re.fullmatch(expression, node_name):
                continue
            section = document.get(key, {})
            if isinstance(section, dict) and isinstance(section.get('ros__parameters'), dict):
                merged.update(section['ros__parameters'])
    merged.update(effective)
    # The isolated publisher intentionally has another node name. A wildcard
    # preserves the effective values for it and for the restored original node.
    Path(output).write_text(yaml.safe_dump({'/**': {'ros__parameters': merged}}, sort_keys=False))
    print(f'Resolved {len(params)} parameter files and effective values to {output}')


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError,
            subprocess.SubprocessError) as exc:
        sys.exit(f'ERROR: {exc}')
