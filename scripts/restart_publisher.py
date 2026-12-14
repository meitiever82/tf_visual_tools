#!/usr/bin/env python3
"""Start a saved publisher argv with its captured cwd and ROS communication environment."""
import argparse
import os
import shutil
from pathlib import Path
import sys


PRESERVED = {
    'ROS_DOMAIN_ID', 'ROS_LOCALHOST_ONLY', 'RMW_IMPLEMENTATION',
    'RMW_FASTRTPS_USE_QOS_FROM_XML', 'FASTRTPS_DEFAULT_PROFILES_FILE',
    'CYCLONEDDS_URI', 'ROS_DISCOVERY_SERVER',
    'TAKEOVER_CONTEXT_OUTPUT',  # Used only by the isolated integration fixture.
}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--context', type=Path, required=True)
    parser.add_argument('--executable', required=True)
    parser.add_argument('--argv', type=Path, required=True)
    parser.add_argument('--log', type=Path, required=True)
    parser.add_argument('--pid-file', type=Path, required=True)
    args = parser.parse_args()
    saved = dict(item.split(b'=', 1)
                 for item in args.context.read_bytes().split(b'\0') if b'=' in item)
    cwd = os.fsdecode(saved[b'cwd'])
    if not os.path.isdir(cwd):
        raise RuntimeError('Original publisher working directory is unavailable')
    environment = os.environb.copy()
    for name in PRESERVED:
        encoded = name.encode()
        environment.pop(encoded, None)
        if encoded in saved:
            environment[encoded] = saved[encoded]
    argv = [value for value in args.argv.read_bytes().split(b'\0') if value]
    if not argv:
        raise RuntimeError('Saved publisher argv is empty')
    executable = os.fsdecode(argv[0])
    if '/' not in executable:
        executable = shutil.which(
            executable, path=os.fsdecode(environment.get(b'PATH', b''))) or executable
    if os.path.realpath(executable) != os.path.realpath(args.executable):
        raise RuntimeError('Saved executable differs from the selected publisher')
    try:
        if os.path.samefile('/proc/self/exe', executable):
            executable = args.executable
    except OSError:
        pass
    read_fd, write_fd = os.pipe()
    os.set_inheritable(write_fd, False)
    pid = os.fork()
    if pid == 0:
        os.close(read_fd)
        try:
            os.setsid()
            with args.log.open('ab', buffering=0) as log:
                os.dup2(log.fileno(), 1)
                os.dup2(log.fileno(), 2)
            os.chdir(cwd)
            os.execve(executable, argv, environment)
        except OSError as exc:
            os.write(write_fd, str(exc).encode())
        finally:
            os._exit(127)
    os.close(write_fd)
    error = os.read(read_fd, 4096)
    os.close(read_fd)
    if error:
        os.waitpid(pid, 0)
        raise RuntimeError('Publisher exec failed: ' + error.decode(errors='replace'))
    args.pid_file.write_text(str(pid) + '\n')


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, ValueError, KeyError) as exc:
        sys.exit(f'ERROR: {exc}')
