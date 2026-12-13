"""Isolated end-to-end test for the actual takeover and restoration script."""
import os
from pathlib import Path
import re
import signal
import shutil
import subprocess
import sys
import tempfile
import time
import unittest

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from ament_index_python.packages import get_package_prefix
from tf2_msgs.msg import TFMessage
import yaml


class ExternalProcess:
    def __init__(self, pid):
        self.pid = pid

    def poll(self):
        try:
            state = Path(f'/proc/{self.pid}/stat').read_text().split(') ', 1)[1].split()[0]
            return None if state != 'Z' else 0
        except FileNotFoundError:
            return 0

    def stop(self):
        if self.poll() is None:
            os.kill(self.pid, signal.SIGINT)
        deadline = time.monotonic() + 10
        while self.poll() is None and time.monotonic() < deadline:
            time.sleep(0.1)
        if self.poll() is None:
            raise RuntimeError(f'Process {self.pid} did not stop')


class TakeoverRestorationTest(unittest.TestCase):
    def setUp(self):
        self.assertTrue(os.environ.get('ROS_DOMAIN_ID', '0') != '0')
        self.root = Path(__file__).resolve().parents[1]
        self.script = self.root / 'scripts/isolate_static_tf_publisher.sh'
        self.fixture = self.root / 'test/tf_takeover_fixture.py'
        self.temp = tempfile.TemporaryDirectory(prefix='tf_takeover_test_')
        self.preserve_temp = False
        directory = Path(self.temp.name)
        self.params = directory / 'original_params.yaml'
        self.original_cwd = directory / 'original_cwd'
        self.original_cwd.mkdir()
        self.params.write_text(yaml.safe_dump({
            '/**': {'ros__parameters': {'fixture_value': 'wrong_wildcard'}},
            'tf_fixture': {'ros__parameters': {'unused_selector': 'basename'}},
            '/**/tf_fixture': {'ros__parameters': {'fixture_value': 'from_command'}}}))
        self.original_env = os.environ.copy()
        self.original_env['ROS_LOCALHOST_ONLY'] = '1'
        self.original_env['TAKEOVER_CONTEXT_OUTPUT'] = str(directory / 'original_context.txt')
        self.original_log = open(directory / 'original_fixture.log', 'w+')
        self.original = subprocess.Popen([
            sys.executable, str(self.fixture), '--ros-args',
            '-r', '__node:=tf_fixture', '-p', 'fixture_value:=from_command',
            '--params-file', '../' + self.params.name,
        ], env=self.original_env, stdout=self.original_log, stderr=subprocess.STDOUT,
           cwd=self.original_cwd,
           start_new_session=True)
        os.environ['ROS_LOCALHOST_ONLY'] = '1'
        self.takeover = None
        self.restored = None
        time.sleep(1)

    def tearDown(self):
        if self.takeover and self.takeover.poll() is None:
            self.takeover.send_signal(signal.SIGINT)
            self.takeover.wait(timeout=40)
        if self.original.poll() is None:
            self.original.send_signal(signal.SIGINT)
        self.original.wait(timeout=15)
        if self.restored:
            self.restored.stop()
        self.original_log.close()
        if self.preserve_temp:
            destination = Path(os.environ.get(
                'TAKEOVER_TEST_DIAGNOSTICS', '/tmp/tf_takeover_diagnostics'))
            if destination.exists():
                shutil.rmtree(destination)
            shutil.copytree(self.temp.name, destination)
            print('Preserved takeover diagnostics:', destination)
            self.temp.cleanup()
        else:
            self.temp.cleanup()

    def script_arguments(self, mode, backup):
        return [
            'bash', str(self.script), mode, '--node', '/tf_fixture',
            '--executable', str(Path(sys.executable).resolve()),
            '--pgrep', re.escape(str(self.fixture)),
            '--test-fixture-pid', str(self.original.pid), '--backup-dir', str(backup),
            '--observe-seconds', '5',
            '--proxy', str(Path(get_package_prefix('tf_visual_tools')) /
                           'lib/tf_visual_tools/tf_publisher_node'),
        ]

    def test_takeover_and_interrupt_restore(self):
        preflight = subprocess.run(
            self.script_arguments('--check', Path(self.temp.name) / 'preflight'),
            env=os.environ, text=True, capture_output=True, timeout=30)
        self.assertEqual(
            preflight.returncode, 0,
            preflight.stdout + preflight.stderr + Path(self.original_log.name).read_text())
        self.assertIsNone(self.original.poll())
        log_path = Path(self.temp.name) / 'takeover.log'
        with log_path.open('w+') as log:
            self.takeover = subprocess.Popen(
                self.script_arguments('--take-over', Path(self.temp.name) / 'takeover'),
                env=os.environ, stdout=log, stderr=subprocess.STDOUT,
                text=True, start_new_session=True)
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline:
                if 'Ctrl-C restores' in log_path.read_text():
                    break
                self.preserve_temp = self.takeover.poll() is not None
                self.assertIsNone(self.takeover.poll(), log_path.read_text())
                time.sleep(0.2)
            else:
                self.fail('Takeover did not activate: ' + log_path.read_text())
            self.assertIsNotNone(self.original.poll(), 'Original was not stopped')
            pid_file = next(Path(self.temp.name, 'takeover').glob('isolated_*.pid'))
            isolated_pid = int(pid_file.read_text())
            isolated_argv = Path(f'/proc/{isolated_pid}/cmdline').read_bytes()
            self.assertIn(b'__node:=tf_fixture_original\0', isolated_argv)
            rclpy.init()
            node = Node('takeover_test_observer')
            received = {'static': [], 'dynamic': []}
            static_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            static_sub = node.create_subscription(
                TFMessage, '/tf_static',
                lambda msg: received['static'].extend(msg.transforms), static_qos)
            dynamic_sub = node.create_subscription(
                TFMessage, '/tf',
                lambda msg: received['dynamic'].extend(msg.transforms), 10)
            deadline = time.monotonic() + 10
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                if received['static'] and received['dynamic']:
                    break
            self.assertTrue(received['static'], 'Proxy never republished cached static TF')
            self.assertTrue(received['dynamic'], 'Proxy never forwarded dynamic TF')
            self.assertEqual(received['static'][0].transform.translation.x, 1.5)
            node.destroy_subscription(static_sub)
            node.destroy_subscription(dynamic_sub)
            node.destroy_node()
            rclpy.shutdown()
            self.assertEqual(self.process_context(isolated_pid).read_text().splitlines(), [
                str(self.original_cwd), os.environ['ROS_DOMAIN_ID'], '1', 'from_command'])
            self.takeover.send_signal(signal.SIGINT)
            self.assertEqual(self.takeover.wait(timeout=45), 130, log_path.read_text())
            output = log_path.read_text()
            self.assertIn('Original publisher restored', output, output)
            self.assertIn(
                'Verified effective parameters and complete dynamic/static TF tree.', output)
            self.assertNotIn('RESTORE NOT VERIFIED', output)
            match = re.search(r'Original publisher restored as PID (\d+)', output)
            self.assertIsNotNone(match)
            self.restored = ExternalProcess(int(match.group(1)))
            self.assertIsNone(self.restored.poll(), 'Restored publisher is not running')
            argv = Path(f'/proc/{self.restored.pid}/cmdline').read_bytes()
            self.assertIn(b'__node:=tf_fixture\0', argv)
            self.assertNotIn(b'tf_fixture_original\0', argv)
            self.assertNotIn(b'original_params.yaml', argv)
            self.assertIn(b'_resolved_', argv)
            resolved_path = Path(self.temp.name) / 'restored_params.yaml'
            resolved = subprocess.run([
                sys.executable, str(self.root / 'scripts/resolve_original_parameters.py'),
                str(self.restored.pid), '/tf_fixture', str(resolved_path),
            ], env=os.environ, text=True, capture_output=True, timeout=20)
            self.assertEqual(resolved.returncode, 0, resolved.stdout + resolved.stderr)
            parameters = yaml.safe_load(resolved_path.read_text())
            self.assertEqual(parameters['/**']['ros__parameters']['fixture_value'], 'from_command')
            self.assertEqual(self.restored_context().read_text().splitlines(), [
                str(self.original_cwd), os.environ['ROS_DOMAIN_ID'], '1', 'from_command'])

    def restored_context(self):
        return self.process_context(self.restored.pid)

    def process_context(self, pid):
        environment = dict(item.split(b'=', 1) for item in
                           Path(f'/proc/{pid}/environ').read_bytes().split(b'\0') if b'=' in item)
        return Path(os.fsdecode(environment[b'TAKEOVER_CONTEXT_OUTPUT']))


if __name__ == '__main__':
    unittest.main()
