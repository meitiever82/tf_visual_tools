"""Focused tests for publisher argv and YAML reconstruction."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time
import unittest

import rclpy
from rclpy.node import Node
import yaml


class TakeoverHelpersTest(unittest.TestCase):
    def setUp(self):
        self.root = Path(__file__).resolve().parents[1]
        self.temp = tempfile.TemporaryDirectory()
        self.directory = Path(self.temp.name)
        self.processes = []
        self.assertNotEqual(os.environ.get('ROS_DOMAIN_ID', '0'), '0')

    def tearDown(self):
        for process in self.processes:
            if process.poll() is None:
                process.terminate()
            process.wait(timeout=10)
        self.temp.cleanup()

    def command(self, argv, isolated=False, node='/ns/tf_fixture'):
        original = self.directory / 'original.bin'
        original.write_bytes(b'\0'.join(os.fsencode(value) for value in argv) + b'\0')
        output = self.directory / 'output.bin'
        command = [sys.executable, str(self.root / 'scripts/publisher_command.py'),
                   '--cmdline', str(original), '--executable', sys.executable,
                   '--node', node, '--original-node', node,
                   '--parameters', str(self.directory / 'resolved.yaml')]
        if isolated:
            command += ['--isolated', '--isolated-node', '/ns/isolated_fixture']
        with output.open('wb') as stream:
            subprocess.run(command, stdout=stream, check=True, timeout=10)
        return [os.fsdecode(value) for value in output.read_bytes().split(b'\0') if value]

    def test_ros_argument_scope_and_isolated_remaps(self):
        argv = [sys.executable, '-r', 'application-option',
                str(self.root / 'test/tf_takeover_fixture.py'),
                '--ros-args', '-r', '__node:=tf_fixture', '-r', '/tf:=/other_tf', '--',
                '--params-file', 'application.yaml', '-r', 'application-remap']
        output = self.command(argv, isolated=True)
        delimiter = output.index('--')
        ros = output[:delimiter]
        self.assertEqual(output[delimiter + 1:], argv[argv.index('--') + 1:])
        self.assertIn('-r', output[:output.index(str(self.root / 'test/tf_takeover_fixture.py'))])
        self.assertIn('application-option', output)
        self.assertIn('__node:=isolated_fixture', ros)
        self.assertIn('__ns:=/ns', ros)
        self.assertIn('/tf:=/tf_original', ros)
        self.assertIn('/tf_static:=/tf_static_original', ros)
        self.assertNotIn('/other_tf', ros)
        self.assertNotIn('-p', ros)
        self.assertNotIn('original_params.yaml', output)
        self.assertIn(str(self.directory / 'resolved.yaml'), output)

    def test_nested_yaml_and_command_override_order(self):
        (self.directory / 'resolved.yaml').write_text('/**: {ros__parameters: {}}\n')
        params = self.directory / 'params.yaml'
        params.write_text(yaml.safe_dump({
            '/**': {'ros__parameters': {'fixture_value': 'global', 'from_global': 1}},
            '/**/tf_fixture': {'ros__parameters': {'fixture_value': 'global_basename'}},
            'tf_fixture': {'ros__parameters': {'fixture_value': 'basename'}},
            '/ns/**': {'ros__parameters': {'fixture_value': 'namespace'}},
            '/ns/tf_fixture': {'ros__parameters': {'fixture_value': 'fully_qualified'}},
        }))
        argv = [sys.executable, str(self.root / 'test/tf_takeover_fixture.py'),
                '--ros-args', '-r', '__ns:=/ns', '-r', '__node:=tf_fixture',
                '-p', 'fixture_value:=from_command',
                '--params-file', str(params), '--', 'application-argument']
        environment = os.environ.copy()
        environment['TAKEOVER_CONTEXT_OUTPUT'] = str(self.directory / 'context.txt')
        with (self.directory / 'fixture.log').open('w') as log:
            self.processes.append(subprocess.Popen(argv, env=environment,
                                                   stdout=log, stderr=subprocess.STDOUT))
        time.sleep(1)
        self.assertIsNone(self.processes[-1].poll(),
                          (self.directory / 'fixture.log').read_text())
        resolved = self.directory / 'actual.yaml'
        resolver = str(self.root / 'scripts/resolve_original_parameters.py')
        result = subprocess.run([sys.executable, resolver,
                                 str(self.processes[-1].pid), '/ns/tf_fixture', str(resolved)],
                                capture_output=True, text=True, timeout=20)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        parameters = yaml.safe_load(resolved.read_text())['/**']['ros__parameters']
        self.assertEqual(parameters['fixture_value'], 'fully_qualified')
        self.assertEqual(parameters['from_global'], 1)

    def test_direct_parameter_setter(self):
        rclpy.init()
        node = Node('parameter_setter_fixture')
        node.declare_parameter('enabled', False)
        try:
            result = subprocess.Popen([
                sys.executable, str(self.root / 'scripts/set_ros_parameter.py'),
                '/parameter_setter_fixture', 'enabled', 'true'])
            deadline = time.monotonic() + 10
            while result.poll() is None and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
            self.assertEqual(result.wait(timeout=1), 0)
            self.assertTrue(node.get_parameter('enabled').value)
        finally:
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
