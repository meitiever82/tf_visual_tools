import importlib.util
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

import yaml


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / 'scripts/save_lidar_calibration.py'
BASELINE = ROOT / 'config/shitoumei-1163-original.yaml'
spec = importlib.util.spec_from_file_location('save_lidar_calibration', SCRIPT)
calibration = importlib.util.module_from_spec(spec)
spec.loader.exec_module(calibration)


# These are actual tf2 getRPY values (radians), not vehicle Euler angles.
TF2_RPY = {
    'top_lidar_frame': (0.892367108771, -0.266309631968, 1.50460946625),
    'left_lidar_frame': (0.789609274606, -1.58124673653, 46.2741076295),
    'right_lidar_frame': (0.426101326695, 1.10097960197, -44.6454688389),
}
TRANSLATIONS = {
    'top_lidar_frame': (6.846, 0.0, 2.242),
    'left_lidar_frame': (7.074731, 2.272320, 1.243961),
    'right_lidar_frame': (7.142208, -2.151021, 1.206486),
}
EXPECTED_DEGREES = {
    'top_lidar_frame': (19.65880622927447, 49.98991938272669, 84.30428227611175),
    'left_lidar_frame': (96.97928218601947, 86.5282481893375, 83.45857758616225),
    'right_lidar_frame': (63.464621599665875, 22.667390995137573, -67.25505525768644),
}


def matrix_max_error(left, right):
    return max(abs(left[i][j] - right[i][j]) for i in range(3) for j in range(3))


def native_tf(values):
    return '\n'.join([
        '#ID FRAME_ID CHILD_FRAME_ID X Y Z ROLL PITCH YAW',
        *[
            f'{index} base_link {child} 0 0 '
            + ' '.join(repr(value) for value in TRANSLATIONS[child] + values[child])
            for index, child in enumerate(TF2_RPY)
            if child in values
        ],
        '',
    ])


class CalibrationExportTest(unittest.TestCase):
    def export(self, values, baseline=BASELINE):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        directory = Path(temporary.name)
        source = directory / 'tuned.tf'
        source.write_text(native_tf(values))
        output = directory / 'tuned.yaml'
        subprocess.run(
            [sys.executable, str(SCRIPT), str(source),
             '--baseline', str(baseline), '--output', str(output)],
            check=True, capture_output=True, text=True)
        return yaml.safe_load(output.read_text()), output

    def assert_rotation_equivalent(self, child, tf2_rpy, output):
        target = calibration.tf2_matrix(*tf2_rpy)
        actual = calibration.vehicle_matrix(
            *(math.radians(angle) for angle in output[:3]))
        self.assertLess(matrix_max_error(target, actual), 1e-9)
        for expected, observed in zip(EXPECTED_DEGREES[child], output[:3]):
            self.assertAlmostEqual(observed, expected, places=11)
        self.assertEqual(output[3:], TRANSLATIONS[child])

    def test_native_eleven_field_format_converts_all_three_rotations(self):
        result, _ = self.export(TF2_RPY)
        for child, key in calibration.REQUIRED_FRAMES:
            output = tuple(float(value) for value in result[key].split())
            self.assertEqual(len(output), 6)
            self.assertTrue(all(math.isfinite(value) for value in output))
            self.assert_rotation_equivalent(child, TF2_RPY[child], output)
        self.assertEqual(result['base_link_frame_id'], 'base_link')
        self.assertEqual(result['top_lidar_frame_id'], 'top_lidar_frame')
        self.assertEqual(result['left_lidar_frame_id'], 'left_lidar_frame')
        self.assertEqual(result['right_lidar_frame_id'], 'right_lidar_frame')

    def test_changed_calibration_preserves_rotation_and_translation(self):
        changed = dict(TF2_RPY)
        changed['top_lidar_frame'] = (0.35, -0.6, 2.2)
        result, _ = self.export(changed)
        values = tuple(float(value) for value in
                       result['top_lidar_calibration'].split())
        expected = (16.32217041255563, 36.11290743304351, 126.95830605620492)
        for observed, reference in zip(values[:3], expected):
            self.assertAlmostEqual(observed, reference, places=11)
        target = calibration.tf2_matrix(*changed['top_lidar_frame'])
        actual = calibration.vehicle_matrix(*(math.radians(v) for v in values[:3]))
        self.assertLess(matrix_max_error(target, actual), 1e-9)
        self.assertEqual(values[3:], TRANSLATIONS['top_lidar_frame'])

    def test_original_vehicle_angles_round_trip_via_tf2(self):
        baseline = yaml.safe_load(BASELINE.read_text())
        for child, key in calibration.REQUIRED_FRAMES:
            original = tuple(float(value) for value in baseline[key].split())
            original_radians = tuple(math.radians(value) for value in original[:3])
            target = calibration.vehicle_matrix(*original_radians)
            tf2_rpy = calibration._tf2_rpy_from_matrix(target)
            normalized = calibration.tf2_matrix(*tf2_rpy)
            self.assertLess(matrix_max_error(target, normalized), 1e-12)
            recovered = calibration.vehicle_rpy_from_tf2_rpy(*tf2_rpy)
            self.assertLess(matrix_max_error(
                target, calibration.vehicle_matrix(*recovered)), 1e-12)
            for expected, observed in zip(original_radians, recovered):
                self.assertAlmostEqual(expected, observed, delta=2e-15)
            for expected, observed in zip(original[:3], map(math.degrees, recovered)):
                self.assertAlmostEqual(expected, observed, delta=2e-13)

    def test_invalid_input_is_rejected_and_baseline_is_never_overwritten(self):
        original_baseline = BASELINE.read_text()
        for replacement in ('nan', 'inf', '-inf'):
            with self.assertRaises(ValueError):
                calibration.vehicle_rpy_from_tf2_rpy(float(replacement), 0.0, 0.0)
        # A tf2 pitch singularity and a distinct vehicle-pitch singularity.
        for singular_rpy in ((0.0, math.pi / 2.0, 0.0),
                             (math.pi / 2.0, 0.0, math.pi / 2.0)):
            with self.assertRaisesRegex(ValueError, 'singular or ill-conditioned'):
                calibration.vehicle_rpy_from_tf2_rpy(*singular_rpy)
        for values in (
            {child: rpy for child, rpy in TF2_RPY.items()
             if child != 'right_lidar_frame'},
            {**TF2_RPY, 'top_lidar_frame': (0.0, math.pi / 2.0, 0.0)},
            {**TF2_RPY, 'left_lidar_frame': (float('nan'), 0.0, 0.0)},
            {**TF2_RPY, 'right_lidar_frame': (float('inf'), 0.0, 0.0)},
        ):
            with tempfile.TemporaryDirectory() as directory:
                directory = Path(directory)
                source = directory / 'bad.tf'
                source.write_text(native_tf(values))
                with self.assertRaises(subprocess.CalledProcessError) as error:
                    subprocess.run(
                        [sys.executable, str(SCRIPT), str(source),
                         '--baseline', str(BASELINE), '--output', str(directory / 'bad.yaml')],
                        check=True, capture_output=True, text=True)
                self.assertIn('Error:', error.exception.stderr)
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / 'tuned.tf'
            source.write_text(native_tf(TF2_RPY))
            with self.assertRaises(subprocess.CalledProcessError):
                subprocess.run(
                    [sys.executable, str(SCRIPT), str(source),
                     '--baseline', str(BASELINE), '--output', str(BASELINE)],
                    check=True, capture_output=True, text=True)
        self.assertEqual(BASELINE.read_text(), original_baseline)

    def test_numpy_rotation_validation_is_optional(self):
        saved_numpy = calibration._np
        try:
            calibration._np = None
            for child, tf2_rpy in TF2_RPY.items():
                vehicle = calibration.vehicle_rpy_from_tf2_rpy(*tf2_rpy)
                target = calibration.tf2_matrix(*tf2_rpy)
                actual = calibration.vehicle_matrix(*vehicle)
                self.assertLess(matrix_max_error(target, actual), 1e-9)
        finally:
            calibration._np = saved_numpy


if __name__ == '__main__':
    unittest.main()
