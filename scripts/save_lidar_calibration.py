#!/usr/bin/env python3
"""Save calibrated TF in the vehicle publisher's roll pitch yaw x y z format."""
import argparse
from datetime import datetime, timezone
import math
from pathlib import Path
import sys

import yaml


try:
    import numpy as _np
except ImportError:
    _np = None


REQUIRED_FRAMES = (
    ('top_lidar_frame', 'top_lidar_calibration'),
    ('left_lidar_frame', 'left_lidar_calibration'),
    ('right_lidar_frame', 'right_lidar_calibration'),
)
ROTATION_TOLERANCE = 1e-9
# Reject poses close enough to the extrinsic-xyz pitch singularity that
# single-precision .tf files can produce unreliable Euler angles.
SINGULAR_COS_PITCH = 1e-6


def _rx(angle):
    c, s = math.cos(angle), math.sin(angle)
    return ((1.0, 0.0, 0.0), (0.0, c, -s), (0.0, s, c))


def _ry(angle):
    c, s = math.cos(angle), math.sin(angle)
    return ((c, 0.0, s), (0.0, 1.0, 0.0), (-s, 0.0, c))


def _rz(angle):
    c, s = math.cos(angle), math.sin(angle)
    return ((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0))


def _multiply(left, right):
    return tuple(tuple(sum(left[i][k] * right[k][j] for k in range(3))
                       for j in range(3)) for i in range(3))


def tf2_matrix(roll, pitch, yaw):
    """ROS tf2 getRPY: fixed-axis XYZ / intrinsic ZYX, Rz * Ry * Rx."""
    return _multiply(_multiply(_rz(yaw), _ry(pitch)), _rx(roll))


def vehicle_matrix(roll, pitch, yaw):
    """Vehicle publisher convention: fixed-axis XYZ / Rx * Ry * Rz."""
    return _multiply(_multiply(_rx(roll), _ry(pitch)), _rz(yaw))


def _rotation_error(left, right):
    if _np is not None:
        # NumPy is optional; scipy is not a runtime dependency.
        return float(_np.max(_np.abs(_np.asarray(left) - _np.asarray(right))))
    return max(abs(left[i][j] - right[i][j]) for i in range(3) for j in range(3))


def _tf2_rpy_from_matrix(matrix):
    """Inverse of tf2 getRPY, including its cos(pitch) > 0 branch."""
    cos_pitch = math.hypot(matrix[0][0], matrix[1][0])
    if not math.isfinite(cos_pitch) or cos_pitch <= SINGULAR_COS_PITCH:
        raise ValueError('tf2 rotation is singular or ill-conditioned')
    return (
        math.atan2(matrix[2][1], matrix[2][2]),
        math.atan2(-matrix[2][0], cos_pitch),
        math.atan2(matrix[1][0], matrix[0][0]),
    )


def vehicle_rpy_from_tf2_rpy(roll, pitch, yaw):
    """Convert tf2's Rz*Ry*Rx to exactly the same Rx*Ry*Rz rotation."""
    if not all(math.isfinite(angle) for angle in (roll, pitch, yaw)):
        raise ValueError('TF angles must be finite')
    target = tf2_matrix(roll, pitch, yaw)
    if not all(math.isfinite(value) for row in target for value in row):
        raise ValueError('TF rotation contains non-finite values')

    # The GUI has already imported a quaternion using tf2 getRPY. Obtain the
    # same normalized RPY from the matrix before changing Euler conventions.
    roll, pitch, yaw = _tf2_rpy_from_matrix(target)
    target = tf2_matrix(roll, pitch, yaw)

    # Rx(r) Ry(p) Rz(y) expands to:
    # [ cp cy, -cp sy,     sp ]
    # [ ...,    ...,     -sr cp]
    # [ ...,    ...,      cr cp]
    cos_pitch = math.hypot(target[0][0], target[0][1])
    if not math.isfinite(cos_pitch) or cos_pitch <= SINGULAR_COS_PITCH:
        raise ValueError('vehicle rotation is singular or ill-conditioned')
    vehicle_roll = math.atan2(-target[1][2], target[2][2])
    vehicle_pitch = math.atan2(target[0][2], cos_pitch)
    vehicle_yaw = math.atan2(-target[0][1], target[0][0])
    result = (vehicle_roll, vehicle_pitch, vehicle_yaw)
    error = _rotation_error(vehicle_matrix(*result), target)
    if not math.isfinite(error) or error >= ROTATION_TOLERANCE:
        raise ValueError(f'rotation conversion failed validation: error={error}')
    return result


def parse_tf_file(path):
    frames = {}
    for number, line in enumerate(Path(path).read_text().splitlines(), 1):
        if not line.strip() or line.lstrip().startswith('#'):
            continue
        fields = line.split()
        if len(fields) == 11:
            _, parent, child, imarker, has_menu, x, y, z, roll, pitch, yaw = fields
            if imarker not in {'0', '1'} or has_menu not in {'0', '1'}:
                raise ValueError(f'{path}:{number}: invalid imarker/menu flag')
        elif len(fields) == 10:
            _, parent, child, _, x, y, z, roll, pitch, yaw = fields
        else:
            raise ValueError(f'{path}:{number}: expected 10 or 11 fields, got {len(fields)}')
        if parent != 'base_link' or child not in dict(REQUIRED_FRAMES):
            raise ValueError(f'{path}:{number}: not a supported base_link -> LiDAR TF')
        if child in frames:
            raise ValueError(f'Duplicate TF: {child}')
        try:
            translation = tuple(float(value) for value in (x, y, z))
            tf2_rpy = tuple(float(value) for value in (roll, pitch, yaw))
        except ValueError as exc:
            raise ValueError(f'{path}:{number}: TF values must be numeric') from exc
        if not all(math.isfinite(value) for value in translation + tf2_rpy):
            raise ValueError(f'{path}:{number}: TF values must be finite')
        try:
            vehicle_rpy = vehicle_rpy_from_tf2_rpy(*tf2_rpy)
        except ValueError as exc:
            raise ValueError(f'{path}:{number}: {exc}') from exc
        output_values = tuple(math.degrees(angle) for angle in vehicle_rpy) + translation
        if not all(math.isfinite(value) for value in output_values):
            raise ValueError(f'{path}:{number}: converted calibration is not finite')
        # repr preserves full double precision; never reuse lossy input text.
        frames[child] = ' '.join(repr(value) for value in output_values)
    missing = {child for child, _ in REQUIRED_FRAMES} - frames.keys()
    if missing:
        raise ValueError(f'Missing required LiDARs: {", ".join(sorted(missing))}')
    return frames


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('input', help='File saved from the RViz Save / Load tab')
    parser.add_argument('--output', default='shitoumei-1163-calibrated.yaml')
    parser.add_argument('--baseline', required=True, help='Original YAML, never overwritten')
    args = parser.parse_args()
    baseline_path = Path(args.baseline)
    output = Path(args.output)
    if output.resolve() == baseline_path.resolve():
        raise ValueError('Refusing to overwrite baseline')
    frames = parse_tf_file(args.input)
    baseline = yaml.safe_load(baseline_path.read_text())
    result = {
        '# created_utc': datetime.now(timezone.utc).isoformat(),
        '# calibration_order': 'roll pitch yaw x y z; degrees and metres',
        'base_link_frame_id': baseline['base_link_frame_id'],
        'top_lidar_frame_id': baseline['top_lidar_frame_id'],
        'left_lidar_frame_id': baseline['left_lidar_frame_id'],
        'right_lidar_frame_id': baseline['right_lidar_frame_id'],
    }
    for child, key in REQUIRED_FRAMES:
        result[key] = frames[child]
    output.write_text(yaml.safe_dump(result, sort_keys=False))
    print(output.resolve())
    for key, value in result.items():
        if key.endswith('_calibration'):
            print(f'{key}: "{value}"')


if __name__ == '__main__':
    try:
        main()
    except (ValueError, OSError, yaml.YAMLError) as exc:
        sys.exit(f'Error: {exc}')
