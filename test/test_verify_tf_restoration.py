#!/usr/bin/env python3
import copy
import sys
from pathlib import Path
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from verify_tf_restoration import equivalent  # noqa: E402


class RestorationComparisonTest(unittest.TestCase):
    def test_isolated_names_and_quaternion_sign_are_equivalent(self):
        base = {
            'parameters': {'/perception/preprocess/static_tf_publisher': {'ros__parameters': {
                'top_lidar_calibration': '0 0 0 6.846 0 2.242',
                'qos_overrides./tf.publisher.depth': 100,
                'qos_overrides./tf_static.publisher.depth': 1,
            }}},
            'transforms': {'top_lidar_frame': {'translation': [6.846, 0, 2.242],
                                               'quaternion': [0, 0, 0, 1]}},
        }
        isolated = copy.deepcopy(base)
        base_parameters = next(iter(base['parameters'].values()))['ros__parameters']
        isolated['parameters'] = {'/perception/preprocess/static_tf_publisher_original': {
            'ros__parameters': copy.deepcopy(base_parameters)}}
        parameters = next(iter(isolated['parameters'].values()))['ros__parameters']
        for topic in ('tf', 'tf_static'):
            key = 'qos_overrides./' + topic + '.publisher.depth'
            renamed = 'qos_overrides./' + topic + '_original.publisher.depth'
            parameters[renamed] = parameters.pop(key)
        isolated['transforms']['top_lidar_frame']['quaternion'] = [-0.0, -0.0, -0.0, -1.0]
        self.assertFalse(any(equivalent(isolated, base).values()))
        isolated['transforms']['top_lidar_frame']['translation'][0] = 0
        self.assertTrue(equivalent(isolated, base)['top_lidar_frame'])


if __name__ == '__main__':
    unittest.main()
