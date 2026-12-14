"""Exercise the real ROS callback in isolated domain 97, without hardware."""
import importlib.util
from pathlib import Path
import unittest
from unittest.mock import patch
import json
import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.parameter import Parameter
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

path = Path(__file__).resolve().parents[1]/'scripts/collision_ground_filter.py'
spec = importlib.util.spec_from_file_location('boundary_node', path)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class Capture:
    value = None

    def publish(self, value):
        self.value = value


class GroundCallbackContract(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init(domain_id=97)

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = self.make_node(True)
        x, y = np.meshgrid(np.linspace(-2., 2., 41), np.linspace(-2., 2., 41))
        z = np.full(x.size, -.44)
        z[(abs(x.ravel()) < .31) & (abs(y.ravel()) < .31)] -= .006
        self.floor = np.c_[x.ravel(), y.ravel(), z]

    def make_node(self, enabled=None, local=False, band=.025):
        overrides = [] if enabled is None else [Parameter('boundary_refinement_enabled', value=enabled)]
        overrides.append(Parameter('local_depression_enabled', value=local))
        # Existing historical contracts explicitly exercise the previous 25 mm band.
        overrides.append(Parameter('ground_band_m', value=band))
        node = module.GroundFilter(parameter_overrides=overrides)
        node.floor_reference_frame = 'imu_link'
        node.set_parameters([Parameter('floor_fit_radius', value=3.)])
        node.publisher = Capture()
        node.recovered_publisher = Capture()
        node.status = Capture()
        for child in ('nav_odom', 'imu_link'):
            t = TransformStamped()
            t.header.frame_id = 'odom'
            t.child_frame_id = child
            t.transform.rotation.w = 1.
            node.buffer.set_transform_static(t, 'unit_test')
        return node

    def tearDown(self):
        self.node.destroy_node()

    def cloud(self, points, sec=123):
        h = Header()
        h.frame_id = 'odom'
        h.stamp.sec = sec
        h.stamp.nanosec = 123456789
        return point_cloud2.create_cloud_xyz32(h, np.asarray(points, dtype=np.float32))

    def warm_up(self):
        for i in range(3):
            self.node.on_cloud(self.cloud(self.floor, 123+i))
        self.assertIsNotNone(self.node.publisher.value)

    def test_callback_preserves_source_header_and_clears_recovery_cloud(self):
        self.warm_up()
        message = self.cloud(np.r_[self.floor, [[0., 0., -.467]]], 126)
        self.node.on_cloud(message)
        result = self.node.publisher.value
        recovered = self.node.recovered_publisher.value
        self.assertEqual(message.header.frame_id, 'odom', 'input must not be mutated')
        self.assertEqual(result.header.frame_id, 'nav_odom')
        self.assertEqual(result.header.stamp, message.header.stamp)
        self.assertEqual(recovered.header.stamp, message.header.stamp)
        self.assertEqual(recovered.width, 1)
        self.node.on_cloud(self.cloud(self.floor, 127))
        self.assertEqual(self.node.recovered_publisher.value.width, 0)

    def test_missing_support_suppresses_new_collision_snapshot(self):
        self.warm_up()
        self.node.publisher.value = None
        self.node.recovered_publisher.value = None
        self.node.on_cloud(self.cloud([[0., 0., -.467], [.1, .1, -.3]], 128))
        self.assertIsNone(self.node.publisher.value)
        self.assertIsNone(self.node.recovered_publisher.value)

    def test_disabled_uses_original_band_without_local_classifier(self):
        self.node.destroy_node()
        self.node = self.make_node(False)
        self.warm_up()
        message = self.cloud(np.r_[self.floor, [[0., 0., -.467]]], 126)
        with patch.object(module, 'classify_ground_boundary', side_effect=AssertionError('must not run')):
            for _ in range(4):
                self.node.on_cloud(message)
        self.assertIsNotNone(self.node.publisher.value)
        points = point_cloud2.read_points_numpy(message, field_names=('x', 'y', 'z'), skip_nans=True)
        expected = points[module.obstacle_mask(points, self.node.plane)]
        actual = point_cloud2.read_points_numpy(self.node.publisher.value, field_names=('x', 'y', 'z'))
        np.testing.assert_array_equal(actual, expected)
        self.assertEqual(len(actual), 1, 'original near-ground return must be retained when disabled')
        self.assertEqual(self.node.recovered_publisher.value.width, 0)
        diagnostics = json.loads(self.node.status.value.data)
        self.assertFalse(diagnostics['boundary_refinement_enabled'])
        self.assertFalse(diagnostics['boundary_evaluated'])
        self.assertEqual(diagnostics['boundary_recovered'], 0)

    def test_default_is_disabled_and_mode_cannot_change_mid_run(self):
        self.node.destroy_node()
        self.node = self.make_node()
        self.assertFalse(self.node.boundary_refinement_enabled)
        result = self.node.set_parameters([Parameter('boundary_refinement_enabled', value=True)])
        self.assertFalse(result[0].successful)
        self.assertFalse(self.node.get_parameter('boundary_refinement_enabled').value)
        self.assertFalse(self.node.local_depression_enabled)
        result = self.node.set_parameters([Parameter('local_depression_enabled', value=True)])
        self.assertFalse(result[0].successful)

    def test_new_rule_callback_identifies_mode_without_changing_acquisition_stamp(self):
        self.node.destroy_node()
        self.node = self.make_node(True, local=True)
        self.warm_up()
        message = self.cloud(np.r_[self.floor, [[0., 0., -.467]]], 127)
        for _ in range(5): self.node.on_cloud(message)
        self.assertEqual(self.node.publisher.value.header.stamp, message.header.stamp)
        status = json.loads(self.node.status.value.data)
        self.assertEqual(status['filter_version'], 3)
        self.assertTrue(status['local_depression_enabled'])
        self.assertIn('boundary_rejection_counts', status)

    def test_thirty_mm_band_reaches_both_classifier_modes_and_diagnostics(self):
        for local, refine in ((False, False), (False, True), (True, True)):
            with self.subTest(local=local, refine=refine):
                self.node.destroy_node()
                self.node = self.make_node(refine, local=local, band=.030)
                self.warm_up()
                message = self.cloud(np.r_[self.floor, [[0., 0., -.468], [0., 0., -.405]]], 127)
                for _ in range(5): self.node.on_cloud(message)
                result = point_cloud2.read_points_numpy(self.node.publisher.value, field_names=('x', 'y', 'z'))
                self.assertEqual(len(result), 1, '28 mm offset is ground, 35 mm raised return remains')
                self.assertAlmostEqual(float(result[0, 2]), -.405, places=6)
                self.assertEqual(self.node.publisher.value.header.stamp, message.header.stamp)
                self.assertEqual(json.loads(self.node.status.value.data)['ground_band_m'], .030)
                self.assertFalse(self.node.set_parameters([Parameter('ground_band_m', value=.025)])[0].successful)


if __name__ == '__main__':
    unittest.main()
