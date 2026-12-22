"""Run with the Nav3 environment: python3 -m unittest discover -s src/nav3_bringup/test."""
import importlib.util
from pathlib import Path
import unittest
import json
import numpy as np
path = Path(__file__).resolve().parents[1] / 'scripts/collision_ground_filter.py'
spec = importlib.util.spec_from_file_location('ground_filter', path)
module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)

class GroundContract(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(3)
        self.xy = rng.uniform(-3, 3, (1200, 2))
        self.floor = np.c_[self.xy, -.44+.005*self.xy[:, 0]+rng.normal(0, .002, len(self.xy))]

    def test_flat_support_removed_and_low_obstacle_preserved(self):
        obstacle = np.array([[.8, 1., -.39], [.8, 1., -.34], [.8, 1., .2]])
        cloud = np.r_[self.floor, obstacle]
        before = cloud.copy()
        plane = module.fit_floor(cloud, np.zeros(3))
        np.testing.assert_allclose(plane, [.005, 0, -.44], atol=.001)
        keep = module.obstacle_mask(cloud, plane)
        self.assertLess(keep[:1200].sum(), 3)
        self.assertTrue(keep[-3:].all(), '5 cm and taller obstacles must remain')
        np.testing.assert_array_equal(cloud, before)
        # Body gait height changes must not move the frozen support plane.
        plane2 = module.fit_floor(cloud, np.array([0, 0, -.03]))
        np.testing.assert_allclose(plane2, plane, atol=.001)

    def test_missing_or_tilted_floor_is_rejected(self):
        with self.assertRaises(ValueError): module.fit_floor(self.floor[:20], np.zeros(3))
        tilted = self.floor.copy(); tilted[:, 2] += .25*tilted[:, 0]
        with self.assertRaises(ValueError): module.fit_floor(tilted, np.zeros(3))

    def test_height_prior_keeps_imu_reference_after_mount_import(self):
        # The existing 44 cm prior describes the MID360 IMU, not Go2's base.
        # Moving the robot reference downward must not move the measured floor.
        imu_position = np.zeros(3)
        go2_position = np.array([-.15, -.02329, -.17])
        with self.assertRaises(ValueError): module.fit_floor(self.floor, go2_position)
        np.testing.assert_allclose(module.fit_floor(self.floor, imu_position), [.005, 0., -.44], atol=.001)

    def test_small_patch_is_not_a_floor(self):
        patch = self.floor.copy(); patch[:, :2] *= .1
        with self.assertRaises(ValueError): module.fit_floor(patch, np.zeros(3))

    def test_local_fit_keeps_distant_obstacles_in_output(self):
        distant_obstacle = np.array([[3.5, 0., -.39], [3.6, 0., -.25], [3.7, 0., .2]])
        cloud = np.r_[self.floor, distant_obstacle]
        plane = module.fit_floor(cloud, np.zeros(3), fit_radius=3.)
        self.assertTrue(module.obstacle_mask(cloud, plane)[-3:].all())
        for radius in (0., -1., float('nan')):
            with self.assertRaises(ValueError): module.fit_floor(cloud, np.zeros(3), fit_radius=radius)

    def test_tracking_follows_small_ground_changes_but_rejects_a_step(self):
        initial = np.array([0., 0., -.44])
        candidate = np.array([.002, 0., -.445])
        updated = module.track_floor(initial, candidate, np.array([4., 2., 0.]))
        np.testing.assert_allclose(updated, .8*initial+.2*candidate)
        with self.assertRaises(ValueError):
            module.track_floor(initial, np.array([0., 0., -.34]), np.zeros(3))

    def test_supported_negative_borderline_return_is_recovered(self):
        x, y = np.meshgrid(np.linspace(-.25, .25, 9), np.linspace(-.25, .25, 9))
        floor = np.c_[x.ravel(), y.ravel(), np.full(x.size, -.446)]
        cloud = np.r_[floor, [[0., 0., -.467]]]
        before = cloud.copy()
        self.assertTrue(module.obstacle_mask(cloud, np.array([0., 0., -.44]))[-1])
        keep, recovered, diagnostics = module.classify_ground_boundary(cloud, np.array([0., 0., -.44]))
        self.assertFalse(keep[-1])
        self.assertTrue(recovered[-1])
        self.assertEqual(diagnostics['boundary_recovered_below'], 1)
        np.testing.assert_array_equal(cloud, before)

    def test_low_raised_objects_and_coherent_depressions_are_preserved(self):
        x, y = np.meshgrid(np.linspace(-.25, .25, 9), np.linspace(-.25, .25, 9))
        floor = np.c_[x.ravel(), y.ravel(), np.full(x.size, -.446)]
        # The 3/5 cm raised objects must remain even as isolated returns.
        objects = np.array([[0., 0., -.41], [.02, 0., -.39], [0., 0., -.60]])
        depression = np.array([[0., 0., -.467], [.02, 0., -.468], [0., .02, -.467]])
        cloud = np.r_[floor, objects, depression]
        keep, recovered, _ = module.classify_ground_boundary(cloud, np.array([0., 0., -.44]))
        self.assertTrue(keep[-6:].all())
        self.assertFalse(recovered[-6:].any())

    def test_boundary_removal_needs_surrounding_floor_and_valid_shape(self):
        x = np.linspace(-.25, .25, 40)
        line = np.c_[x, np.zeros_like(x), np.full_like(x, -.446)]
        edge = np.c_[x, np.full_like(x, .1), np.full_like(x, -.446)]
        for support in (line, edge, line[:3]):
            cloud = np.r_[support, [[0., 0., -.467]]]
            keep, recovered, _ = module.classify_ground_boundary(cloud, np.array([0., 0., -.44]))
            self.assertTrue(keep[-1])
            self.assertFalse(recovered[-1])
        for bad in (np.zeros((2, 2)), np.array([[0., 0., np.nan]])):
            with self.assertRaises(ValueError):
                module.classify_ground_boundary(bad, np.array([0., 0., -.44]))

    def test_local_ground_refinement_preserves_raised_boundary_returns(self):
        x, y = np.meshgrid(np.linspace(-.25, .25, 9), np.linspace(-.25, .25, 9))
        floor = np.c_[x.ravel(), y.ravel(), -.42+.01*x.ravel()]
        cloud = np.r_[floor, [[0., 0., -.41], [0., 0., -.39]]]
        keep, recovered, _ = module.classify_ground_boundary(cloud, np.array([0., 0., -.44]))
        self.assertFalse(keep[-2], 'continuous local floor model explains this boundary return')
        self.assertTrue(recovered[-2])
        self.assertTrue(keep[-1], '3 cm above the local floor is still an obstacle')

    def test_local_depression_rule_recovers_supported_model_offset_but_keeps_a_real_hole(self):
        x, y = np.meshgrid(np.linspace(-.28, .28, 11), np.linspace(-.28, .28, 11))
        floor = np.c_[x.ravel(), y.ravel(), np.full(x.size, -.461)]
        shifted_ground = np.array([[0., 0., -.467], [.04, 0., -.466], [0., .04, -.467]])
        hole = np.array([[.10, .10, -.487], [.13, .10, -.487], [.10, .13, -.487]])
        cloud = np.r_[floor, shifted_ground, hole]
        plane = np.array([0., 0., -.44])
        old, _, _ = module.classify_ground_boundary(cloud, plane)
        new, recovered, diagnostics = module.classify_ground_boundary(cloud, plane, local_depression=True)
        self.assertTrue(old[-6:].all())
        self.assertFalse(new[-6:-3].any(), 'a few millimetres below supported local floor is ground')
        self.assertTrue(new[-3:].all(), '26 mm below the local floor remains a coherent depression')
        self.assertEqual(diagnostics['boundary_rejection_counts']['depression'], 3)
        self.assertTrue(recovered[-6:-3].all())
        self.assertFalse(recovered[-3:].any())

    def test_new_rule_keeps_edges_raised_objects_and_unsupported_pit_bottom(self):
        x, y = np.meshgrid(np.linspace(-.28, .28, 11), np.linspace(-.28, .28, 11))
        floor = np.c_[x.ravel(), y.ravel(), np.full(x.size, -.461)]
        targets = np.array([[0., 0., -.41], [.04, 0., -.39], [0., .04, -.52]])
        for support in (floor, floor[floor[:, 0] > .05], floor[:4],
                        np.c_[x.ravel(), y.ravel(), np.full(x.size, -.48)]):
            cloud = np.r_[support, targets]
            keep, recovered, _ = module.classify_ground_boundary(
                cloud, np.array([0., 0., -.44]), local_depression=True)
            self.assertTrue(keep[-3:].all())
            self.assertFalse(recovered[-3:].any())

    def test_new_rule_requires_surrounding_seeds_for_negative_candidates(self):
        x, y = np.meshgrid(np.linspace(-.28, .28, 11), np.linspace(-.28, .28, 11))
        floor = np.c_[x.ravel(), y.ravel(), np.full(x.size, -.461)]
        targets = np.array([[0., 0., -.467], [.04, 0., -.466], [0., .04, -.467]])
        for support in (floor[floor[:, 0] > .05], floor[:4],
                        np.c_[x.ravel(), np.zeros(x.size), np.full(x.size, -.461)]):
            keep, recovered, diagnostics = module.classify_ground_boundary(
                np.r_[support, targets], np.array([0., 0., -.44]), local_depression=True)
            self.assertTrue(keep[-3:].all())
            self.assertFalse(recovered[-3:].any())
            self.assertEqual(sum(diagnostics['boundary_rejection_counts'].values()),
                             diagnostics['boundary_retained'])

    def test_recorded_ground_offset_collision_neighborhood(self):
        data = json.loads((Path(__file__).parent/'data/ground_local_offset_20261201.json').read_text())
        points, plane = np.array(data['points']), np.array(data['plane'])
        index = np.argmin(np.linalg.norm(points-np.array(data['trigger']), axis=1))
        old, _, _ = module.classify_ground_boundary(points, plane)
        new, recovered, _ = module.classify_ground_boundary(points, plane, local_depression=True)
        self.assertTrue(old[index])
        self.assertFalse(new[index])
        self.assertTrue(recovered[index])
        # Coherent depression below the same supported local surface must stay.
        hole = points[index]+np.array([[0., 0., -.02], [.02, 0., -.02], [0., .02, -.02]])
        keep, recovered, _ = module.classify_ground_boundary(
            np.r_[points, hole], plane, local_depression=True)
        self.assertTrue(keep[-3:].all())
        self.assertFalse(recovered[-3:].any())

    def test_thirty_mm_band_does_not_require_boundary_refinement_for_borderline_returns(self):
        plane = np.array([0., 0., -.44])
        points = np.array([[0., 0., -.412], [0., 0., -.468], [0., 0., -.405], [0., 0., -.475]])
        self.assertTrue(module.obstacle_mask(points, plane, tolerance=.025).all())
        expected = np.array([False, False, True, True])
        np.testing.assert_array_equal(module.obstacle_mask(points, plane, tolerance=.030), expected)
        for mode in (False, True):
            keep, recovered, _ = module.classify_ground_boundary(points, plane, tolerance=.030, local_depression=mode)
            np.testing.assert_array_equal(keep, expected)
            self.assertFalse(recovered.any(), 'base-band removal must not be reported as local recovery')

if __name__ == '__main__': unittest.main()
