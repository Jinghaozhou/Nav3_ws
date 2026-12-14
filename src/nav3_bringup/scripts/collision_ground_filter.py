#!/usr/bin/env python3
"""Separate a validated, locally tracked flat support plane from obstacles."""
import json
import math
from copy import deepcopy

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rcl_interfaces.msg import ParameterDescriptor
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


def fit_floor(points, robot, minimum=120, fit_radius=4.0):
    """Return z=ax+by+c only for a broad, gravity-aligned support surface."""
    points = np.asarray(points, dtype=float)
    robot = np.asarray(robot, dtype=float)
    if not math.isfinite(fit_radius) or fit_radius <= 0:
        raise ValueError('Floor fit radius must be finite and positive')
    select = (np.isfinite(points).all(axis=1)
              & (np.linalg.norm(points[:, :2]-robot[:2], axis=1) < fit_radius)
              & (points[:, 2] > robot[2]-.65) & (points[:, 2] < robot[2]-.30))
    candidates = points[select]
    if len(candidates) < minimum:
        raise ValueError('Insufficient support-plane points')
    design = np.c_[candidates[:, :2], np.ones(len(candidates))]
    rng = np.random.default_rng(42)
    best = None
    for _ in range(100):
        ids = rng.choice(len(candidates), 3, replace=False)
        if abs(np.linalg.det(design[ids])) < 1e-5:
            continue
        plane = np.linalg.solve(design[ids], candidates[ids, 2])
        if np.linalg.norm(plane[:2]) > math.tan(math.radians(5)):
            continue
        if abs(np.dot(np.r_[robot[:2], 1.], plane)-(robot[2]-.44)) > .10:
            continue
        inliers = np.abs(design@plane-candidates[:, 2]) < .0125
        if best is None or inliers.sum() > best.sum():
            best = inliers
    if best is None or best.sum() < minimum or best.mean() < .60:
        raise ValueError('No dominant floor plane')
    floor = candidates[best]
    if np.any(np.ptp(floor[:, :2], axis=0) < 1.5):
        raise ValueError('Floor support does not span both horizontal axes')
    plane = np.linalg.lstsq(design[best], floor[:, 2], rcond=None)[0]
    residual = design[best]@plane-floor[:, 2]
    if np.linalg.norm(plane[:2]) > math.tan(math.radians(5)) or np.sqrt(np.mean(residual**2)) > .01:
        raise ValueError('Floor fit is tilted or inconsistent')
    return plane


def obstacle_mask(points, plane, tolerance=.025):
    return np.abs(points[:, 2]-(points[:, :2]@plane[:2]+plane[2])) > tolerance


def classify_ground_boundary(points, plane, tolerance=.025, local_depression=False):
    """Refine borderline points only inside a locally supported floor patch.

    Keep the original floor band. A wider *search* band is not a wider removal
    band: positive returns must lie on a locally fitted surface; negative
    returns also need surrounding floor and must not form a depression patch.
    Unsupported points remain obstacles, including floor edges and drop-offs.
    """
    points = np.asarray(points, dtype=float)
    plane = np.asarray(plane, dtype=float)
    if (points.ndim != 2 or points.shape[1] != 3 or plane.shape != (3,)
            or not np.isfinite(points).all() or not np.isfinite(plane).all()
            or not math.isfinite(tolerance) or not 0 < tolerance <= .030):
        raise ValueError('Invalid ground-boundary input')
    residual = points[:, 2]-(points[:, :2]@plane[:2]+plane[2])
    keep = np.abs(residual) > tolerance
    recovered = np.zeros(len(points), dtype=bool)
    # This is bounded to near-ground data, never a general cloud outlier filter.
    candidates = np.flatnonzero(keep & (np.abs(residual) < .05))
    seeds = np.flatnonzero(~keep)
    radius = .30
    buckets = {}
    for index in seeds:
        key = tuple(np.floor(points[index, :2]/radius).astype(int))
        buckets.setdefault(key, []).append(index)
    # Coherent shallow depressions are retained even beside supported ground.
    below = np.flatnonzero(residual < -tolerance)
    negative_buckets = {}
    for index in below:
        key = tuple(np.floor(points[index, :2]/radius).astype(int))
        negative_buckets.setdefault(key, []).append(index)

    def nearby(index, table, distance):
        cell = np.floor(points[index, :2]/radius).astype(int)
        indices = [i for dx in (-1, 0, 1) for dy in (-1, 0, 1)
                   for i in table.get((cell[0]+dx, cell[1]+dy), ())]
        indices = np.asarray(indices, dtype=int)
        return indices[np.linalg.norm(points[indices, :2]-points[index, :2], axis=1) <= distance]

    rejected = {key: 0 for key in ('support', 'coverage', 'local_fit', 'local_height', 'depression')}
    for index in candidates:
        neighbors = nearby(index, buckets, radius)
        if len(neighbors) < 8:
            rejected['support'] += 1
            continue
        xy = points[neighbors, :2]-points[index, :2]
        # An edge/line or one-sided ground must not authorize removal.
        quadrants = (xy[:, 0] >= 0).astype(int)*2+(xy[:, 1] >= 0)
        if len(np.unique(quadrants)) < 4 or np.linalg.eigvalsh(xy.T@xy/len(xy))[0] < .001:
            rejected['coverage'] += 1
            continue
        design = np.c_[xy, np.ones(len(xy))]
        local = np.linalg.lstsq(design, points[neighbors, 2], rcond=None)[0]
        errors = points[neighbors, 2]-design@local
        if np.linalg.norm(local[:2]) > math.tan(math.radians(5)) or np.sqrt(np.mean(errors**2)) > .008:
            rejected['local_fit'] += 1
            continue
        local_height = points[index, 2]-local[2]
        if residual[index] > 0:
            # A raised return is not noise merely because it is isolated.
            on_floor = abs(local_height) <= .0125
        else:
            # Retain a coherent depression, and never extrapolate over a hole.
            peers = nearby(index, negative_buckets, .12)
            depressed_count = len(peers)
            if local_depression:
                # The surrounding, original-band seeds have already passed
                # coverage and plane-quality checks. A global model offset
                # alone must not turn a continuous local floor into a hole.
                peer_height = points[peers, 2] - (
                    (points[peers, :2] - points[index, :2]) @ local[:2] + local[2])
                depressed_count = int(np.count_nonzero(peer_height < -.0125))
            # The base band is configurable, but do not silently widen this
            # separate local-height/depression protection with it.
            on_floor = depressed_count < 3 and -.025 <= local_height <= .0125
            if depressed_count >= 3:
                rejected['depression'] += 1
                continue
        if on_floor:
            keep[index] = False
            recovered[index] = True
        else:
            rejected['local_height'] += 1
    return keep, recovered, {
        'boundary_candidates': int(len(candidates)),
        'boundary_recovered': int(recovered.sum()),
        'boundary_recovered_above': int((recovered & (residual > 0)).sum()),
        'boundary_recovered_below': int((recovered & (residual < 0)).sum()),
        'boundary_retained': int((keep & (np.abs(residual) < .05)).sum()),
        'boundary_rejection_counts': rejected,
    }


def track_floor(previous, candidate, robot):
    # Compare predictions locally, not the intercept at an increasingly distant
    # odometry origin. Abrupt changes fail closed; accepted changes are smoothed.
    xy = np.asarray(robot)[:2]+np.array([[0, 0], [1, 0], [-1, 0], [0, 1], [0, -1]])
    changes = np.c_[xy, np.ones(5)]@(candidate-previous)
    if np.max(np.abs(changes)) > .025:
        raise ValueError('Local support plane changed abruptly')
    return .8*previous+.2*candidate


def transform_xyz(points, transform):
    t = transform.transform.translation
    q = transform.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    rotation = np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                         [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                         [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])
    return points@rotation.T+np.array([t.x, t.y, t.z])


class GroundFilter(Node):
    def __init__(self, **kwargs):
        super().__init__('collision_ground_filter', **kwargs)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.floor_reference_frame = self.declare_parameter('floor_reference_frame', 'base_link').value
        self.declare_parameter('floor_fit_radius', 4.0)
        self.ground_band_m = self.declare_parameter(
            'ground_band_m', .030, ParameterDescriptor(read_only=True)).value
        if not math.isfinite(self.ground_band_m) or not 0 < self.ground_band_m <= .030:
            raise ValueError('ground_band_m must be finite and within (0, 0.030] metres')
        self.boundary_refinement_enabled = self.declare_parameter(
            'boundary_refinement_enabled', False,
            ParameterDescriptor(read_only=True)).value
        self.local_depression_enabled = self.declare_parameter(
            'local_depression_enabled', False,
            ParameterDescriptor(read_only=True)).value
        if self.local_depression_enabled and not self.boundary_refinement_enabled:
            raise ValueError('local_depression_enabled requires boundary_refinement_enabled')
        self.plane = None
        self.confirmations = []
        self.last_warning = 0
        self.frames = 0
        self.qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
        self.publisher = self.create_publisher(PointCloud2, '/fast_lio/collision_obstacles', self.qos)
        self.recovered_publisher = self.create_publisher(
            PointCloud2, '/fast_lio/ground_boundary_recovered', self.qos)
        self.status = self.create_publisher(String, '/fast_lio/ground_filter_status', 10)
        self.subscription = self.create_subscription(PointCloud2, '/fast_lio/collision_map', self.on_cloud, self.qos)

    def on_cloud(self, message):
        try:
            stamp = Time.from_msg(message.header.stamp)
            tf = self.buffer.lookup_transform('nav_odom', message.header.frame_id, stamp,
                                              timeout=Duration(seconds=.03))
            base = self.buffer.lookup_transform('nav_odom', self.floor_reference_frame, stamp,
                                                timeout=Duration(seconds=.03))
            translation = base.transform.translation
            robot = np.array([translation.x, translation.y, translation.z])
            data = point_cloud2.read_points_numpy(message, field_names=('x', 'y', 'z'), skip_nans=True)
            points = transform_xyz(np.asarray(data, dtype=float), tf)
            fit_radius = self.get_parameter('floor_fit_radius').value
            if self.plane is None:
                plane = fit_floor(points, robot, fit_radius=fit_radius)
                if self.confirmations and np.max(np.abs(plane-self.confirmations[-1])) > .01:
                    self.confirmations.clear()
                self.confirmations.append(plane)
                if len(self.confirmations) < 3:
                    return
                self.plane = np.median(self.confirmations, axis=0)
                self.get_logger().info(f'Initialized nav_odom floor z=ax+by+c: {self.plane.tolist()}; separation band={self.ground_band_m:.3f} m')
            else:
                try:
                    candidate = fit_floor(points, robot, fit_radius=fit_radius)
                except ValueError:
                    # Clutter may prevent a new dominant fit. Keep the previous
                    # model only if it still has live support below.
                    candidate = None
                if candidate is not None:
                    self.plane = track_floor(self.plane, candidate, robot)
            # Missing live support suppresses this snapshot. Elevated points
            # are never filtered as outliers, even when model updates pause.
            residual = points[:, 2]-(points[:, :2]@self.plane[:2]+self.plane[2])
            if np.count_nonzero(np.abs(residual) <= self.ground_band_m) < 120:
                raise ValueError('Fixed floor plane no longer has sufficient live support')
            if self.boundary_refinement_enabled:
                keep, recovered, diagnostics = classify_ground_boundary(
                    points, self.plane, tolerance=self.ground_band_m,
                    local_depression=self.local_depression_enabled)
            else:
                # Ablation: exactly the original support-plane band, with no
                # local neighborhood classification or extra point removal.
                keep = obstacle_mask(points, self.plane, tolerance=self.ground_band_m)
                recovered = np.zeros(len(points), dtype=bool)
                count = int((keep & (np.abs(residual) < .05)).sum())
                diagnostics = {
                    'boundary_candidates': count, 'boundary_recovered': 0,
                    'boundary_recovered_above': 0, 'boundary_recovered_below': 0,
                    'boundary_retained': count,
                }
            header = deepcopy(message.header)
            header.frame_id = 'nav_odom'
            output = point_cloud2.create_cloud_xyz32(header, points[keep].astype(np.float32))
            self.publisher.publish(output)
            # Preserve the acquisition stamp and publish empty clouds to clear
            # previous diagnostics. These points never authorize robot motion.
            self.recovered_publisher.publish(point_cloud2.create_cloud_xyz32(
                header, points[recovered].astype(np.float32)))
            self.frames += 1
            if self.frames % 5 == 0:
                self.status.publish(String(data=json.dumps({'plane': self.plane.tolist(),
                    'input': len(points), 'ground': int((~keep).sum()), 'obstacles': int(keep.sum()),
                    'filter_version': 3, 'cloud_stamp_ns': stamp.nanoseconds,
                    'boundary_refinement_enabled': self.boundary_refinement_enabled,
                    'boundary_evaluated': self.boundary_refinement_enabled,
                    'local_depression_enabled': self.local_depression_enabled,
                    'ground_band_m': self.ground_band_m, **diagnostics})))
        except Exception as error:
            now = self.get_clock().now().nanoseconds
            if now-self.last_warning > 2_000_000_000:
                self.get_logger().warning(f'No filtered collision snapshot: {error}')
                self.last_warning = now


def main():
    rclpy.init()
    node = GroundFilter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
