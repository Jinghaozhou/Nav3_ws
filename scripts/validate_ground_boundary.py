#!/usr/bin/env python3
"""Offline archived-cloud/TF validation. No SDK, action goals or bag playback.

ROS publishers are replaced by in-memory collectors before processing. Both
nodes run in isolated domain 97 and receive only archived TF and collision maps.
The before-file must be a saved copy of the old ground filter for comparison.
"""
import argparse
import copy
import csv
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import sqlite3
import time

import numpy as np
import rclpy
from rclpy.parameter import Parameter
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

ROOT = Path(__file__).resolve().parents[1]


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Capture:
    def __init__(self):
        self.value = None

    def publish(self, value):
        self.value = value


def ns(message):
    return message.header.stamp.sec*10**9+message.header.stamp.nanosec


def xyz(message):
    fields = {v.name: v.offset for v in message.fields}
    dtype = np.dtype({'names': ['x', 'y', 'z'], 'formats': ['<f4']*3,
                      'offsets': [fields[k] for k in ('x', 'y', 'z')],
                      'itemsize': message.point_step})
    data = np.ndarray((message.height, message.width), dtype=dtype,
                      buffer=message.data, strides=(message.row_step, message.point_step)).ravel()
    return np.column_stack([data[k] for k in ('x', 'y', 'z')])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--before-file', type=Path, required=True)
    parser.add_argument('--bag', action='append', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    os.environ['ROS_DOMAIN_ID'] = '97'
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    before = load(args.before_file, 'before_ground_filter')
    after_path = ROOT/'src/nav3_bringup/scripts/collision_ground_filter.py'
    after = load(after_path, 'after_ground_filter')
    last_diagnostics = {}
    classify = after.classify_ground_boundary

    def observe(*values):
        result = classify(*values)
        last_diagnostics.clear()
        last_diagnostics.update(result[2])
        return result

    after.classify_ground_boundary = observe
    rclpy.init()
    summaries = []
    columns = ['bag', 'phase', 'stamp_ns', 'old_points', 'new_points', 'recovered',
               'before_recovered', 'point_delta_after_minus_before',
               'recovered_above', 'recovered_below', 'old_ms', 'new_ms', 'plane_equal']
    stream = (args.output/'frames.csv').open('w', newline='')
    writer = csv.DictWriter(stream, fieldnames=columns)
    writer.writeheader()
    try:
        for bag in args.bag:
            bag = bag.resolve()
            assert (bag/'metadata.yaml').exists(), 'Only closed bags are accepted'
            session = ROOT/'log'/bag.name
            motion = float('inf')
            motion_end = float('inf')
            if (session/'analysis.json').exists():
                analysis = json.loads((session/'analysis.json').read_text())
                motion, motion_end = analysis['first_nonzero'], analysis['ros_zero_at']
            nodes = [before.GroundFilter(), after.GroundFilter()]
            for node in nodes:
                node.floor_reference_frame = 'imu_link'
                node.set_parameters([Parameter('floor_fit_radius', value=3.)])
                node.publisher = Capture()
                node.status = Capture()
                if hasattr(node, 'recovered_publisher'):
                    node.recovered_publisher = Capture()
            rows = []
            seen = 0
            snapshots = []
            started = time.perf_counter()
            try:
                for db in sorted(bag.glob('*.db3')):
                    con = sqlite3.connect('file:'+str(db)+'?mode=ro', uri=True)
                    kinds = {name: get_message(typ) for name, typ in con.execute(
                        "select name,type from topics where name in ('/tf','/tf_static','/fast_lio/collision_map')")}
                    query = """select m.timestamp,t.name,m.data from messages m join topics t on m.topic_id=t.id
                               where t.name in ('/tf','/tf_static','/fast_lio/collision_map') order by m.timestamp"""
                    for receipt, topic, data in con.execute(query):
                        message = deserialize_message(data, kinds[topic])
                        if topic.startswith('/tf'):
                            for transform in message.transforms:
                                for node in nodes:
                                    setter = node.buffer.set_transform_static if topic == '/tf_static' else node.buffer.set_transform
                                    setter(transform, 'closed_bag')
                            continue
                        seen += 1
                        original_frame = message.header.frame_id
                        for node in nodes:
                            node.publisher.value = None
                        nodes[1].recovered_publisher.value = None
                        timings = []
                        for node in nodes:
                            t = time.perf_counter()
                            node.on_cloud(copy.deepcopy(message))
                            timings.append((time.perf_counter()-t)*1000)
                        assert message.header.frame_id == original_frame
                        old, new = [node.publisher.value for node in nodes]
                        if (old is None) != (new is None):
                            raise AssertionError('Support-plane publication behavior changed')
                        if new is None:
                            continue
                        assert ns(new) == ns(old) == ns(message)
                        assert new.header.frame_id == old.header.frame_id == 'nav_odom'
                        assert np.array_equal(nodes[0].plane, nodes[1].plane)
                        recovered = nodes[1].recovered_publisher.value
                        assert recovered is not None and ns(recovered) == ns(message)
                        old_capture = getattr(nodes[0], 'recovered_publisher', None)
                        old_recovered = old_capture.value if old_capture is not None else None
                        old_recovered_count = old_recovered.width if old_recovered is not None else 0
                        # Every original obstacle above the bounded search band
                        # must remain; recovered points are always near ground.
                        recovered_points = xyz(recovered).astype(float)
                        plane = nodes[1].plane
                        residual = recovered_points[:, 2]-(recovered_points[:, :2]@plane[:2]+plane[2])
                        assert (np.abs(residual) < .050001).all()
                        phase = ('motion' if motion <= receipt/1e9 <= motion_end else
                                 'after_stop' if receipt/1e9 > motion_end else 'static')
                        row = dict(bag=bag.name, phase=phase,
                                   stamp_ns=ns(message), old_points=old.width, new_points=new.width,
                                   recovered=recovered.width,
                                   before_recovered=old_recovered_count,
                                   point_delta_after_minus_before=new.width-old.width,
                                   recovered_above=last_diagnostics.get('boundary_recovered_above', 0),
                                   recovered_below=last_diagnostics.get('boundary_recovered_below', 0),
                                   old_ms=timings[0], new_ms=timings[1], plane_equal=True)
                        assert old.width-new.width == recovered.width-old_recovered_count
                        writer.writerow(row)
                        rows.append(row)
                        is_trigger = ns(message) == 1796034274892957448
                        if (not snapshots and (recovered.width or old_recovered_count)) or is_trigger:
                            label = bag.name+('_trigger' if is_trigger else '_static')
                            np.savez_compressed(args.output/(label+'.npz'), before=xyz(old), after=xyz(new),
                                                recovered=recovered_points,
                                                before_recovered=xyz(old_recovered) if old_recovered is not None else np.empty((0, 3)),
                                                plane=plane, stamp_ns=ns(message))
                            snapshots.append(label)
                        if seen % 100 == 0:
                            stream.flush()
                            print(f'{bag.name}: {seen} input frames; {len(rows)} validated outputs', flush=True)
                    con.close()
                summary = {'bag': str(bag), 'input_frames': seen, 'output_frames': len(rows),
                           'not_published_by_both': seen-len(rows),
                           'recovered_points': sum(row['recovered'] for row in rows),
                           'before_recovered_points': sum(row['before_recovered'] for row in rows),
                           'point_delta_after_minus_before': sum(row['point_delta_after_minus_before'] for row in rows),
                           'frames_with_recovery': sum(row['recovered'] > 0 for row in rows),
                           'snapshots': snapshots, 'elapsed_sec': time.perf_counter()-started}
                for phase in ('static', 'motion', 'after_stop'):
                    selected = [r for r in rows if r['phase'] == phase]
                    if selected:
                        summary[phase] = {key: {'sum': float(sum(r[key] for r in selected)),
                                               'p95': float(np.percentile([r[key] for r in selected], 95)),
                                               'max': float(max(r[key] for r in selected))}
                                          for key in ['old_points', 'new_points', 'recovered', 'new_ms', 'old_ms']}
                        summary[phase]['frames'] = len(selected)
                summaries.append(summary)
                print(json.dumps(summary, ensure_ascii=False), flush=True)
            finally:
                for node in nodes:
                    node.destroy_node()
    finally:
        stream.close()
        rclpy.try_shutdown()
    result = {'ros_domain': 97, 'physical_driver': False, 'sdk_loaded': False, 'motion_goals': 0,
              'publishers_replaced_by_memory_collectors': True,
              'header_stamps_preserved': True, 'floor_models_equal': True,
              'after_boundary_refinement_default': False,
              'before_sha256': hashlib.sha256(args.before_file.read_bytes()).hexdigest(),
              'after_sha256': hashlib.sha256(after_path.read_bytes()).hexdigest(), 'bags': summaries}
    (args.output/'result.json').write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
