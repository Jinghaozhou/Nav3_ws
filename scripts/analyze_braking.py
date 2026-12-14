#!/usr/bin/env python3
"""Offline stop-trial estimates from completed ROS bags; never connects to hardware."""
import argparse
import bisect
import json
import math
from pathlib import Path
import sqlite3
import statistics


def estimate_trials(poses, commands, speed_limit=.75, minimum_trials=3):
    poses = sorted(poses)
    commands = sorted(commands)
    velocities = []
    for a, b in zip(poses, poses[1:]):
        dt = b[0]-a[0]
        if not .01 <= dt <= .3:
            velocities.append((b[0], math.inf, 0., 0., False))
            continue
        vx, vy = (b[1]-a[1])/dt, (b[2]-a[2])/dt
        speed = math.hypot(vx, vy)
        velocities.append((b[0], speed, vx, vy, speed <= speed_limit*3+.5))
    times = [row[0] for row in velocities]
    trials = []
    for previous, command in zip(commands, commands[1:]):
        # All-axis zero is a stop request; turning-in-place is not a stop trial.
        if math.hypot(*previous[1:3]) < .15 or sum(abs(v) for v in command[1:]) > 1e-6:
            continue
        stop = command[0]
        before = [v for v in velocities if stop-.35 <= v[0] <= stop and v[4]]
        if len(before) < 2:
            continue
        initial = statistics.median(v[1] for v in before)
        if initial < .15:
            continue
        after = velocities[bisect.bisect_left(times, stop):]
        settled = []
        resumed = next((v[0] for v in commands if v[0] > stop and sum(abs(x) for x in v[1:]) > 1e-6), math.inf)
        result = {'stop_request_time': stop, 'initial_speed_mps': initial, 'valid': False}
        for v in after:
            if v[0] >= resumed or v[0]-stop > 5.:
                break
            if not v[4]:
                result['reason'] = 'Odometry discontinuity during stopping'
                break
            settled = settled+[v] if v[1] <= .1 else []
            if len(settled) >= 3:
                # Include all settling samples and one odometry sample of timing uncertainty.
                duration = v[0]-stop+.1
                result.update(valid=True, stop_time_upper_sec=duration,
                              effective_deceleration_mps2=initial/duration,
                              reason='Three consecutive position-difference speeds <=0.1 m/s')
                break
        if not result['valid'] and 'reason' not in result:
            result['reason'] = 'Insufficient uninterrupted settling samples'
        trials.append(result)
    valid = [r for r in trials if r['valid']]
    covered = bool(valid) and max(r['initial_speed_mps'] for r in valid) >= speed_limit*.95
    usable = len(valid) >= minimum_trials and covered
    return {'trials': trials, 'valid_trial_count': len(valid), 'required_trial_count': minimum_trials,
            'speed_limit_mps': speed_limit, 'tested_speed_covers_limit': covered,
            'calibration_usable': usable,
            'suggested_deceleration_mps2': min(r['effective_deceleration_mps2'] for r in valid)*.7 if usable else None,
            'configuration_changed': False,
            'measurement_source': 'Continuous odometry XY position differences, not odometry twist',
            'limitations': ['Requires independent SDK/field verification before applying to the robot.',
                            'Single trials or trials below the configured speed limit do not authorize reducing reserves.']}


def read_bag(directory):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    poses, commands = [], []
    types = {}
    for db in sorted(Path(directory).glob('*.db3')):
        connection = sqlite3.connect(db.resolve().as_uri()+'?mode=ro', uri=True)
        try:
            for topic, kind, stamp, data in connection.execute(
                    'SELECT topics.name,topics.type,messages.timestamp,messages.data FROM messages '
                    'JOIN topics ON messages.topic_id=topics.id WHERE topics.name IN (?,?) ORDER BY messages.timestamp',
                    ('/fast_lio/odom', '/cmd_vel')):
                if kind not in types:
                    types[kind] = get_message(kind)
                m = deserialize_message(data, types[kind])
                if topic == '/fast_lio/odom':
                    p = m.pose.pose.position
                    poses.append((m.header.stamp.sec+m.header.stamp.nanosec/1e9, p.x, p.y))
                else:
                    commands.append((stamp/1e9, m.linear.x, m.linear.y, m.angular.z))
        finally:
            connection.close()
    return poses, commands


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag', type=Path, action='append', required=True)
    parser.add_argument('--speed-limit', type=float, default=.75)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if not math.isfinite(args.speed_limit) or args.speed_limit <= 0 or args.output.exists():
        parser.error('Require positive finite speed limit and a new output file')
    poses, commands = [], []
    for directory in args.bag:
        if not (directory/'metadata.yaml').is_file():
            parser.error('Require completed bag with metadata.yaml: '+str(directory))
        p, c = read_bag(directory)
        poses.extend(p); commands.extend(c)
    report = estimate_trials(poses, commands, args.speed_limit)
    report['bags'] = [str(p.resolve()) for p in args.bag]
    report['limitations'].append('Position is measured at the odometry child frame; rotating reference-point offsets can affect estimates.')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2))
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
