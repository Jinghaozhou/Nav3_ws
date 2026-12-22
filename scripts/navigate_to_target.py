#!/usr/bin/env python3
"""Validate a map goal with PCT, then navigate with cancellation and route bounds."""
import argparse
import json
import math
from pathlib import Path
import signal
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from nav3_navigation_manager.action import NavigateToPose
from pct_planner_interfaces.srv import Plan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from motion_confirmation import confirm_motion, validate_confirmed_pose
from navigation_goal import DEFAULT_GOAL_FILE, load_map_goal, load_test_conditions, validate_test_start


def distance_to_route(point, route):
    distances = []
    for start, end in zip(route, route[1:]):
        delta = [end[i] - start[i] for i in range(2)]
        norm = sum(v*v for v in delta)
        fraction = max(0., min(1., sum((point[i]-start[i])*delta[i]
                                     for i in range(2))/norm)) if norm else 0.
        distances.append(math.hypot(*(point[i]-start[i]-fraction*delta[i]
                                      for i in range(2))))
    return min(distances) if distances else math.dist(point[:2], route[0][:2])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    destination = parser.add_mutually_exclusive_group()
    destination.add_argument('--target', type=float, nargs=3, help='Explicit map XYZ override')
    destination.add_argument('--goal-file', type=Path, default=DEFAULT_GOAL_FILE,
                             help='Fixed map goal YAML (default: repository space_10 goal)')
    parser.add_argument('--timeout', type=float, default=180.)
    parser.add_argument('--max-route-length',type=float,default=20.,
                        help='Preflight route limit in metres, 0 < limit <= 20 (short comparison: 1.5)')
    parser.add_argument('--check-only', action='store_true', help='Plan without sending an action goal')
    parser.add_argument('--output', type=Path, required=True, help='New JSON result file')
    args = parser.parse_args()
    goal_source = 'command_line'
    test_conditions=None
    if args.target is None:
        try:
            args.target = load_map_goal(args.goal_file)
            test_conditions=load_test_conditions(args.goal_file)
        except ValueError as error:
            parser.error(str(error))
        goal_source = str(args.goal_file.expanduser().resolve())
    if not all(math.isfinite(v) for v in [*args.target, args.timeout]) or args.timeout <= 0:
        parser.error('Target and positive timeout must be finite')
    if not math.isfinite(args.max_route_length) or not 0<args.max_route_length<=20:
        parser.error('Require 0 < max-route-length <= 20 metres')
    if test_conditions:
        args.max_route_length=min(args.max_route_length,test_conditions['max_route_length_m'])
        if args.max_route_length<test_conditions['min_route_length_m']:
            parser.error('Selected route limit is below the fixed test minimum')
    if args.output.exists():
        parser.error('Output already exists')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    stopped = [False]
    old = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    for sig in old:
        signal.signal(sig, lambda *_: stopped.__setitem__(0, True))
    node = rclpy.create_node('nav3_map_target_client')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    state = ['']
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    subscription = node.create_subscription(String, '/nav3/navigation_state',
                                             lambda m: state.__setitem__(0, m.data), qos)
    planner = node.create_client(Plan, '/pct/plan')
    action = ActionClient(node, NavigateToPose, '/nav3/navigate_to_pose')
    accepted = handle = result = None
    record = {'target': args.target, 'frame_id': 'map', 'goal_source': goal_source,
              'check_only': args.check_only, 'feedback': [],'max_route_length_m':args.max_route_length,
              'test_conditions':test_conditions}
    print(json.dumps({'frame_id': 'map', 'target': args.target, 'goal_source': goal_source},
                     ensure_ascii=False), flush=True)

    def pump(predicate, seconds, during_cleanup=False):
        end = time.monotonic()+seconds
        while rclpy.ok() and (during_cleanup or not stopped[0]) and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
            if predicate():
                return True
        return False

    def current():
        transform = buffer.lookup_transform('map', 'base_link', Time())
        stamp = transform.header.stamp
        age = (node.get_clock().now().nanoseconds-stamp.sec*10**9-stamp.nanosec)/1e9
        if not -.1 <= age <= .5:
            raise RuntimeError(f'Robot TF is stale: {age:.3f}s')
        p = transform.transform.translation
        return transform, [p.x, p.y, p.z]

    def feedback(message):
        f = message.feedback
        p = f.current_pose.pose.position
        row = {'time': time.time(), 'phase': f.phase, 'detail': f.detail,
               'distance_remaining': f.distance_remaining, 'position': [p.x, p.y, p.z]}
        record['feedback'].append(row)
        if len(record['feedback']) == 1 or row['time']-record.get('last_print', 0) >= 1:
            print(json.dumps(row, ensure_ascii=False), flush=True)
            record['last_print'] = row['time']

    readiness_error = ['']

    def ready_for_preview():
        if state[0] != 'READY' or not planner.service_is_ready():
            return False
        try:
            current()
            return True
        except Exception as error:
            # Discovery can deliver queued TF before current samples. Keep
            # processing callbacks within the existing readiness timeout.
            readiness_error[0] = str(error)
            return False

    try:
        if not pump(ready_for_preview, 45):
            raise RuntimeError('Navigation did not become READY with fresh TF: '+
                               state[0]+'; '+readiness_error[0])
        transform, start = current()
        record['start'] = start
        validate_test_start(start,test_conditions)
        request = Plan.Request()
        for message, xyz in [(request.start, start), (request.goal, args.target)]:
            message.header.frame_id = 'map'
            message.header.stamp = node.get_clock().now().to_msg()
            message.pose.position.x, message.pose.position.y, message.pose.position.z = xyz
            message.pose.orientation.w = 1.
        planned = planner.call_async(request)
        if not pump(planned.done, 30):
            raise RuntimeError('PCT preflight timed out')
        plan = planned.result()
        if not plan.success or not plan.path.poses or plan.path.header.frame_id != 'map':
            raise RuntimeError('PCT preflight failed: '+plan.message)
        route = [[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in plan.path.poses]
        if not all(math.isfinite(v) for point in route for v in point):
            raise RuntimeError('PCT returned nonfinite points')
        if math.dist(route[0], start) > .5 or math.dist(route[-1], args.target) > .25:
            raise RuntimeError('PCT endpoints differ from the robot or requested goal')
        route = [start, *route, args.target]
        length = sum(math.dist(a, b) for a, b in zip(route, route[1:]))
        if length > args.max_route_length:
            raise RuntimeError(f'Route exceeds the selected limit of {args.max_route_length:g} metres')
        if test_conditions and length<test_conditions['min_route_length_m']:
            raise RuntimeError('Route is shorter than the fixed test minimum; restore the starting region')
        record.update({'route': route, 'length': length, 'plan_message': plan.message})
        print(json.dumps({'start': start, 'target': args.target, 'length': length,
                          'plan_message': plan.message}), flush=True)
        if args.check_only:
            record['preflight_success'] = True
            return 0
        if stopped[0] or not action.wait_for_server(timeout_sec=5):
            raise RuntimeError('Interrupted or navigation action unavailable')
        q = transform.transform.rotation
        preview_yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        confirm_motion(lambda timeout: rclpy.spin_once(node, timeout_sec=timeout), lambda: stopped[0])
        record['operator_confirmed'] = True
        current_transform, current_position = current()
        cq = current_transform.transform.rotation
        confirmed_yaw = math.atan2(2*(cq.w*cq.z+cq.x*cq.y), 1-2*(cq.y*cq.y+cq.z*cq.z))
        validate_confirmed_pose(start, preview_yaw, current_position, confirmed_yaw, state[0] == 'READY')
        validate_test_start(current_position,test_conditions)
        if stopped[0]:
            raise RuntimeError('操作者已中断，未发送导航目标。')
        goal = NavigateToPose.Goal()
        goal.target = request.goal
        goal.target.header.stamp = node.get_clock().now().to_msg()
        q = current_transform.transform.rotation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        for point in reversed(route[:-1]):
            dx, dy = route[-1][0]-point[0], route[-1][1]-point[1]
            if math.hypot(dx, dy) > .1:
                yaw = math.atan2(dy, dx)
                break
        goal.target.pose.orientation.z = math.sin(yaw/2)
        goal.target.pose.orientation.w = math.cos(yaw/2)
        accepted = action.send_goal_async(goal, feedback_callback=feedback)
        if not pump(accepted.done, 5):
            raise RuntimeError('Goal acceptance timed out or interrupted')
        handle = accepted.result()
        if not handle.accepted:
            raise RuntimeError('Navigation goal rejected')
        result = handle.get_result_async()
        deadline = time.monotonic()+args.timeout
        while rclpy.ok() and not stopped[0] and not result.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            _, position = current()
            if distance_to_route(position, route) > .8:
                raise RuntimeError('Robot left the validated route corridor')
            if math.dist(position, start) > length+1:
                raise RuntimeError('Robot exceeded the route extent')
        if not result.done():
            raise RuntimeError('Interrupted' if stopped[0] else 'Navigation timed out')
        response = result.result()
        record['result'] = {'status': response.status, 'success': response.result.success,
                            'message': response.result.message}
        print(json.dumps(record['result'], ensure_ascii=False), flush=True)
        return 0 if response.status == 4 and response.result.success else 1
    except (Exception, KeyboardInterrupt) as error:
        record['error'] = str(error)
        print(str(error), flush=True)
        return 1
    finally:
        if handle is None and accepted is not None:
            if pump(accepted.done, 3, during_cleanup=True):
                handle = accepted.result()
        if handle and handle.accepted and (result is None or not result.done()):
            cancel = handle.cancel_goal_async()
            record['cancel_response_received'] = pump(cancel.done, 3, during_cleanup=True)
            if record['cancel_response_received']:
                record['cancel_accepted'] = bool(cancel.result().goals_canceling)
        record.pop('last_print', None)
        args.output.write_text(json.dumps(record, ensure_ascii=False, indent=2))
        node.destroy_node()
        rclpy.try_shutdown()
        for sig, handler in old.items():
            signal.signal(sig, handler)


if __name__ == '__main__':
    raise SystemExit(main())
