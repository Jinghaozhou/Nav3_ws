#!/usr/bin/env python3
"""Opt-in, concurrent, read-only diagnosis after a recorded startup or preflight failure."""
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import select
import shutil
import subprocess
import sys
import tempfile
import time

ROOT = Path(__file__).resolve().parents[1]


def result(name, passed, reason, **details):
    return dict(name=name, passed=bool(passed), reason=reason, details=details)


def failure_from_line(line, startup_complete=False):
    if startup_complete:
        return None
    if '节点未就绪，缺少' in line or 'process has died' in line or '[ERROR] [launch]:' in line:
        return line.strip()[-2000:]
    return None


def confirm_diagnostics(stream=None, output=None, cancelled=lambda: False, timeout=120):
    stream = sys.stdin if stream is None else stream
    output = sys.stdout if output is None else output
    print('启动或目标预检失败。是否启用一次并行只读诊断？输入“启动诊断”执行，其他输入或超时跳过：',
          file=output, flush=True)
    if not stream.isatty():
        return False
    deadline = time.monotonic() + timeout
    while not cancelled() and time.monotonic() < deadline:
        if select.select([stream], [], [], min(.1, max(0., deadline-time.monotonic())))[0]:
            answer = stream.readline().strip()
            return answer == '启动诊断' and not cancelled()
    return False


def check_host(root, _timeout, _launch_args):
    usage = shutil.disk_usage(root)
    passed = usage.free >= 2 * 1024**3
    return [result('主机存储', passed,
                   f'剩余磁盘 {usage.free/1024**3:.2f} GiB' + ('' if passed else '，不足2 GiB'),
                   free_bytes=usage.free, load_average=os.getloadavg())]


def check_network(_root, timeout, launch_args):
    if launch_args.get('driver') == 'false' or launch_args.get('use_sim_time') == 'true':
        return [result('设备网络', True, '离线/仿真启动：不检查实体设备网络', skipped=True)]
    hosts = [('Go2', '192.168.123.161'), ('MID360', '192.168.1.134')]
    def probe(item):
        label, address = item
        try:
            run = subprocess.run(['ping', '-n', '-c', '1', '-W', '1', address],
                                 capture_output=True, text=True, timeout=min(timeout, 3))
            return result(label+'通信', run.returncode == 0,
                          f'{address} ' + ('可达' if run.returncode == 0 else '不可达；检查供电、网线、网段'),
                          address=address, output=(run.stdout+run.stderr)[-1500:])
        except (OSError, subprocess.TimeoutExpired) as error:
            return result(label+'通信', False, str(error), address=address)
    with ThreadPoolExecutor(max_workers=2) as pool:
        return list(pool.map(probe, hosts))


def check_configuration(root, _timeout, launch_args):
    import yaml
    files = [root/'scripts/source_env.bash', root/'install/local_setup.bash']
    if launch_args.get('scan_override_config'):
        files.append(Path(launch_args['scan_override_config']).expanduser())
    if launch_args.get('chassis_config'):
        files.append(Path(launch_args['chassis_config']).expanduser())
    rows = []
    for file in files:
        if not file.is_file():
            rows.append(result('配置 '+file.name, False, f'文件不存在：{file}'))
            continue
        if file.suffix in ('.yaml', '.yml'):
            try:
                config = yaml.safe_load(file.read_text())
                if not isinstance(config, dict):
                    raise ValueError('YAML顶层必须为映射')
                rows.append(result('配置 '+file.name, True, f'YAML可读取：{file}'))
            except (OSError, ValueError, yaml.YAMLError) as error:
                rows.append(result('配置 '+file.name, False, str(error)))
        else:
            rows.append(result('配置 '+file.name, True, f'文件存在：{file}'))
    return rows


def collect_ros(timeout, launch_args):
    """Read current state concurrently; no publishers, Actions or planning requests."""
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from rcl_interfaces.srv import GetParameters, ListParameters
    from sensor_msgs.msg import PointCloud2, Imu
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Bool, String
    from scan_planner_msgs.msg import PlannerStatus
    from tf2_ros import Buffer, TransformListener
    rclpy.init()
    node = rclpy.create_node('nav3_opt_in_startup_diagnostics')
    buffer = Buffer(); listener = TransformListener(buffer, node)
    latest = {}; subscriptions = []; started = time.monotonic(); requests = {}; clients = []
    latch = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL)
    sensor = [('/lidar_points', PointCloud2, 1.5), ('/imu', Imu, .5),
              ('/fast_lio/odom', Odometry, .5), ('/fast_lio/collision_obstacles', PointCloud2, 1.5)]
    if launch_args.get('scan_ground_filter', 'false') != 'true':
        sensor[-1] = ('/fast_lio/local_map', PointCloud2, 1.5)
    definitions = [(topic, cls, qos_profile_sensor_data) for topic, cls, _ in sensor]
    definitions += [('/localization/navigation_allowed', Bool, 1),
                    ('/nav3/navigation_state', String, latch),
                    ('/scan_planner/status', PlannerStatus, latch)]
    for topic, cls, qos in definitions:
        if topic == '/lidar_points':
            continue  # Select the actual driver message type after DDS discovery.
        def receive(message, key=topic):
            latest[key] = (time.monotonic(), message)
        subscriptions.append(node.create_subscription(cls, topic, receive, qos))
    import yaml
    expected_values = {}
    config_files = [ROOT/'modules/Nav3_Local_Planner_ws/src/scan_planner/config/planner.yaml',
                    ROOT/'modules/Nav3_Local_Planner_ws/src/scan_planner/config/controller.yaml']
    if launch_args.get('scan_override_config'):
        config_files.append(Path(launch_args['scan_override_config']).expanduser())
    for file in config_files:
        if file.is_file():
            expected_values.update((yaml.safe_load(file.read_text()) or {}).get('/**', {}).get('ros__parameters', {}))
    parameters = {
        '/scan_planner': ['check_local_collision', 'require_localization_permission',
                          'require_task_heartbeat', 'trajectory_lease', 'planner.max_velocity',
                          'planner.max_acceleration', 'use_sim_time'],
        '/scan_controller': ['controller.max_vx', 'controller.max_vy', 'controller.max_yaw_rate'],
        '/localization/navigation_localizer': ['navigation_permission.allow_after_initialization'],
    }
    if launch_args.get('chassis') == 'true':
        parameters['/go2_cmd_vel_bridge'] = ['max_vx', 'max_vy', 'max_vyaw', 'dry_run']
    for target, names in parameters.items():
        for kind, service in [('values', GetParameters), ('names', ListParameters)]:
            client = node.create_client(service, target+('/get_parameters' if kind == 'values' else '/list_parameters'))
            clients.append(client); requests[target, kind] = [client, names, None]
    raw_subscribed = False
    raw_types = []
    try:
        while time.monotonic()-started < timeout:
            rclpy.spin_once(node, timeout_sec=.03)
            if not raw_subscribed:
                raw_types = dict(node.get_topic_names_and_types()).get('/lidar_points', [])
                raw_class = None
                if 'livox_ros_driver2/msg/CustomMsg' in raw_types:
                    from livox_ros_driver2.msg import CustomMsg
                    raw_class = CustomMsg
                elif 'sensor_msgs/msg/PointCloud2' in raw_types:
                    raw_class = PointCloud2
                if raw_class is not None:
                    subscriptions.append(node.create_subscription(raw_class, '/lidar_points',
                        lambda message: latest.__setitem__('/lidar_points', (time.monotonic(), message)),
                        qos_profile_sensor_data))
                    raw_subscribed = True
            for (target, kind), row in requests.items():
                client, names, future = row
                if future is None and client.service_is_ready():
                    req = GetParameters.Request(names=names) if kind == 'values' else ListParameters.Request()
                    row[2] = client.call_async(req)
            transforms_ready = buffer.can_transform('map', 'base_link', Time())
            if all(topic in latest for topic, _, _ in definitions) and transforms_ready and all(
                    row[2] is not None and row[2].done() for row in requests.values()):
                break
        rows = []
        now = node.get_clock().now().nanoseconds
        for topic, _, maximum in sensor:
            if topic not in latest:
                rows.append(result(topic, False, '未收到数据；检查设备供电、节点与话题连接'))
                continue
            received, msg = latest[topic]
            age = (now-msg.header.stamp.sec*10**9-msg.header.stamp.nanosec)/1e9
            fresh = -.1 <= age <= maximum and time.monotonic()-received <= maximum
            nonempty = (msg.width*msg.height > 0 if hasattr(msg, 'width') else
                        msg.point_num > 0 if hasattr(msg, 'point_num') else True)
            rows.append(result(topic, fresh and nonempty, f'源时间年龄 {age:.3f}s，允许[-0.1,{maximum}]s',
                               source_age_sec=age, frame=msg.header.frame_id, nonempty=nonempty))
        for topic, want in [('/localization/navigation_allowed', True), ('/nav3/navigation_state', 'READY')]:
            item = latest.get(topic)
            value = item[1].data if item else None
            age = time.monotonic()-item[0] if item else None
            # Manager state is transient-local and emitted only on transitions.
            # Permission is a heartbeat; READY is a retained state snapshot.
            current = item is not None and (topic == '/nav3/navigation_state' or age <= 1.)
            rows.append(result(topic, value == want and current, f'当前值={value!r}，期望={want!r}',
                               receive_age_sec=age,
                               freshness_rule='retained_state' if topic == '/nav3/navigation_state' else 'heartbeat'))
        try:
            transform = buffer.lookup_transform('map', 'base_link', Time())
            age = (now-transform.header.stamp.sec*10**9-transform.header.stamp.nanosec)/1e9
            t = transform.transform.translation
            rows.append(result('定位TF', -.1 <= age <= .5, f'map→base_link年龄 {age:.3f}s',
                               position=[t.x, t.y, t.z], age_sec=age))
        except Exception as error:
            rows.append(result('定位TF', False, str(error)))
        services = dict(node.get_service_names_and_types())
        rows.append(result('PCT规划服务', '/pct/plan' in services,
                           '已发现/pct/plan' if '/pct/plan' in services else '未发现/pct/plan',
                           note='不调用规划服务，不生成或发布路径，不表示目标可达'))
        for target in parameters:
            row = requests[target, 'values']; future = row[2]
            if future is None or not future.done() or future.exception():
                rows.append(result(target+'参数', False, '参数服务不可用或响应超时'))
                continue
            values = future.result().values
            if len(values) != len(row[1]):
                rows.append(result(target+'参数', False, '参数缺失或响应不完整'))
                continue
            decoded = {}
            for name, value in zip(row[1], values):
                decoded[name] = {0: None, 1: value.bool_value, 2: value.integer_value,
                                 3: value.double_value, 4: value.string_value}.get(value.type)
            mismatches = {}
            if target in ('/scan_planner', '/scan_controller'):
                mismatches = {k: {'actual': v, 'expected': expected_values[k]}
                              for k, v in decoded.items() if k in expected_values and v != expected_values[k]}
            complete = all(v is not None for v in decoded.values())
            rows.append(result(target+'参数', complete and not mismatches,
                               '已读取且配置一致' if complete and not mismatches else '必要参数缺失或与启动配置不一致',
                               values=decoded, mismatches=mismatches))
            names_future = requests[target, 'names'][2]
            if names_future is not None and names_future.done() and not names_future.exception():
                retired = [k for k in names_future.result().result.names
                           if k.startswith(('handoff.', 'continuation.', 'collision_replanning.'))]
                if target == '/scan_planner':
                    rows.append(result('已取消的交接模块', not retired,
                                       '未声明旧交接/续行参数' if not retired else '仍声明旧交接参数，可能加载了旧版本', parameters=retired))
        if '/scan_planner/status' in latest:
            msg = latest['/scan_planner/status'][1]
            rows.append(result('SCAN状态', msg.state in (0, 1, 2, 3), msg.reason,
                               state=msg.state, motion_allowed=msg.motion_allowed))
        return rows
    finally:
        node.destroy_node(); rclpy.try_shutdown()


def check_ros(root, timeout, launch_args):
    # Child has a hard deadline so a blocked middleware cannot hold up the report.
    command = [sys.executable, '-c',
               'import json,sys;sys.path.insert(0,sys.argv[1]);'
               'from diagnose_startup import collect_ros;'
               'json.dump(collect_ros(float(sys.argv[2]),json.loads(sys.argv[3])),sys.stdout)',
               str(root/'scripts'), str(timeout), json.dumps(launch_args)]
    try:
        child = subprocess.run(command, capture_output=True, text=True, timeout=timeout+3)
        if child.returncode:
            return [result('ROS诊断', False, 'ROS环境缺失或诊断子进程失败', output=(child.stdout+child.stderr)[-4000:])]
        return json.loads(child.stdout)
    except (OSError, subprocess.TimeoutExpired, ValueError) as error:
        return [result('ROS诊断', False, str(error))]


def run_checks(root, timeout, launch_args, checks=None):
    checks = checks or [check_host, check_network, check_configuration, check_ros]
    started = time.monotonic(); rows = []
    def run(check):
        begin = time.monotonic()
        try:
            output = check(root, timeout, launch_args)
        except Exception as error:
            output = [result(check.__name__, False, type(error).__name__+': '+str(error))]
        for row in output:
            row['check_elapsed_sec'] = time.monotonic()-begin
        return output
    with ThreadPoolExecutor(max_workers=len(checks)) as pool:
        jobs = [pool.submit(run, check) for check in checks]
        for future in as_completed(jobs):
            rows.extend(future.result())
    return dict(passed=all(row['passed'] for row in rows), elapsed_sec=time.monotonic()-started,
                checks=sorted(rows, key=lambda row: row['name']), fixed_observation_window=False,
                screenshots=False, motion_authorized=False, automatic_retry=False,
                scope='当前启动状态诊断；不证明完整目标路径无碰撞，不代替运动确认')


def offer_after_failure(reason, root=ROOT, launch_arguments=(), cancelled=lambda: False,
                        record_file=None, timeout=8, input_stream=None):
    if not reason or cancelled():
        return None
    directory = root/'log/startup_diagnostics'
    directory.mkdir(parents=True, exist_ok=True)
    launch_args = dict(arg.split(':=', 1) for arg in launch_arguments if ':=' in arg)
    if record_file:
        path = Path(record_file)
        record = json.loads(path.read_text())
        if record.get('kind') not in ('startup_failure', 'preflight_failure') or not record.get('reason'):
            raise ValueError('需要有效的启动或目标预检失败记录')
        launch_args = record.get('launch_arguments', {})
    else:
        descriptor, filename = tempfile.mkstemp(prefix=datetime.now().strftime('%Y%m%d_%H%M%S_'), suffix='.json', dir=directory)
        os.close(descriptor); path = Path(filename)
        record = dict(kind='startup_failure', reason=str(reason), failed_at=datetime.now(timezone.utc).isoformat(),
                      launch_arguments=launch_args, diagnosis_started=False)
        path.write_text(json.dumps(record, ensure_ascii=False, indent=2))
    print('[Nav3] 失败原因：'+record['reason'], flush=True)
    if not confirm_diagnostics(stream=input_stream, cancelled=cancelled):
        print('[Nav3] 未启用额外诊断；不自动重试启动或运动。', flush=True)
        print(f'[Nav3] 后续如需诊断：python3 scripts/diagnose_startup.py --failure-record {path}', flush=True)
        return None
    record.update(diagnosis_started=True, operator_confirmed=True)
    path.write_text(json.dumps(record, ensure_ascii=False, indent=2))
    print('[Nav3] 已确认，开始一次并行只读诊断。', flush=True)
    report = run_checks(root, timeout, launch_args)
    report['failure'] = record['reason']; report['operator_confirmed'] = True
    destination = path.with_name(path.stem+'_result.json')
    destination.write_text(json.dumps(report, ensure_ascii=False, indent=2))
    for row in report['checks']:
        print(('通过' if row['passed'] else '失败')+' | '+row['name']+' | '+row['reason'], flush=True)
    print(f'[Nav3] 诊断{"通过" if report["passed"] else "失败"}，耗时 {report["elapsed_sec"]:.2f}s；报告：{destination}', flush=True)
    print('[Nav3] 诊断结束；不会自动恢复启动或运动。', flush=True)
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--failure-record', type=Path, required=True, help='启动或目标预检失败记录；仍须操作者确认')
    parser.add_argument('--timeout', type=float, default=8, help='ROS发现/响应最长等待时间，不是固定观察窗口')
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or not 0 < args.timeout <= 30:
        parser.error('timeout必须在(0,30]秒')
    try:
        record = json.loads(args.failure_record.read_text())
        if record.get('kind') not in ('startup_failure', 'preflight_failure') or not record.get('reason'):
            parser.error('只能在启动或目标预检失败后使用有效失败记录')
        report = offer_after_failure(record['reason'], record_file=args.failure_record, timeout=args.timeout)
        return 0 if report is not None and report['passed'] else 1
    except (OSError, ValueError) as error:
        parser.error(str(error))


if __name__ == '__main__':
    raise SystemExit(main())
