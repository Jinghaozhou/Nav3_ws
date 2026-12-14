"""Operator confirmation shared by the navigation test clients (no ROS imports)."""
import math
import select
import sys
import time


def confirm_motion(spin_once, stopped, timeout=120., input_stream=None, output_stream=None):
    """Keep ROS callbacks alive while waiting for an explicit terminal response."""
    source = input_stream if input_stream is not None else sys.stdin
    output = output_stream if output_stream is not None else sys.stdout
    if not source.isatty():
        raise RuntimeError('需要操作者在交互终端确认；非交互输入不执行运动。')
    print('请检查目标、独立调试 RViz、前方净空与遥控接管条件。\n'
          '仅输入“确认执行”后发送本次导航目标；其他输入、Ctrl+C 或 120 秒超时均取消：',
          file=output, flush=True)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        spin_once(.05)
        if stopped():
            raise RuntimeError('操作者已中断，未发送导航目标。')
        if select.select([source], [], [], 0)[0]:
            if source.readline().strip() != '确认执行':
                raise RuntimeError('未收到操作者明确确认，未发送导航目标。')
            return
    raise RuntimeError('操作者确认超时，未发送导航目标。')


def validate_confirmed_pose(start, yaw, current, current_yaw, ready):
    """Reject a confirmation if the robot moved or navigation lost readiness."""
    angle = math.atan2(math.sin(current_yaw-yaw), math.cos(current_yaw-yaw))
    values = [*start, *current, yaw, current_yaw]
    if (not all(math.isfinite(v) for v in values) or not ready or
            math.dist(start, current) > .10 or abs(angle) > math.radians(5)):
        raise RuntimeError('确认期间就绪状态或位姿已变化，请重新检查并确认；未发送目标。')
