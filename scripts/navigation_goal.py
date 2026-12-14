"""Load the repository's fixed navigation goal without ROS or motion APIs."""
import math
from pathlib import Path

import yaml


DEFAULT_GOAL_FILE = (Path(__file__).resolve().parents[1] /
                     'src/nav3_navigation_manager/config/space10_repeatable_goal.yaml')


def load_map_goal(path):
    path = Path(path).expanduser().resolve()
    try:
        goal = yaml.safe_load(path.read_text())['target']
        if goal['header']['frame_id'] != 'map':
            raise ValueError('固定目标必须使用 map 坐标系')
        position = goal['pose']['position']
        xyz = [position[axis] for axis in ('x', 'y', 'z')]
        if any(isinstance(v, bool) or not isinstance(v, (int, float)) or
               not math.isfinite(v) for v in xyz):
            raise ValueError('固定目标 XYZ 必须是有限数值')
        return [float(v) for v in xyz]
    except (OSError, KeyError, TypeError, yaml.YAMLError, ValueError) as error:
        raise ValueError(f'无法读取固定目标 {path}：{error}') from error


def load_test_conditions(path):
    """Optional repeatable-test bounds in the same fixed goal file."""
    try:
        data=yaml.safe_load(Path(path).expanduser().read_text())
        conditions=data.get('test_conditions')
        if conditions is None:return None
        region=conditions['start_region'];center=region['center']
        numbers=[*center,region['xy_radius_m'],region['z_tolerance_m'],
                 conditions['min_route_length_m'],conditions['max_route_length_m']]
        if region['frame_id']!='map' or len(center)!=3 or any(
                isinstance(v,bool)or not isinstance(v,(int,float))or not math.isfinite(v)for v in numbers):
            raise ValueError('测试边界坐标/数值无效')
        if not(0<region['xy_radius_m']<=2 and 0<region['z_tolerance_m']<=.5 and
               0<conditions['min_route_length_m']<conditions['max_route_length_m']<=20):
            raise ValueError('测试起点范围或路线长度限制无效')
        return conditions
    except (OSError,KeyError,TypeError,AttributeError,yaml.YAMLError,ValueError)as error:
        raise ValueError(f'无法读取重复测试条件 {path}：{error}')from error


def validate_test_start(position,conditions):
    if conditions is None:return
    region=conditions['start_region'];center=region['center']
    if(not all(math.isfinite(v)for v in position)or
       math.dist(position[:2],center[:2])>region['xy_radius_m']or
       abs(position[2]-center[2])>region['z_tolerance_m']):
        raise ValueError('机器人不在固定测试起点区域内，请恢复起点后重新预检；未发送目标。')
