#!/usr/bin/env python3
"""Display configured entry goals and the end of the managed path."""
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point
from nav_msgs.msg import Path as NavPath
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker, MarkerArray
import yaml


def marker(namespace, index, kind, xyz, color):
    item = Marker(ns=namespace, id=index, type=kind)
    item.header.frame_id = 'map'
    item.pose.orientation.w = 1.0
    item.pose.position = Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))
    item.color.r, item.color.g, item.color.b = color
    item.color.a = 1.0
    return item


def route_markers(config):
    if config['frame_id'] != 'map' or not config['goals']:
        raise ValueError('Expected entry route goals in map')
    markers = []
    for index, goal in enumerate(config['goals']):
        xyz = goal['target']
        if len(xyz) != 3 or not all(map(math.isfinite, xyz)):
            raise ValueError('Invalid entry target')
        relay = goal['name'].startswith('relay_')
        final = index == len(config['goals']) - 1
        color = (1.0, .25, .35) if final else (.78, .5, 1.0) if relay else (1.0, .85, .12)
        dot = marker('targets', index, Marker.CUBE if relay else Marker.SPHERE, xyz, color)
        dot.scale.x = dot.scale.y = dot.scale.z = .24 if relay else .36
        label = marker('labels', index, Marker.TEXT_VIEW_FACING, xyz, color)
        label.text = 'Relay ' + goal['name'].removeprefix('relay_').replace('_', '-') if relay else goal['name'].replace('region', 'R')
        if final:
            label.text += ' END'
        label.pose.position.y += .78
        label.pose.position.z += .65
        label.scale.z = .42
        markers.extend([dot, label])
    return markers


def endpoint(path):
    ring = marker('managed_endpoint', 0, Marker.LINE_STRIP, (0, 0, 0), (1., 1., 1.))
    if not path.poses or path.header.frame_id != 'map':
        ring.action = Marker.DELETE
        return ring
    ring.pose.position = path.poses[-1].pose.position
    ring.scale.x = .065
    ring.points = [Point(x=.45 * math.cos(t), y=.45 * math.sin(t))
                   for t in (math.tau * i / 48 for i in range(49))]
    return ring


class RouteMarkers(Node):
    def __init__(self):
        super().__init__('nav3_route_markers')
        share = Path(get_package_share_directory('nav3_navigation_manager'))
        route_file = Path(self.declare_parameter(
            'route_config', str(share / 'config/entry_route.yaml')).value)
        self.targets = []
        if route_file.is_file():
            self.targets = route_markers(yaml.safe_load(route_file.read_text()))
        else:
            self.get_logger().warn(f'未配置固定路线标记：{route_file}；继续显示当前导航端点')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(MarkerArray, '/nav3/viz/route_goals', qos)
        self.create_subscription(NavPath, '/nav3/managed_path', self.publish, qos)
        self.publish(NavPath())

    def publish(self, path):
        # A late subscriber needs the whole overlay in the last retained sample.
        self.publisher.publish(MarkerArray(markers=[*self.targets, endpoint(path)]))


def main():
    rclpy.init()
    node = RouteMarkers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
