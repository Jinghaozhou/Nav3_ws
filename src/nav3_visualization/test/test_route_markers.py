"""Offline message checks without starting ROS nodes or RViz."""
import importlib.util
from pathlib import Path

from geometry_msgs.msg import PoseStamped
from rclpy.serialization import serialize_message
import yaml

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('route_markers', ROOT / 'scripts/route_markers.py')
viz = importlib.util.module_from_spec(spec)
spec.loader.exec_module(viz)


def test_route_targets():
    # Synthetic labels exercise marker serialization; no measured route is implied.
    config = {'frame_id': 'map', 'goals': [
        {'name': f'region{region}', 'target': [float(i), 0., 0.]}
        for i, region in enumerate([11, 12, 6, 7, 8, 10])]}
    markers = viz.route_markers(config)
    assert [m.text for m in markers[1::2]] == [
        'R11', 'R12', 'R6', 'R7', 'R8', 'R10 END']
    assert len({(m.ns, m.id) for m in markers}) == 12
    for goal, dot in zip(config['goals'], markers[::2]):
        p = dot.pose.position
        assert [p.x, p.y, p.z] == goal['target']
        assert dot.header.frame_id == 'map'
    assert serialize_message(viz.MarkerArray(markers=markers))


def test_endpoint_clears():
    path = viz.NavPath()
    path.header.frame_id = 'map'
    path.poses = [PoseStamped(), PoseStamped()]
    path.poses[-1].pose.position.x = 3.
    ring = viz.endpoint(path)
    assert ring.action == viz.Marker.ADD and ring.pose.position.x == 3.
    assert len(ring.points) == 49
    path.poses = []
    clear = viz.endpoint(path)
    assert clear.action == viz.Marker.DELETE
    assert (clear.ns, clear.id) == (ring.ns, ring.id)
