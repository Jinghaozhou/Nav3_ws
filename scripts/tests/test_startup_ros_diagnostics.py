"""Synthetic ROS-only diagnosis contract; isolated localhost domain, no device SDK."""
import os
from pathlib import Path
import sys
import threading
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import diagnose_startup as diagnostic


@unittest.skipUnless(os.environ.get('ROS_DOMAIN_ID') == '93' and
                     os.environ.get('ROS_LOCALHOST_ONLY') == '1',
                     'Requires isolated localhost ROS domain 93')
class RosDiagnosticTests(unittest.TestCase):
    def test_latest_state_and_missing_permission_without_planning_or_motion(self):
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from sensor_msgs.msg import PointCloud2, Imu
        from livox_ros_driver2.msg import CustomMsg
        from nav_msgs.msg import Odometry
        from std_msgs.msg import String, Bool
        from scan_planner_msgs.msg import PlannerStatus
        from geometry_msgs.msg import TransformStamped
        from pct_planner_interfaces.srv import Plan
        from tf2_ros import TransformBroadcaster
        rclpy.init()
        planner = rclpy.create_node('scan_planner')
        controller = rclpy.create_node('scan_controller')
        localizer = rclpy.create_node('navigation_localizer', namespace='localization')
        fixture = rclpy.create_node('startup_diagnostic_fixture')
        nodes = [planner, controller, localizer, fixture]
        for key, value in {'check_local_collision': True, 'require_localization_permission': True,
                           'require_task_heartbeat': True, 'trajectory_lease': .8,
                           'planner.max_velocity': .75, 'planner.max_acceleration': .5}.items():
            planner.declare_parameter(key, value)
        for key, value in {'controller.max_vx': .75, 'controller.max_vy': .35, 'controller.max_yaw_rate': 1.}.items():
            controller.declare_parameter(key, value)
        localizer.declare_parameter('navigation_permission.allow_after_initialization', True)
        latch = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        permission = fixture.create_publisher(Bool, '/localization/navigation_allowed', 1)
        manager = fixture.create_publisher(String, '/nav3/navigation_state', latch)
        status = fixture.create_publisher(PlannerStatus, '/scan_planner/status', latch)
        tf = TransformBroadcaster(fixture)
        sensor = [(fixture.create_publisher(kind, topic, 1), kind)
                  for topic, kind in [('/lidar_points', CustomMsg), ('/imu', Imu),
                                      ('/fast_lio/odom', Odometry), ('/fast_lio/local_map', PointCloud2)]]
        enabled = [True]; planning_calls = []
        def plan(request, response):
            planning_calls.append(request)
            return response
        service = fixture.create_service(Plan, '/pct/plan', plan)
        def feed():
            stamp = fixture.get_clock().now().to_msg()
            for pub, kind in sensor:
                msg = kind();msg.header.stamp = stamp;msg.header.frame_id = 'odom'
                if isinstance(msg, PointCloud2):msg.width = 1;msg.height = 1
                if isinstance(msg, CustomMsg):msg.point_num = 1
                pub.publish(msg)
            permission.publish(Bool(data=enabled[0]))
            msg = PlannerStatus();msg.header.stamp = stamp;msg.state = 1;msg.reason = 'Waiting for global path';status.publish(msg)
            transform = TransformStamped();transform.header.stamp = stamp;transform.header.frame_id = 'map'
            transform.child_frame_id = 'base_link';transform.transform.rotation.w = 1.;tf.sendTransform(transform)
        manager.publish(String(data='READY'))  # Retained transition, not a heartbeat.
        timer = fixture.create_timer(.02, feed)
        executor = SingleThreadedExecutor()
        for node in nodes:executor.add_node(node)
        stopped = threading.Event()
        def spin():
            while not stopped.is_set():executor.spin_once(timeout_sec=.02)
        worker = threading.Thread(target=spin);worker.start()
        try:
            root = Path(__file__).resolve().parents[2]
            good = diagnostic.check_ros(root, 5, {'driver': 'false', 'chassis': 'false'})
            self.assertTrue(all(row['passed'] for row in good), good)
            enabled[0] = False
            bad = diagnostic.check_ros(root, 5, {'driver': 'false', 'chassis': 'false'})
            self.assertTrue(any(row['name'] == '/localization/navigation_allowed' and not row['passed'] for row in bad), bad)
            self.assertEqual(planning_calls, [])
        finally:
            stopped.set();worker.join(timeout=2)
            fixture.destroy_timer(timer);fixture.destroy_service(service)
            executor.shutdown()
            for node in nodes:node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
