"""Isolated end-to-end confirmation tests; fake action server, no controller/SDK."""
import json
import os
from pathlib import Path
import pty
import select
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest


@unittest.skipUnless(os.environ.get('ROS_DOMAIN_ID') == '94' and
                     os.environ.get('ROS_LOCALHOST_ONLY') == '1',
                     'Requires isolated domain 94 and localhost-only')
class ClientConfirmationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import rclpy
        from rclpy.action import ActionServer
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from nav3_navigation_manager.action import NavigateToPose
        from pct_planner_interfaces.srv import Plan
        from nav_msgs.msg import Path as PathMsg
        from geometry_msgs.msg import TransformStamped
        from std_msgs.msg import String
        from tf2_ros import TransformBroadcaster
        cls.rclpy = rclpy
        rclpy.init()
        cls.node = rclpy.create_node('operator_gate_test_fixture')
        cls.calls = []
        cls.position = 0.
        cls.origin = [0.,0.,0.]
        cls.stale_until = 0.
        cls.pub = cls.node.create_publisher(String, '/nav3/navigation_state',
                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        cls.tf = TransformBroadcaster(cls.node)
        def feed():
            msg=String();msg.data='READY';cls.pub.publish(msg)
            tf=TransformStamped();tf.header.frame_id='map';tf.child_frame_id='base_link'
            tf.header.stamp=cls.node.get_clock().now().to_msg()
            if time.monotonic() < cls.stale_until:
                tf.header.stamp.sec-=3
            tf.transform.translation.x=cls.origin[0]+cls.position
            tf.transform.translation.y=cls.origin[1];tf.transform.translation.z=cls.origin[2]
            tf.transform.rotation.w=1.
            cls.tf.sendTransform(tf)
        cls.timer=cls.node.create_timer(.05,feed)
        def execute(handle):
            cls.calls.append(handle.request)
            handle.succeed();result=NavigateToPose.Result();result.success=True;result.message='Isolated test accepted'
            return result
        cls.server=ActionServer(cls.node,NavigateToPose,'/nav3/navigate_to_pose',execute)
        def plan(request,response):
            response.success=True;response.message='Isolated straight path'
            response.path=PathMsg();response.path.header=request.start.header
            response.path.poses=[request.start,request.goal]
            return response
        cls.service=cls.node.create_service(Plan,'/pct/plan',plan)
        cls.stop=threading.Event()
        def run():
            while not cls.stop.is_set():rclpy.spin_once(cls.node,timeout_sec=.02)
        cls.thread=threading.Thread(target=run);cls.thread.start()

    @classmethod
    def tearDownClass(cls):
        cls.stop.set();cls.thread.join(timeout=3)
        cls.server.destroy();cls.node.destroy_node();cls.rclpy.shutdown()

    def exercise(self, script, response, drift=False, check_only=False, goal_mode='explicit',
                 stale_start=False, stale_at_confirmation=False,route_limit=None):
        root=Path(__file__).resolve().parents[2]
        type(self).position=0.;before=len(self.calls)
        type(self).stale_until=time.monotonic()+5 if stale_start else 0.
        master,slave=pty.openpty()
        with tempfile.TemporaryDirectory() as tmp:
            expected=[1.,0.,0.]
            args=[sys.executable,str(root/'scripts'/script)]
            if script=='navigate_forward.py':args+=['--distance','1','--timeout','2']
            else:
                args+=['--timeout','2','--output',str(Path(tmp)/'result.json')]
                if route_limit is not None:args+=['--max-route-length',str(route_limit)]
                if goal_mode=='explicit':args+=['--target','1','0','0']
                elif goal_mode=='default':
                    import yaml
                    sys.path.insert(0,str(root/'scripts'))
                    from navigation_goal import DEFAULT_GOAL_FILE
                    profile=yaml.safe_load(DEFAULT_GOAL_FILE.read_text())
                    goal=profile['target']['pose']['position']
                    expected=[goal[k]for k in ['x','y','z']]
                    conditions=profile.get('test_conditions')
                    type(self).origin=conditions['start_region']['center']if conditions else[expected[0]+1.,expected[1],expected[2]]
                elif goal_mode in ['file','repeatable','outside_start']:
                    import yaml
                    expected=[1.5,0.,0.]
                    goalfile=Path(tmp)/'goal.yaml'
                    document={'target':{'header':{'frame_id':'map'},'pose':{'position':dict(zip(['x','y','z'],expected))}}}
                    if goal_mode!='file':
                        document['test_conditions']={'start_region':{'frame_id':'map','center':[5.,0.,0.]if goal_mode=='outside_start'else[0.,0.,0.],'xy_radius_m':.5,'z_tolerance_m':.2},'min_route_length_m':1.,'max_route_length_m':2.}
                    goalfile.write_text(yaml.safe_dump(document))
                    args+=['--goal-file',str(goalfile)]
                else:raise ValueError(goal_mode)
            if check_only:args+=['--check-only']
            child=subprocess.Popen(args,stdin=slave,stdout=slave,stderr=slave,start_new_session=True)
            os.close(slave);output='';prompted=False
            try:
                end=time.monotonic()+15
                while child.poll() is None and time.monotonic()<end:
                    if select.select([master],[],[],.05)[0]:
                        try:data=os.read(master,65536)
                        except OSError:break
                        output+=data.decode(errors='replace')
                    if '其他输入、Ctrl+C' in output and not prompted:
                        # The actual client has reached its gate; no goal was sent.
                        self.assertEqual(len(self.calls),before,output)
                        if stale_start:
                            self.assertGreaterEqual(time.monotonic(),self.stale_until,output)
                        if drift:
                            type(self).position=.25
                            time.sleep(.3)  # fixture publishes new TF while client waits
                        if stale_at_confirmation:
                            type(self).stale_until=time.monotonic()+30
                            time.sleep(.8)  # previously fresh buffered TF must expire
                        os.write(master,(response+'\n').encode());prompted=True
                child.wait(timeout=2)
                if goal_mode=='outside_start':
                    self.assertFalse(prompted,output);self.assertNotEqual(child.returncode,0,output)
                    self.assertIn('固定测试起点区域',output);self.assertEqual(len(self.calls),before,output)
                elif route_limit is not None:
                    self.assertFalse(prompted,output);self.assertNotEqual(child.returncode,0,output)
                    self.assertIn('Route exceeds',output);self.assertEqual(len(self.calls),before,output)
                elif check_only:
                    self.assertFalse(prompted,output);self.assertEqual(child.returncode,0,output)
                    self.assertEqual(len(self.calls),before,output)
                elif response=='确认执行' and not drift and not stale_at_confirmation:
                    self.assertTrue(prompted,output);self.assertEqual(child.returncode,0,output)
                    self.assertEqual(len(self.calls),before+1,output)
                    position=self.calls[-1].target.pose.position
                    for actual,wanted in zip([position.x,position.y,position.z],expected):
                        self.assertAlmostEqual(actual,wanted)
                else:
                    self.assertTrue(prompted,output);self.assertNotEqual(child.returncode,0,output)
                    self.assertEqual(len(self.calls),before,output)
            finally:
                if child.poll() is None:
                    os.killpg(child.pid,signal.SIGTERM);child.wait(timeout=3)
                os.close(master);type(self).position=0.;type(self).origin=[0.,0.,0.]
                type(self).stale_until=0.

    def test_fixed_client_waits_for_fresh_tf_before_confirmation(self):
        self.exercise('navigate_to_target.py','取消',stale_start=True)

    def test_short_comparison_limit_rejects_long_route_before_confirmation(self):
        self.exercise('navigate_to_target.py','确认执行',route_limit=.5)

    def test_fixed_client_rejects_tf_expiry_after_confirmation(self):
        self.exercise('navigate_to_target.py','确认执行',stale_at_confirmation=True)

    def test_fixed_goal_default_and_file_override_keep_confirmation(self):
        for mode in ['default','file']:
            with self.subTest(mode=mode):self.exercise('navigate_to_target.py','确认执行',goal_mode=mode)

    def test_repeatable_profile_checks_start_before_asking_for_motion(self):
        self.exercise('navigate_to_target.py','确认执行',goal_mode='outside_start')
        self.exercise('navigate_to_target.py','确认执行',goal_mode='repeatable')

    def test_default_fixed_goal_can_be_checked_without_motion(self):
        self.exercise('navigate_to_target.py','',check_only=True,goal_mode='default')

    def test_both_clients_wait_then_accept_explicit_confirmation(self):
        for script in ['navigate_forward.py','navigate_to_target.py']:
            with self.subTest(script=script):self.exercise(script,'确认执行')

    def test_both_clients_decline_without_sending_goal(self):
        for script in ['navigate_forward.py','navigate_to_target.py']:
            with self.subTest(script=script):self.exercise(script,'取消')

    def test_both_clients_reject_pose_change_while_waiting(self):
        for script in ['navigate_forward.py','navigate_to_target.py']:
            with self.subTest(script=script):self.exercise(script,'确认执行',drift=True)

    def test_check_only_neither_prompts_nor_sends_goal(self):
        for script in ['navigate_forward.py','navigate_to_target.py']:
            with self.subTest(script=script):self.exercise(script,'',check_only=True)


if __name__=='__main__':unittest.main()
