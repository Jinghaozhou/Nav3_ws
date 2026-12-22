"""Manager contract with fake SCAN/PCT, no planner, controller or SDK."""
import time
import unittest
import launch
import launch_ros.actions
import launch_testing.actions
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Path
from std_msgs.msg import Bool,String
from tf2_ros import TransformBroadcaster
from pct_planner_interfaces.srv import Plan
from scan_planner_msgs.msg import PlannerStatus,ExecutionState
from nav3_navigation_manager.action import NavigateToPose

PREFIX='/manager_replan_it/'
@pytest.mark.launch_test
def generate_test_description():
    node=launch_ros.actions.Node(package='nav3_navigation_manager',executable='navigation_manager',
        parameters=[{'map_frame':'manager_test_map','base_frame':'manager_test_robot',
            'action_name':PREFIX+'navigate','localization_permission_topic':PREFIX+'permission',
            'scan_status_topic':PREFIX+'status','scan_execution_topic':PREFIX+'execution',
            'pct_plan_service':PREFIX+'plan','managed_path_topic':PREFIX+'path',
            'state_topic':PREFIX+'state','task_heartbeat_topic':PREFIX+'heartbeat',
            'avoidance_timeout_sec':.6,'permission_timeout_sec':.3,'scan_status_timeout_sec':.3,'scan_execution_timeout_sec':.3}])
    return launch.LaunchDescription([node,launch_testing.actions.ReadyToTest()])

class TestManagerReplanning(unittest.TestCase):
    def test_transient_replanning_preserves_goal_but_revocation_and_permission_loss_abort(self):
        rclpy.init();node=rclpy.create_node('manager_replanning_fixture')
        try:
            qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
            permission=node.create_publisher(Bool,PREFIX+'permission',10)
            statuses=node.create_publisher(PlannerStatus,PREFIX+'status',qos)
            executions=node.create_publisher(ExecutionState,PREFIX+'execution',10)
            broadcaster=TransformBroadcaster(node);states=[];paths=[];feedback=[]
            settings={'state':PlannerStatus.WAITING_PATH,'allowed':False,'permission':True,'path_id':1,'active':False}
            goal_point=[0.,0.,0.]
            def path_received(m):
                paths.append(m)
                if m.poses:
                    settings.update(path_id=settings['path_id']+1,state=PlannerStatus.RUNNING,allowed=True,active=True)
                    p=m.poses[-1].pose.position;goal_point[:]=[p.x,p.y,p.z]
                else:settings['active']=False
            node.create_subscription(Path,PREFIX+'path',path_received,qos)
            node.create_subscription(String,PREFIX+'state',lambda m:states.append(m.data),qos)
            def plan(request,response):
                response.success=True;response.message='synthetic straight path';response.path.header=request.start.header
                response.path.poses=[request.start,request.goal];return response
            service=node.create_service(Plan,PREFIX+'plan',plan)
            def feed():
                stamp=node.get_clock().now().to_msg();tf=TransformStamped();tf.header.frame_id='manager_test_map';tf.child_frame_id='manager_test_robot'
                tf.header.stamp=stamp;tf.transform.rotation.w=1.;broadcaster.sendTransform(tf)
                p=Bool();p.data=settings['permission'];permission.publish(p)
                s=PlannerStatus();s.header.frame_id='manager_test_map';s.header.stamp=stamp;s.path_id=settings['path_id'];s.traj_id=21
                s.state=settings['state'];s.motion_allowed=settings['allowed'];s.reason='synthetic replanning status'
                s.goal.x,s.goal.y,s.goal.z=goal_point;statuses.publish(s)
                e=ExecutionState();e.header.frame_id='manager_test_robot';e.header.stamp=stamp;e.path_id=s.path_id;e.traj_id=21
                e.tracking=settings['active']and settings['allowed'];e.reason='synthetic tracked execution';executions.publish(e)
            timer=node.create_timer(.025,feed);client=ActionClient(node,NavigateToPose,PREFIX+'navigate')
            def wait(predicate,seconds=4):
                end=time.monotonic()+seconds
                while time.monotonic()<end:
                    rclpy.spin_once(node,timeout_sec=.01)
                    if predicate():return
                self.fail('timeout; manager states='+str(states[-5:]))
            wait(lambda:states and states[-1]=='READY'and client.server_is_ready())
            def start():
                g=NavigateToPose.Goal();g.target.header.frame_id='manager_test_map';g.target.pose.position.x=1.;g.target.pose.orientation.w=1.
                future=client.send_goal_async(g,feedback_callback=lambda m:feedback.append(m.feedback));wait(future.done)
                handle=future.result();self.assertTrue(handle.accepted);result=handle.get_result_async()
                wait(lambda:feedback and feedback[-1].phase=='EXECUTING');return result
            result=start();settings.update(state=PlannerStatus.REPLANNING,allowed=False)
            wait(lambda:feedback and feedback[-1].phase=='REPLANNING')
            end=time.monotonic()+.4
            while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.01)
            self.assertFalse(result.done());self.assertTrue(settings['active'])
            settings.update(state=PlannerStatus.RUNNING,allowed=True)
            wait(lambda:feedback[-1].phase=='EXECUTING')
            self.assertFalse(result.done())
            settings.update(state=PlannerStatus.LOCAL_PLAN_FAILED,allowed=False)
            wait(result.done);self.assertEqual(result.result().status,6)
            wait(lambda:not settings['active']);nonempty=sum(bool(p.poses)for p in paths)
            settings.update(state=PlannerStatus.RUNNING,allowed=True);wait(lambda:states[-1]=='READY')
            self.assertEqual(sum(bool(p.poses)for p in paths),nonempty)
            feedback.clear();result=start();settings.update(state=PlannerStatus.REPLANNING,allowed=False)
            wait(lambda:feedback[-1].phase=='REPLANNING')
            self.assertFalse(result.done())
            wait(result.done);self.assertEqual(result.result().status,6)
            self.assertIn('avoidance timed out',result.result().result.message)
            wait(lambda:not settings['active'])
            settings.update(state=PlannerStatus.RUNNING,allowed=True);wait(lambda:states[-1]=='READY')
            feedback.clear();result=start();settings.update(state=PlannerStatus.REPLANNING,permission=False)
            wait(result.done);self.assertEqual(result.result().status,6)
            self.assertIn('permission',result.result().result.message)
        finally:node.destroy_node();rclpy.shutdown()
