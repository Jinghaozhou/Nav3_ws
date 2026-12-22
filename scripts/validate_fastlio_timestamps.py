#!/usr/bin/env python3
"""Rebuild FAST-LIO from historical raw inputs in isolated ROS domain 97.

Never start a physical driver/SDK, replay recorded TF, or send navigation goals.
The production stack runs without chassis or RViz. All header stamps are kept.
"""
import argparse, collections, csv, json, math, os
from pathlib import Path
import signal, sqlite3, subprocess, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosgraph_msgs.msg import Clock
from livox_ros_driver2.msg import CustomMsg
from sensor_msgs.msg import Imu, PointCloud2
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from std_msgs.msg import Bool, String
from geometry_msgs.msg import Twist
from scan_planner_msgs.msg import PlannerStatus
import yaml

ROOT=Path(__file__).resolve().parents[1]
def stamp(value):return value.sec*10**9+value.nanosec
def stats(values):
 a=np.asarray(values,dtype=float)
 return {'count':len(a),'p50':float(np.percentile(a,50)),'p95':float(np.percentile(a,95)),
         'max':float(a.max()),'min':float(a.min())}if len(a)else{'count':0}
def stop(process):
 if process.poll()is None:
  os.killpg(process.pid,signal.SIGINT)
  try:process.wait(timeout=12)
  except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGTERM);process.wait(timeout=6)

def audit(bag,seconds):
 meta=yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
 first=meta['starting_time']['nanoseconds_since_epoch'];last=first+int(seconds*1e9)
 rows=collections.defaultdict(list);checks=[]
 for path in sorted(bag.glob('*.db3')):
  con=sqlite3.connect('file:'+str(path)+'?mode=ro',uri=True)
  checks.append({'file':path.name,'quick_check':con.execute('pragma quick_check').fetchone()[0]})
  for tid,name,typ in con.execute('select id,name,type from topics'):
   if name not in ['/lidar_points','/imu','/fast_lio/odom','/fast_lio/local_map']:continue
   kind=get_message(typ)
   for ns,blob in con.execute('select timestamp,data from messages where topic_id=? and timestamp between ? and ? order by timestamp',(tid,first,last)):
    m=deserialize_message(blob,kind);s=stamp(m.header.stamp)
    end=s+max((p.offset_time for p in m.points),default=0)if name=='/lidar_points'else s
    rows[name].append((ns,s,end))
  con.close()
 result={'bag':str(bag),'first_receipt_ns':first,'duration_sec':seconds,'sqlite':checks,'topics':{}}
 for name,v in rows.items():
  v.sort();s=[x[1]for x in v];delta=np.diff(s)/1e6
  result['topics'][name]={'messages':len(v),'header_age_at_record_ms':stats([(r-t)/1e6 for r,t,e in v]),
   'scan_end_age_at_record_ms':stats([(r-e)/1e6 for r,t,e in v]),'stamp_regressions':int(sum(delta<0)),
   'stamp_gap_ms':stats(delta)}
 return result

class Probe(Node):
 def __init__(self,out):
  super().__init__('fastlio_timestamp_replay_probe',parameter_overrides=[Parameter('use_sim_time',value=True)])
  self.out=out;self.phase='startup';self.start=time.monotonic();self.rows=collections.defaultdict(list)
  self.events=[];self.scan_ends=set();self.cloud_stamps=set();self.odom_stamps=set();self.tf_stamps=set();self.map_stamps=[]
  self.nonzero=0;self.clock_publisher=None;self.subs=[]
  self.stream=(out/'timing.csv').open('w',newline='');self.writer=csv.writer(self.stream)
  self.writer.writerow(['phase','topic','wall_elapsed_sec','receive_ros_ns','stamp_ns','age_ms','frame_id'])
  reliable=QoSProfile(depth=50,reliability=ReliabilityPolicy.RELIABLE)
  for topic,kind in [('/lidar_points',CustomMsg),('/imu',Imu),('/fast_lio/odom',Odometry),('/fast_lio/local_cloud',PointCloud2),('/fast_lio/local_map',PointCloud2),('/fast_lio/collision_map',PointCloud2),('/fast_lio/collision_obstacles',PointCloud2)]:
   self.subs.append(self.create_subscription(kind,topic,lambda m,t=topic:self.record(t,m),reliable if kind is CustomMsg else qos_profile_sensor_data))
  self.subs.append(self.create_subscription(TFMessage,'/tf',self.tf,qos_profile_sensor_data))
  self.subs.append(self.create_subscription(Bool,'/localization/navigation_allowed',lambda m:self.event('permission',m.data),10))
  transient=QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
  self.subs.append(self.create_subscription(String,'/nav3/navigation_state',lambda m:self.event('manager',m.data),transient))
  self.subs.append(self.create_subscription(PlannerStatus,'/scan_planner/status',lambda m:self.event('planner',{'state':m.state,'reason':m.reason,'motion_allowed':m.motion_allowed}),transient))
  self.subs.append(self.create_subscription(Twist,'/cmd_vel',self.command,10))
 def event(self,kind,data):
  self.events.append({'phase':self.phase,'wall_elapsed_sec':time.monotonic()-self.start,'ros_ns':self.get_clock().now().nanoseconds,'kind':kind,'data':data})
 def command(self,m):
  if max(abs(m.linear.x),abs(m.linear.y),abs(m.angular.z))>1e-8:self.nonzero+=1
 def tf(self,m):
  for t in m.transforms:
   if t.header.frame_id=='odom'and t.child_frame_id in ['imu_link','base_link']:
    self.tf_stamps.add(stamp(t.header.stamp));self.record('/tf:odom->'+t.child_frame_id,t)
 def record(self,topic,m):
  now=self.get_clock().now().nanoseconds;s=stamp(m.header.stamp);elapsed=time.monotonic()-self.start
  age=(now-s)/1e6;self.rows[topic].append((self.phase,elapsed,now,s,age))
  self.writer.writerow([self.phase,topic,elapsed,now,s,age,m.header.frame_id])
  if topic=='/lidar_points':self.scan_ends.add(s+max((p.offset_time for p in m.points),default=0))
  elif topic=='/fast_lio/odom':self.odom_stamps.add(s)
  elif topic=='/fast_lio/local_cloud':self.cloud_stamps.add(s)
  elif topic=='/fast_lio/local_map':self.map_stamps.append(s)
 def summarize(self):
  topics={}
  for topic,rows in self.rows.items():
   stable=[v for v in rows if v[0]=='replay'and v[1]>=self.replay_started+10]
   delta=np.diff([v[3]for v in rows])/1e6
   topics[topic]={'samples':len(rows),'first_output_after_replay_sec':rows[0][1]-self.replay_started,
    'startup_10s_age_ms':stats([v[4]for v in rows if v[0]=='replay'and v[1]<self.replay_started+10]),
    'steady_age_ms':stats([v[4]for v in stable]),'stamp_regressions':int(sum(delta<0)),
    'steady_age_over_500ms':sum(v[4]>500 for v in stable),'steady_age_over_1500ms':sum(v[4]>1500 for v in stable),
    'steady_age_over_2500ms':sum(v[4]>2500 for v in stable),'future_over_50ms':sum(v[4]<-50 for v in rows)}
  scan=np.array(sorted(self.scan_ends),dtype=np.int64)
  def nearest(values):
   errors=[]
   for s in values:
    at=np.searchsorted(scan,s);candidates=scan[max(0,at-1):at+1]
    if len(candidates):errors.append(min(abs(int(v)-s)for v in candidates))
   return stats(errors)
  return {'topics':topics,'odom_to_raw_scan_end_error_ns':nearest(self.odom_stamps),
   'odom_cloud_common_stamps':len(self.odom_stamps&self.cloud_stamps),'odom_tf_common_stamps':len(self.odom_stamps&self.tf_stamps),
   'local_map_stamps_match_generated_cloud':sum(s in self.cloud_stamps for s in self.map_stamps),
   'local_map_samples':len(self.map_stamps),'nonzero_commands':self.nonzero,'events':self.events}

def run(bag,output,seconds):
 output.mkdir(parents=True,exist_ok=False)
 result={'input_audit':audit(bag,seconds),'domain':97,'raw_topics_only':['/lidar_points','/imu'],'rate':1.0,
         'driver':False,'chassis':False,'navigation_goals_sent':0,'thresholds_unchanged':True}
 (output/'input_audit.json').write_text(json.dumps(result['input_audit'],ensure_ascii=False,indent=2)+'\n')
 node=Probe(output);processes=[];streams=[]
 command=['/usr/bin/python3',str(ROOT/'scripts/run_nav3.py'),'driver:=false','use_sim_time:=true','chassis:=false',
  'robot_model:=go2','initial_region:=space_10','localization_permission_after_initialization:=false','manager_bypass_checks:=false',
  'scan_check_local_collision:=true','scan_gravity_aligned:=true','scan_collision_window_sec:=2.0','pct_path_z_offset:=-0.333',
  'scan_ground_filter:=true','scan_ground_fit_radius:=3.0','scan_override_config:='+str(ROOT/'src/nav3_bringup/config/go2_jh_scan.yaml'),
  'scan_debug_visualization:=true','timing_diagnostics:=true','visualization:=false','rviz:=false']
 result['stack_command']=command
 def start(label,cmd):
  stream=(output/(label+'.log')).open('w');streams.append(stream)
  p=subprocess.Popen(cmd,cwd=ROOT,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True);processes.append(p);return p
 try:
  launch=start('launch',command)
  deadline=time.monotonic()+12
  while time.monotonic()<deadline:
   rclpy.spin_once(node,timeout_sec=.05)
   if launch.poll()is not None:raise RuntimeError('Stack exited during startup')
   if node.count_subscribers('/lidar_points')>=2 and node.count_subscribers('/imu')>=2:break
  else:raise RuntimeError('FAST-LIO input subscriptions not ready')
  # Let endpoint handshakes and heavy startup complete before simulated time starts.
  deadline=time.monotonic()+4
  while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.02)
  node.replay_started=time.monotonic()-node.start;node.phase='replay'
  player=start('player',['ros2','bag','play',str(bag),'--clock','100','--rate','1.0','--read-ahead-queue-size','2000','--topics','/lidar_points','/imu'])
  deadline=time.monotonic()+seconds
  while time.monotonic()<deadline:
   rclpy.spin_once(node,timeout_sec=.01)
   if launch.poll()is not None or player.poll()is not None:raise RuntimeError('Replay or stack ended early')
  stop(player)
  # Allow pending input callbacks to drain, then keep /clock moving without input.
  node.phase='drain';deadline=time.monotonic()+.5
  while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.01)
  node.phase='input_dropout';clock=node.create_publisher(Clock,'/clock',10)
  anchor=node.get_clock().now().nanoseconds;wall=time.monotonic();deadline=wall+4
  while time.monotonic()<deadline:
   ns=anchor+int((time.monotonic()-wall)*1e9);m=Clock();m.clock.sec=ns//10**9;m.clock.nanosec=ns%10**9;clock.publish(m)
   rclpy.spin_once(node,timeout_sec=.01)
  result.update(node.summarize())
 finally:
  for process in reversed(processes):stop(process)
  for stream in streams:stream.close()
  node.stream.close();node.destroy_node()
  result['exit_codes']=[p.returncode for p in processes]
  (output/'result.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
 print(json.dumps({'bag':bag.name,'output':str(output),'nonzero_commands':result.get('nonzero_commands'),
                   'topics':{k:v['steady_age_ms']for k,v in result.get('topics',{}).items()}},ensure_ascii=False),flush=True)
 return result

def main():
 p=argparse.ArgumentParser(description=__doc__);p.add_argument('--bag',type=Path,action='append',required=True)
 p.add_argument('--seconds',type=float,default=75);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
 if os.environ.get('ROS_DOMAIN_ID')!='97'or os.environ.get('ROS_LOCALHOST_ONLY')!='1':p.error('Requires ROS_DOMAIN_ID=97 ROS_LOCALHOST_ONLY=1')
 if a.seconds<30:p.error('At least 30 seconds required')
 a.output.mkdir(parents=True,exist_ok=True);rclpy.init()
 try:
  for bag in a.bag:run(bag.resolve(),a.output/bag.name,a.seconds)
 finally:rclpy.try_shutdown()
if __name__=='__main__':main()
