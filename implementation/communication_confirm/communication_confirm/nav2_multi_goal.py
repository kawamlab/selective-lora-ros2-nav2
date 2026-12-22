"""Pilot-only E3/E7 goal sender. No automatic multi-run movement."""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseWithCovarianceStamped,PoseStamped,Twist
from lifecycle_msgs.srv import GetState
from std_srvs.srv import Empty
from lifecycle_msgs.msg import State
from nav2_msgs.action import NavigateToPose
from .experiment_log import EventLog,stamp_ns,pose_values,twist_values

def yaw_of(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def wrap(a):
    return math.atan2(math.sin(a),math.cos(a))
class Navigator(Node):
    def __init__(self):
        super().__init__('multi_goal_navigator')
        defaults={'arm':False,'trial_id':'','mode':'e7','condition':'','initial_x':-0.021,'initial_y':-0.127,
                  'initial_yaw':2*math.atan2(0.027,1.0),'publish_initial_pose':True,
                  'goal_x':[1.242,-0.158,1.235],'goal_y':[-0.158,-1.595,-1.529],
                  'goal_yaw':[999.0,999.0,999.0],'linear_distance_m':1.0,'rotation_deg':90.0,
                  'amcl_wait_s':10.0,'after_goal_s':2.0,'goal_timeout_s':0.0}
        for k,v in defaults.items():self.declare_parameter(k,v)
        self.cfg={k:self.get_parameter(k).value for k in defaults}
        c=self.cfg
        if not c['arm']:raise ValueError('Pilot only: inspect clear test area, target, and independent stop before setting arm:=true')
        if not c['trial_id'] or not c['condition']:raise ValueError('Set trial_id and condition explicitly')
        if c['mode'] not in ('e7','e3_linear','e3_rotation'):raise ValueError('Invalid mode')
        if c['mode']=='e7':
            if c['condition'] not in ('wifi','lora'):raise ValueError('E7 condition must be wifi or lora')
            if any(len(c[k])!=3 for k in ('goal_x','goal_y','goal_yaw')):raise ValueError('E7 requires exactly three goals')
            if any(not math.isfinite(v) or abs(v)>math.pi for v in c['goal_yaw']):raise ValueError('Set all 3 fixed yaw values in radians [-pi,pi]; defaults deliberately invalid')
            if any(not math.isfinite(v) for k in ('goal_x','goal_y') for v in c[k]):raise ValueError('Invalid goal coordinates')
        else:
            if not (0<c['linear_distance_m']<=1.5 and 0<abs(c['rotation_deg'])<=90):raise ValueError('Use 0<distance<=1.5m and 0<abs(rotation)<=90deg')
        for k in ('initial_x','initial_y','initial_yaw','amcl_wait_s','after_goal_s','goal_timeout_s'):
            if not math.isfinite(c[k]):raise ValueError('Nonfinite parameter '+k)
        if not (c['amcl_wait_s']>=2 and c['after_goal_s']>=0 and c['goal_timeout_s']>=0):raise ValueError('Invalid time parameters')
        self.trace=EventLog(self,'goal')
        self.trace.emit('trial_config',**c)
        self.last_amcl=None;self.last_amcl_mono=None
        self.goal_handle=None
        self.pub=self.create_publisher(PoseWithCovarianceStamped,'/initialpose',10)
        self.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',self.amcl,10)
        self.create_subscription(Twist,'/cmd_vel',self.cmd,10)
        q=QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(GoalStatusArray,'/navigate_to_pose/_action/status',lambda m:self.status(m,'navigate_to_pose'),q)
        self.create_subscription(GoalStatusArray,'/follow_path/_action/status',lambda m:self.status(m,'follow_path'),q)
        self.action=ActionClient(self,NavigateToPose,'navigate_to_pose')
        self.status_seen={}
    def amcl(self,m):
        self.last_amcl=m;self.last_amcl_mono=time.monotonic_ns()
        self.trace.emit('amcl',source_stamp_ns=stamp_ns(m.header.stamp),pose=pose_values(m.pose.pose))
    def cmd(self,m):self.trace.emit('nav_cmd_vel_observed',**twist_values(m))
    def status(self,m,action):
        for st in m.status_list:
            uid=bytes(st.goal_info.goal_id.uuid).hex()
            k=action,uid
            if self.status_seen.get(k)==st.status:continue
            self.status_seen[k]=st.status
            self.trace.emit('action_status_observed',action=action,goal_uuid=uid,status=int(st.status),goal_info_stamp_ns=stamp_ns(st.goal_info.stamp))
    def active(self):
        c=self.create_client(GetState,'/amcl/get_state')
        try:
            deadline=time.monotonic()+15
            while rclpy.ok() and time.monotonic()<deadline:
                if not c.wait_for_service(timeout_sec=0.5):continue
                f=c.call_async(GetState.Request())
                rclpy.spin_until_future_complete(self,f,timeout_sec=max(0,deadline-time.monotonic()))
                if f.done() and f.result() is not None and f.result().current_state.id==State.PRIMARY_STATE_ACTIVE:return True
            return False
        finally:self.destroy_client(c)
    def spin_for(self,seconds):
        end=time.monotonic()+seconds
        while rclpy.ok() and time.monotonic()<end:rclpy.spin_once(self,timeout_sec=min(.1,max(0,end-time.monotonic())))
    def pose(self,x,y,yaw):
        p=PoseStamped();p.header.frame_id='map';p.header.stamp=self.get_clock().now().to_msg()
        p.pose.position.x=float(x);p.pose.position.y=float(y)
        p.pose.orientation.z=math.sin(yaw/2);p.pose.orientation.w=math.cos(yaw/2)
        return p
    def request_fresh_amcl(self):
        # AMCL may not publish repeatedly while the robot is stationary.
        # Request an update, then require a newly received pose (not a cached pose).
        client=self.create_client(Empty,'/request_nomotion_update')
        try:
            if not client.wait_for_service(timeout_sec=5.0):
                raise RuntimeError('AMCL no-motion update service unavailable; do not move')
            previous_stamp=None if self.last_amcl is None else stamp_ns(self.last_amcl.header.stamp)
            request_mono=time.monotonic_ns()
            self.trace.emit('amcl_nomotion_update_request',previous_stamp_ns=previous_stamp)
            self.get_logger().info('Requesting AMCL no-motion update')
            future=client.call_async(Empty.Request())
            rclpy.spin_until_future_complete(self,future,timeout_sec=5.0)
            if not future.done() or future.result() is None:
                raise RuntimeError('AMCL no-motion update service timed out; do not move')
            deadline=time.monotonic()+5.0
            while rclpy.ok():
                if (self.last_amcl is not None and self.last_amcl_mono>=request_mono
                    and time.monotonic_ns()-self.last_amcl_mono<=int(2e9)
                    and (previous_stamp is None or stamp_ns(self.last_amcl.header.stamp)>previous_stamp)):
                    self.trace.emit('amcl_nomotion_update_success',source_stamp_ns=stamp_ns(self.last_amcl.header.stamp))
                    self.get_logger().info('Fresh AMCL pose received')
                    return
                remaining=deadline-time.monotonic()
                if remaining<=0:break
                rclpy.spin_once(self,timeout_sec=min(.1,remaining))
            raise RuntimeError('No fresh AMCL pose after no-motion update; check localisation before motion')
        finally:
            self.destroy_client(client)

    def initial(self):
        c=self.cfg
        if c['publish_initial_pose']:
            p=self.pose(c['initial_x'],c['initial_y'],c['initial_yaw'])
            m=PoseWithCovarianceStamped();m.header=p.header;m.pose.pose=p.pose
            m.pose.covariance[0]=.25;m.pose.covariance[7]=.25;m.pose.covariance[35]=.0685389
            if self.pub.get_subscription_count()==0:raise RuntimeError('No initialpose subscriber')
            self.last_amcl=None;self.last_amcl_mono=None
            self.trace.emit('initialpose_publish',pose=pose_values(p.pose))
            self.pub.publish(m)
        self.spin_for(c['amcl_wait_s'])
        self.request_fresh_amcl()
        p=self.last_amcl.pose.pose
        self.trace.emit('initial_amcl',pose=pose_values(p))
        if not all(math.isfinite(v) for v in pose_values(p).values()):raise RuntimeError('Invalid AMCL pose')
        return p
    def goals(self,p):
        c=self.cfg;yaw=yaw_of(p.orientation);x=p.position.x;y=p.position.y
        if c['mode']=='e7':return list(zip(c['goal_x'],c['goal_y'],c['goal_yaw']))
        if c['mode']=='e3_linear':
            d=c['linear_distance_m'];return [(x+d*math.cos(yaw),y+d*math.sin(yaw),yaw)]
        return [(x,y,wrap(yaw+math.radians(c['rotation_deg'])))]
    def feedback(self,m,i):
        f=m.feedback;extra={}
        if hasattr(f,'current_pose'):extra['pose']=pose_values(f.current_pose.pose);extra['pose_stamp_ns']=stamp_ns(f.current_pose.header.stamp)
        for key in ('number_of_recoveries','distance_remaining'):
            if hasattr(f,key):extra[key]=getattr(f,key)
        self.trace.emit('action_feedback',goal_index=i,goal_uuid=bytes(m.goal_id.uuid).hex(),**extra)
    def wait_result(self,f):
        t=self.cfg['goal_timeout_s']
        if t>0:
            rclpy.spin_until_future_complete(self,f,timeout_sec=t)
            if not f.done():
                self.trace.emit('goal_timeout_cancel_requested')
                try:rclpy.spin_until_future_complete(self,self.goal_handle.cancel_goal_async(),timeout_sec=5)
                except Exception as e:self.trace.emit('cancel_exception',error=repr(e))
                raise RuntimeError('Goal timed out; stop using independent means and inspect')
        else:rclpy.spin_until_future_complete(self,f)
        if not f.done():raise RuntimeError('Goal result incomplete')
        return f.result()
    def run(self):
        if not self.active():raise RuntimeError('AMCL not active')
        if not self.action.wait_for_server(timeout_sec=15):raise RuntimeError('NavigateToPose unavailable')
        start_pose=self.initial()
        goals=self.goals(start_pose)
        self.trace.emit('goals_planned',goals=goals)
        self.get_logger().info(f'Fixed planned goals: {goals}')
        self.trace.emit('trial_start')
        statuses=[]
        for i,(x,y,yaw) in enumerate(goals,1):
            p=self.pose(x,y,yaw);g=NavigateToPose.Goal();g.pose=p
            self.trace.emit('goal_send',goal_index=i,pose=pose_values(p.pose),target_yaw=yaw)
            f=self.action.send_goal_async(g,feedback_callback=lambda m,j=i:self.feedback(m,j))
            rclpy.spin_until_future_complete(self,f)
            self.goal_handle=f.result()
            if self.goal_handle is None or not self.goal_handle.accepted:
                self.trace.emit('goal_rejected',goal_index=i);statuses.append('rejected');break
            uid=bytes(self.goal_handle.goal_id.uuid).hex()
            self.trace.emit('goal_accepted',goal_index=i,goal_uuid=uid)
            result=self.wait_result(self.goal_handle.get_result_async())
            self.trace.emit('goal_result_observed',goal_index=i,goal_uuid=uid,status=int(result.status),
                latest_amcl=None if self.last_amcl is None else pose_values(self.last_amcl.pose.pose),
                latest_amcl_stamp_ns=None if self.last_amcl is None else stamp_ns(self.last_amcl.header.stamp))
            statuses.append(int(result.status));self.goal_handle=None
            if result.status!=4:break
            # Only after the final goal: no dwell between E7 intermediate goals.
        self.trace.emit('trial_motion_end',statuses=statuses,complete=(len(statuses)==len(goals) and all(x==4 for x in statuses)))
        self.spin_for(self.cfg['after_goal_s'])
        self.trace.emit('trial_end',statuses=statuses)
def main():
    rclpy.init();n=None
    try:
        n=Navigator();n.run()
    except KeyboardInterrupt:
        if n is not None:n.trace.emit('trial_interrupted')
        # An action may still be active. Independent operator stop is required.
    except Exception as e:
        if n is not None:n.trace.emit('trial_error',error=repr(e))
        raise
    finally:
        if n is not None:n.trace.close();n.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
