"""Passive local odometry/command/AMCL observation. Run on the robot for Wi-Fi."""
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist,PoseWithCovarianceStamped
from .experiment_log import EventLog,stamp_ns,pose_values,twist_values
class Observer(Node):
    def __init__(self):
        super().__init__('experiment_observer')
        self.declare_parameter('role','robot')
        role=self.get_parameter('role').value
        if role not in ('robot','pc'):raise ValueError('role must be robot or pc')
        self.trace=EventLog(self,'observer_'+role)
        # Robot-local subscription only; preserve existing DDS topology.
        if role=='robot':
            self.create_subscription(Odometry,'/odom',self.odom,10)
        else:
            self.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',self.amcl,10)
        self.create_subscription(Twist,'/cmd_vel',self.cmd,10)
    def odom(self,m):self.trace.emit('odom',source_stamp_ns=stamp_ns(m.header.stamp),pose=pose_values(m.pose.pose),twist=twist_values(m.twist.twist))
    def amcl(self,m):self.trace.emit('amcl',source_stamp_ns=stamp_ns(m.header.stamp),pose=pose_values(m.pose.pose))
    def cmd(self,m):self.trace.emit('cmd_vel_observed',**twist_values(m))
def main():
    rclpy.init();n=None
    try:
        n=Observer();rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:
        if n is not None:n.trace.close();n.destroy_node()
        if rclpy.ok():rclpy.shutdown()
