"""Ideal differential-drive simulation with full circular-footprint collision."""
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from cleaner_interfaces.msg import RobotStatus, Inventory
from cleaner_app.robot.kinematics import Pose2D, Twist2D, simulate_step, wrap_angle
from cleaner_app.world.grid import GridMap
from cleaner_app.ros.common import latched_qos, parameter, quaternion, twist_message, yaw_of


class RobotNode(Node):
    def __init__(self):
        super().__init__('robot_node')
        self.pose = Pose2D(parameter(self,'spawn_x',2.5),parameter(self,'spawn_y',4.5),
                           parameter(self,'spawn_yaw',0.0))
        self.radius = parameter(self,'robot_radius',.25)
        self.max_linear = parameter(self,'max_linear_speed',.6)
        self.max_angular = parameter(self,'max_angular_speed',1.5)
        self.timeout = parameter(self,'command_timeout',.3)
        self.wheel_radius = parameter(self,'wheel_radius',.06)
        self.separation = parameter(self,'wheel_separation',.4)
        self.capacity = parameter(self,'container_capacity',4)
        self.mode = parameter(self,'initial_mode','auto')
        self.inventory_revision=-1; self.load=0
        self.grid = None
        self.command = Twist2D()
        self.command_time = -math.inf
        self.left = self.right = 0.0
        self.last_time = time.monotonic()
        self.odom_pub = self.create_publisher(Odometry,'/odom',10)
        self.joint_pub = self.create_publisher(JointState,'/joint_states',10)
        self.status_pub = self.create_publisher(RobotStatus,'/robot_status',10)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        fixed = TransformStamped()
        fixed.header.stamp = self.get_clock().now().to_msg()
        fixed.header.frame_id,fixed.child_frame_id = 'map','odom'
        fixed.transform.rotation.w = 1.
        self.static_tf.sendTransform(fixed)
        self.create_subscription(OccupancyGrid,'/map',self.on_map,latched_qos())
        self.create_subscription(Twist,'/cmd_vel',self.on_command,10)
        self.create_subscription(String,'/control/mode',self.on_mode,latched_qos())
        self.create_subscription(Inventory,'/world/inventory',self.on_inventory,latched_qos())
        self.create_timer(1/parameter(self,'control_rate',20.0),self.tick)

    def on_map(self,msg):
        if msg.header.frame_id != 'map' or abs(yaw_of(msg.info.origin.orientation)) > 1e-6:
            self.get_logger().error('Only unrotated maps in the map frame are supported')
            self.grid = None
            return
        try:
            occupied = np.array(msg.data).reshape(msg.info.height,msg.info.width) != 0
            self.grid = GridMap(occupied,msg.info.resolution,msg.info.origin.position.x,msg.info.origin.position.y)
            if not self.grid.is_free(self.pose.x,self.pose.y,self.radius):
                self.get_logger().error('Robot pose is not free for its footprint; translation is blocked')
        except ValueError as exc:
            self.grid = None
            self.get_logger().error(f'Invalid map: {exc}')

    def on_mode(self,msg):
        self.mode = msg.data
        self.command = Twist2D()
        self.command_time = -math.inf

    def on_inventory(self,msg):
        if msg.revision>=self.inventory_revision:
            self.inventory_revision=msg.revision
            self.load=msg.load; self.capacity=msg.capacity

    def on_command(self,msg):
        if not math.isfinite(msg.linear.x) or not math.isfinite(msg.angular.z):
            self.command = Twist2D()
            self.command_time = -math.inf
            return
        self.command = Twist2D(max(-self.max_linear,min(self.max_linear,msg.linear.x)),
                               max(-self.max_angular,min(self.max_angular,msg.angular.z)))
        self.command_time = time.monotonic()

    def tick(self):
        now = time.monotonic()
        dt = min(.1,max(1e-6,now-self.last_time))
        self.last_time = now
        command = self.command if now-self.command_time <= self.timeout and self.mode != 'stop' else Twist2D()
        old = self.pose
        if self.grid is not None:
            self.pose = simulate_step(old,command,dt,self.grid,self.radius)
        actual = Twist2D(((self.pose.x-old.x)*math.cos(old.yaw)+(self.pose.y-old.y)*math.sin(old.yaw))/dt,
                         wrap_angle(self.pose.yaw-old.yaw)/dt)
        self.left += (actual.linear-self.separation/2*actual.angular)/self.wheel_radius*dt
        self.right += (actual.linear+self.separation/2*actual.angular)/self.wheel_radius*dt
        stamp = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp = stamp; odom.header.frame_id='odom'; odom.child_frame_id='base_link'
        odom.pose.pose.position.x,odom.pose.pose.position.y = self.pose.x,self.pose.y
        odom.pose.pose.orientation = quaternion(self.pose.yaw)
        odom.twist.twist = twist_message(actual)
        self.odom_pub.publish(odom)
        tf = TransformStamped()
        tf.header = odom.header; tf.child_frame_id='base_link'
        tf.transform.translation.x,tf.transform.translation.y = self.pose.x,self.pose.y
        tf.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(tf)
        joints = JointState()
        joints.header.stamp=stamp
        joints.name=['left_wheel_joint','right_wheel_joint']
        joints.position=[self.left,self.right]
        joints.velocity=[(actual.linear-self.separation/2*actual.angular)/self.wheel_radius,
                         (actual.linear+self.separation/2*actual.angular)/self.wheel_radius]
        self.joint_pub.publish(joints)
        status = RobotStatus()
        status.header.stamp=stamp; status.header.frame_id='map'
        status.mode=self.mode; status.load=self.load; status.capacity=self.capacity
        blocked = abs(command.linear)>.01 and abs(actual.linear)<.001
        status.state = 'waiting_for_map' if self.grid is None else 'blocked' if blocked else 'moving' if abs(actual.linear)+abs(actual.angular)>.001 else 'idle'
        status.message = f'Container {self.load}/{self.capacity}'
        self.status_pub.publish(status)


def main(args=None):
    rclpy.init(args=args)
    node=RobotNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
