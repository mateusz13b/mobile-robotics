"""Navigate to a single map pose; mission selection/collection is a later stage."""
from __future__ import annotations

from dataclasses import dataclass
from collections import deque
import math
import threading
import time

import numpy as np
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from std_msgs.msg import String

from cleaner_interfaces.action import NavigateToPose
from cleaner_app.control.follower import PathFollower
from cleaner_app.planning.astar import PlanningError, plan_path
from cleaner_app.robot.kinematics import Pose2D, Twist2D, simulate_step, wrap_angle
from cleaner_app.world.grid import GridMap
from cleaner_app.ros.common import latched_qos, parameter, quaternion, twist_message, yaw_of


@dataclass
class Session:
    target: Pose2D
    state: str = 'planning'
    done: bool = False
    success: bool = False
    message: str = ''
    best_progress: float = math.inf
    progress_time: float = 0.0
    progress_key: tuple = ()
    action_id: bytes | None = None


class NavigationNode(Node):
    def __init__(self):
        super().__init__('navigation_node')
        self.lock=threading.RLock()
        self.group=ReentrantCallbackGroup()
        self.radius=parameter(self,'robot_radius',.25)+parameter(self,'safety_margin',.05)
        self.max_linear=parameter(self,'max_linear_speed',.6)
        self.max_angular=parameter(self,'max_angular_speed',1.5)
        self.goal_tolerance=parameter(self,'goal_tolerance',.08)
        self.planner_timeout=parameter(self,'planner_timeout',3.0)
        self.max_expansions=parameter(self,'max_plan_expansions',400000)
        self.progress_timeout=parameter(self,'progress_timeout',8.0)
        self.odom_timeout=parameter(self,'odom_timeout',.5)
        self.mode=parameter(self,'initial_mode','auto')
        self.grid=None; self.pose=None; self.session=None
        self.cancelled_goals=deque(maxlen=256)
        self.last_odom_time=-math.inf
        self.follower=PathFollower(self.max_linear,self.max_angular,self.goal_tolerance)
        self.status='idle'
        self.command_pub=self.create_publisher(Twist,'/autonomy/cmd_vel',10)
        self.path_pub=self.create_publisher(Path,'/planned_path',latched_qos())
        self.status_pub=self.create_publisher(String,'/navigation/status',latched_qos())
        self.create_subscription(OccupancyGrid,'/map',self.on_map,latched_qos(),callback_group=self.group)
        self.create_subscription(Odometry,'/odom',self.on_odom,10,callback_group=self.group)
        self.create_subscription(String,'/control/mode',self.on_mode,latched_qos(),callback_group=self.group)
        self.create_subscription(PoseStamped,'/goal_pose',self.on_goal_pose,10,callback_group=self.group)
        self.server=ActionServer(self,NavigateToPose,'/navigate_to_pose',self.execute,
                                 goal_callback=self.accept_goal,cancel_callback=self.cancel_goal,
                                 callback_group=self.group)
        self.create_timer(1/parameter(self,'control_rate',20.0),self.tick,callback_group=self.group)
        self.set_status('idle: waiting for a goal')

    def set_status(self,message):
        self.status=message
        self.status_pub.publish(String(data=message))

    def on_map(self,msg):
        try:
            if msg.header.frame_id != 'map' or abs(yaw_of(msg.info.origin.orientation)) > 1e-6:
                raise ValueError('Expected an unrotated map in the map frame')
            grid=GridMap(np.array(msg.data).reshape(msg.info.height,msg.info.width)!=0,
                         msg.info.resolution,msg.info.origin.position.x,msg.info.origin.position.y)
        except ValueError as exc:
            with self.lock:
                self.grid=None
                self.finish(self.session,False,f'Invalid map: {exc}')
            return
        with self.lock:
            # A new map invalidates the plan; reissuing a target explicitly plans
            # against the new revision instead of driving an obsolete path.
            if self.grid is not None and self.session and not self.session.done:
                self.finish(self.session,False,'Map changed; submit the goal again to replan')
            self.grid=grid

    def on_odom(self,msg):
        with self.lock:
            p,q=msg.pose.pose.position,msg.pose.pose.orientation
            if not all(math.isfinite(v) for v in (p.x,p.y,q.x,q.y,q.z,q.w)):
                self.pose=None
                self.last_odom_time=-math.inf
                self.finish(self.session,False,'Invalid odometry')
                return
            self.pose=Pose2D(msg.pose.pose.position.x,msg.pose.pose.position.y,yaw_of(msg.pose.pose.orientation))
            self.last_odom_time=time.monotonic()

    def on_mode(self,msg):
        with self.lock:
            self.mode=msg.data
            if self.mode != 'auto' and self.session and not self.session.done:
                self.finish(self.session,False,f'Navigation cancelled by {self.mode} mode')

    def validate(self,msg):
        if self.mode != 'auto':
            raise PlanningError('Select auto mode before submitting a navigation goal')
        if self.grid is None or self.pose is None or time.monotonic()-self.last_odom_time>self.odom_timeout:
            raise PlanningError('Waiting for map and fresh odometry')
        if msg.header.frame_id not in ('','map'):
            raise PlanningError('Goal must be expressed in the map frame')
        p,q=msg.pose.position,msg.pose.orientation
        if not all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w)):
            raise PlanningError('Goal pose must be finite')
        norm=math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)
        if abs(norm-1.)>1e-3 or abs(q.x)>1e-6 or abs(q.y)>1e-6:
            raise PlanningError('Goal orientation must be a unit planar quaternion')
        self.grid.world_to_cell(p.x,p.y)
        if not self.grid.is_free(p.x,p.y,self.radius):
            raise PlanningError('Goal is occupied or lacks robot clearance')
        return Pose2D(p.x,p.y,yaw_of(q))

    def accept_goal(self,request):
        with self.lock:
            try:
                self.validate(request.target)
            except ValueError as exc:
                self.set_status(f'rejected: {exc}')
                self.get_logger().warning(str(exc))
                return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def cancel_goal(self,handle):
        with self.lock:
            identity=bytes(handle.goal_id.uuid)
            self.cancelled_goals.append(identity)
            if self.session and self.session.action_id==identity:
                self.finish(self.session,False,'Cancelled by action client')
        return CancelResponse.ACCEPT

    def begin(self,msg,action_id=None):
        with self.lock:
            try:
                target=self.validate(msg)
            except ValueError as exc:
                self.set_status(f'rejected: {exc}')
                raise PlanningError(str(exc)) from exc
            if self.session and not self.session.done:
                self.finish(self.session,False,'Superseded by a new goal')
            session=Session(target,progress_time=time.monotonic(),action_id=action_id)
            self.session=session
            if action_id in self.cancelled_goals:
                self.finish(session,False,'Cancelled before planning')
                return session
            grid,pose=self.grid,self.pose
            self.follower.cancel()
            self.command_pub.publish(twist_message())
            self.set_status('planning')
        try:
            route=plan_path(grid,(pose.x,pose.y),(target.x,target.y),self.radius,
                            self.max_expansions,self.planner_timeout)
        except (ValueError,PlanningError) as exc:
            with self.lock:
                self.finish(session,False,str(exc))
            return session
        with self.lock:
            # Planning runs without the lock. A mode change, newer goal, map
            # revision, or cancellation invalidates this exact session object.
            if self.session is not session or session.done or self.mode!='auto' or self.grid is not grid:
                self.finish(session,False,'Planning was cancelled')
                return session
            self.follower.set_path(route.path)
            session.state='following'; session.progress_time=time.monotonic()
            path=Path(); path.header.frame_id='map'; path.header.stamp=self.get_clock().now().to_msg()
            for x,y in route.path:
                point=PoseStamped(); point.header=path.header
                point.pose.position.x,point.pose.position.y=float(x),float(y)
                point.pose.orientation.w=1.
                path.poses.append(point)
            self.path_pub.publish(path)
            self.set_status('following')
        return session

    def finish(self,session,success,message):
        if session is None or session.done:
            return
        session.done=True; session.success=success; session.message=message
        session.state='succeeded' if success else 'failed'
        if self.session is session:
            self.follower.cancel()
            self.command_pub.publish(twist_message())
            self.set_status(f'{session.state}: {message}')

    def on_goal_pose(self,msg):
        try:
            self.begin(msg)
        except PlanningError as exc:
            self.get_logger().warning(str(exc))

    def execute(self,handle):
        try:
            session=self.begin(handle.request.target,bytes(handle.goal_id.uuid))
        except PlanningError as exc:
            handle.abort()
            return NavigateToPose.Result(success=False,message=str(exc))
        while rclpy.ok():
            with self.lock:
                if handle.is_cancel_requested:
                    self.finish(session,False,'Cancelled by action client')
                    handle.canceled()
                    return NavigateToPose.Result(success=False,message=session.message)
                if session.done:
                    if session.success: handle.succeed()
                    else: handle.abort()
                    return NavigateToPose.Result(success=session.success,message=session.message)
                feedback=NavigateToPose.Feedback()
                feedback.state=session.state
                feedback.distance_remaining=float(math.hypot(session.target.x-self.pose.x,session.target.y-self.pose.y)) if self.pose else math.inf
                handle.publish_feedback(feedback)
            time.sleep(.05)
        return NavigateToPose.Result(success=False,message='ROS shutdown')

    def tick(self):
        with self.lock:
            session=self.session
            if session is None or session.done or session.state=='planning':
                return
            if (self.mode!='auto' or self.pose is None or self.grid is None or
                    time.monotonic()-self.last_odom_time>self.odom_timeout):
                self.finish(session,False,'Navigation inputs stale/unavailable or auto mode disabled')
                return
            command=self.follower.command(self.pose)
            if self.follower.done:
                error=wrap_angle(session.target.yaw-self.pose.yaw)
                if abs(error)<=.06:
                    self.finish(session,True,'Goal reached')
                    return
                session.state='aligning'
                command=Twist2D(
                    0.0,max(-self.max_angular,min(self.max_angular,3*error)))
                progress=abs(error)
                key=('aligning',)
            else:
                point=self.follower.path[self.follower.index]
                heading=math.atan2(point[1]-self.pose.y,point[0]-self.pose.x)
                distance=math.hypot(point[0]-self.pose.x,point[1]-self.pose.y)
                # The heading contribution counts progress while turning in place.
                progress=distance+.3*abs(wrap_angle(heading-self.pose.yaw))
                key=('following',self.follower.index)
            now=time.monotonic()
            if key!=session.progress_key or progress<session.best_progress-.005:
                session.progress_key=key; session.best_progress=progress; session.progress_time=now
            elif now-session.progress_time>self.progress_timeout:
                self.finish(session,False,'Progress watchdog: robot is not advancing')
                return
            if abs(command.linear)>0:
                prediction=simulate_step(self.pose,command,.15,self.grid,self.radius)
                expected=abs(command.linear)*.15
                actual=math.hypot(prediction.x-self.pose.x,prediction.y-self.pose.y)
                if actual<expected*.9:
                    self.finish(session,False,'Path is blocked; submit a new goal to replan')
                    return
            self.command_pub.publish(twist_message(command))


def main(args=None):
    rclpy.init(args=args)
    node=NavigationNode()
    executor=MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok(): node.command_pub.publish(twist_message())
        executor.shutdown(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
