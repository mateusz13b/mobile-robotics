"""Opt-in end-to-end ROS check, isolated from the interactive demo.

RUN_ROS_TESTS=1 python3 -m pytest -q tests -m ros
Source the built workspace first. This test owns its launch process.
"""

import math
import os
from pathlib import Path
import signal
import re
import subprocess
import time

import pytest

_ROS_ENABLED = os.environ.get('RUN_ROS_TESTS') == '1'
pytestmark = [pytest.mark.ros, pytest.mark.skipif(not _ROS_ENABLED,
              reason='Set RUN_ROS_TESTS=1 after sourcing the workspace')]

if _ROS_ENABLED:
    import numpy as np
    import rclpy
    from rclpy.action import ActionClient
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import OccupancyGrid, Odometry
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from tf2_ros import Buffer, TransformListener
    from cleaner_interfaces.action import NavigateToPose
    from cleaner_interfaces.msg import RobotStatus
    from cleaner_interfaces.srv import SetMode
    from cleaner_app.world.grid import GridMap


class Runtime:
    def __init__(self,node,context,process,logfile):
        self.node,self.context,self.process,self.logfile=node,context,process,logfile
        self.executor=SingleThreadedExecutor(context=context)
        self.executor.add_node(node)
        self.latest={}
        self.commands=[]
        self.feedback=[]
        latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subs=[
            node.create_subscription(OccupancyGrid,'/map',lambda m:self.latest.update(map=m),latched),
            node.create_subscription(Odometry,'/odom',lambda m:self.latest.update(odom=m),10),
            node.create_subscription(RobotStatus,'/robot_status',lambda m:self.latest.update(status=m),10),
            node.create_subscription(String,'/control/mode',lambda m:self.latest.update(mode=m.data),latched),
            node.create_subscription(Twist,'/cmd_vel',self.commands.append,10),
        ]
        self.goal_pub=node.create_publisher(PoseStamped,'/goal_pose',10)
        self.manual_pub=node.create_publisher(Twist,'/manual/cmd_vel',10)
        self.auto_pub=node.create_publisher(Twist,'/autonomy/cmd_vel',10)
        self.mode_client=node.create_client(SetMode,'/control/set_mode')
        self.stop_client=node.create_client(Trigger,'/control/stop')
        self.action=ActionClient(node,NavigateToPose,'/navigate_to_pose')
        self.buffer=Buffer()
        self.tf_listener=TransformListener(self.buffer,node)

    def details(self):
        text=self.logfile.read_text(errors='replace') if self.logfile.exists() else ''
        return f'latest={self.latest.get("status")}\nlaunch tail:\n{text[-5000:]}'

    def spin(self,seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            assert self.process.poll() is None,self.details()
            self.executor.spin_once(timeout_sec=.03)

    def until(self,predicate,timeout=10):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            if predicate():
                return
            self.spin(.03)
        assert predicate(),self.details()

    def future(self,future,timeout=10):
        self.until(future.done,timeout)
        result=future.result()
        assert result is not None,self.details()
        return result

    def set_mode(self,value):
        request=SetMode.Request();request.mode=value
        result=self.future(self.mode_client.call_async(request))
        assert result.success,result.message
        self.until(lambda:self.latest.get('mode')==value)

    def pose(self):
        p=self.latest['odom'].pose.pose.position
        return p.x,p.y

    def message(self,point):
        message=PoseStamped()
        message.header.frame_id='map'
        message.header.stamp=self.node.get_clock().now().to_msg()
        message.pose.position.x,message.pose.position.y=map(float,point)
        message.pose.orientation.w=1.0
        return message

    def send_goal(self,point):
        goal=NavigateToPose.Goal();goal.target=self.message(point)
        return self.future(self.action.send_goal_async(goal,feedback_callback=self.feedback.append))

    def nearby_goal(self,distance=.5):
        msg=self.latest['map']
        grid=GridMap(np.array(msg.data).reshape(msg.info.height,msg.info.width)!=0,
                     msg.info.resolution,msg.info.origin.position.x,msg.info.origin.position.y)
        x,y=self.pose()
        for dx,dy in [(distance,0),(0,distance),(-distance,0),(0,-distance)]:
            point=x+dx,y+dy
            if grid.is_free(*point,.30) and grid.segment_is_free((x,y),point,.30):
                return point
        raise AssertionError('No short unobstructed integration target available')

    def stopped(self):
        return bool(self.commands) and abs(self.commands[-1].linear.x)<1e-8 and abs(self.commands[-1].angular.z)<1e-8


@pytest.fixture
def runtime(tmp_path,monkeypatch):
    domain=os.environ.get('CLEANER_TEST_DOMAIN_ID','73')
    monkeypatch.setenv('ROS_DOMAIN_ID',domain)
    monkeypatch.setenv('ROS_LOCALHOST_ONLY','1')
    log_path=tmp_path/'launch.log'
    logfile=log_path.open('w')
    process=subprocess.Popen(['ros2','launch','cleaner_bringup','demo.launch.py','rviz:=false','seed:=42'],
                             env=os.environ.copy(),start_new_session=True,stdout=logfile,stderr=subprocess.STDOUT)
    context=Context()
    rclpy.init(context=context)
    node=rclpy.create_node('independent_integration_check',context=context)
    running=Runtime(node,context,process,log_path)
    try:
        running.until(lambda:all(key in running.latest for key in ['map','odom','status','mode'])
                      and running.mode_client.service_is_ready() and running.stop_client.service_is_ready()
                      and running.action.server_is_ready(),timeout=60)
        yield running
    finally:
        running.executor.remove_node(node)
        running.executor.shutdown()
        node.destroy_node()
        if context.ok():
            rclpy.shutdown(context=context)
        if process.poll() is None:
            os.killpg(process.pid,signal.SIGINT)
            try:
                process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGTERM)
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid,signal.SIGKILL)
                    process.wait(timeout=5)
        logfile.close()


def test_headless_navigation_preemption_and_stop(runtime):
    r=runtime
    r.set_mode('auto')
    r.spin(.4)
    start=r.pose()

    # Invalid targets must not produce actuator motion.
    invalid=r.send_goal((-1.0,-1.0))
    if invalid.accepted:
        result=r.future(invalid.get_result_async(),timeout=10)
        assert not result.result.success
    r.spin(.4)
    assert math.dist(start,r.pose())<.02
    assert r.stopped()

    # A finite XY coordinate is insufficient when the orientation is not a quaternion.
    bad_orientation=NavigateToPose.Goal()
    bad_orientation.target=r.message(start)
    bad_orientation.target.pose.orientation.w=0.0
    invalid=r.future(r.action.send_goal_async(bad_orientation))
    if invalid.accepted:
        result=r.future(invalid.get_result_async(),timeout=10)
        assert not result.result.success
    r.spin(.2)
    assert math.dist(start,r.pose())<.02
    assert r.stopped()

    # A real action must execute, return success and leave zero commands.
    target=r.nearby_goal(.5)
    handle=r.send_goal(target)
    assert handle.accepted
    result=r.future(handle.get_result_async(),timeout=30)
    assert result.result.success,result.result.message
    assert math.dist(target,r.pose())<=.10
    r.until(r.stopped)
    assert r.feedback,'No action feedback was published'
    assert all(math.isfinite(f.feedback.distance_remaining) and f.feedback.distance_remaining>=0 for f in r.feedback)
    r.buffer.lookup_transform('map','base_link',rclpy.time.Time())

    # Topic goals are a supported RViz interface, independent of the action client.
    topic_target=r.nearby_goal(.4)
    r.until(lambda:r.goal_pub.get_subscription_count()>0)
    r.goal_pub.publish(r.message(topic_target))
    r.until(lambda:math.dist(topic_target,r.pose())<=.10,timeout=30)
    r.until(r.stopped)

    # Manual selection cancels autonomous execution; stale auto commands cannot resume.
    target=r.nearby_goal(.5)
    active=r.send_goal(target)
    assert active.accepted
    r.spin(.2)
    r.set_mode('manual')
    cancelled=r.future(active.get_result_async(),timeout=10)
    assert not cancelled.result.success
    r.until(r.stopped)
    paused=r.pose()
    r.spin(.5)
    assert math.dist(paused,r.pose())<.02

    manual=Twist();manual.angular.z=.3
    for _ in range(5):
        r.manual_pub.publish(manual)
        r.spin(.05)
    assert any(abs(command.angular.z)>.1 for command in r.commands[-10:])
    response=r.future(r.stop_client.call_async(Trigger.Request()))
    assert response.success,response.message
    r.until(r.stopped)
    before=r.pose()
    forbidden=Twist();forbidden.linear.x=.4;forbidden.angular.z=.5
    for _ in range(6):
        r.manual_pub.publish(forbidden)
        r.auto_pub.publish(forbidden)
        r.spin(.05)
    assert r.stopped()
    assert math.dist(before,r.pose())<.02
    r.set_mode('auto')
    r.spin(.4)
    assert r.stopped(),'Old autonomous command resumed after stop/mode transition'
    # Pause only the robot process created by this fixture: stale odometry must
    # abort navigation rather than continuing to command from an old pose.
    active=r.send_goal(r.nearby_goal(.5))
    assert active.accepted
    r.spin(.15)
    matches=re.findall(r'\[robot_node-\d+\]: process started with pid \[(\d+)\]',
                       r.logfile.read_text(errors='replace'))
    assert len(matches)==1,r.details()
    robot_pid=int(matches[0])
    commandline=Path(f'/proc/{robot_pid}/cmdline').read_bytes().replace(b'\x00',b' ')
    assert b'robot_node' in commandline
    try:
        os.kill(robot_pid,signal.SIGSTOP)
        result=r.future(active.get_result_async(),timeout=3)
        assert not result.result.success
        assert any(word in result.result.message.lower() for word in ('odom','stale','unavailable'))
        r.until(r.stopped,timeout=2)
    finally:
        os.kill(robot_pid,signal.SIGCONT)
    r.spin(.3)

    assert all(math.isfinite(c.linear.x) and math.isfinite(c.angular.z)
               and abs(c.linear.x)<=.600001 and abs(c.angular.z)<=1.500001 for c in r.commands)
