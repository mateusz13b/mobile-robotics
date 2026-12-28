"""Keyboard velocity commands with explicit manual/auto/stop selection."""
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger

from cleaner_interfaces.srv import SetMode
from cleaner_app.robot.kinematics import Twist2D
from cleaner_app.ros.common import parameter, twist_message


def main(args=None):
    if not sys.stdin.isatty():
        print('Teleop requires an interactive terminal. Open Windows Terminal and run the teleop script.')
        return
    rclpy.init(args=args)
    node=Node('teleop')
    publisher=node.create_publisher(Twist,'/manual/cmd_vel',10)
    mode_client=node.create_client(SetMode,'/control/set_mode')
    stop_client=node.create_client(Trigger,'/control/stop')
    speed=parameter(node,'max_linear_speed',.6)
    turn=parameter(node,'max_angular_speed',1.5)
    settings=termios.tcgetattr(sys.stdin)

    def mode(value):
        if not mode_client.wait_for_service(timeout_sec=2.):
            print('Control service unavailable; start the demo first.')
            return False
        future=mode_client.call_async(SetMode.Request(mode=value))
        rclpy.spin_until_future_complete(node,future,timeout_sec=2.)
        if not future.done():
            print('Mode request timed out.')
            return False
        result=future.result()
        print('\r\n'+result.message)
        return result.success

    command=Twist2D(); last_key=-100.
    try:
        if not mode('manual'):
            return
        print('\nRobot 1: click this terminal, hold WASD (Russian layout also supported).\n'
              'W/S forward/back; A/D rotate; SPACE stop; X latch STOP; M manual; U auto.\n'
              'Selecting AUTO does not resume a previous goal. Ctrl+C exits and stops.\n')
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            if select.select([sys.stdin],[],[],.04)[0]:
                key=sys.stdin.read(1).lower().translate(str.maketrans({'ц':'w','ф':'a','ы':'s','в':'d'}))
                if key=='\x03': break
                if key=='m':
                    command=Twist2D(); publisher.publish(twist_message()); mode('manual')
                elif key=='u':
                    command=Twist2D(); publisher.publish(twist_message()); mode('auto')
                elif key=='x':
                    command=Twist2D(); publisher.publish(twist_message())
                    if stop_client.service_is_ready(): stop_client.call_async(Trigger.Request())
                    print('\r\nSTOP latched; press M for manual or U for auto.')
                else:
                    command={'w':Twist2D(speed,0.),'s':Twist2D(-speed,0.),
                             'a':Twist2D(0.,turn),'d':Twist2D(0.,-turn)}.get(key,Twist2D())
                last_key=time.monotonic()
            publisher.publish(twist_message(command if time.monotonic()-last_key<.2 else Twist2D()))
            rclpy.spin_once(node,timeout_sec=0.)
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin,termios.TCSADRAIN,settings)
        if rclpy.ok():
            publisher.publish(twist_message())
            if stop_client.service_is_ready():
                future=stop_client.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(node,future,timeout_sec=.5)
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
