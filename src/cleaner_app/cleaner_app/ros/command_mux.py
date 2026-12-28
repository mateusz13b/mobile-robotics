"""The sole publisher of actuator commands; fail-safe source selection."""
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import Trigger

from cleaner_interfaces.srv import SetMode
from cleaner_app.control.mux import CommandMux
from cleaner_app.ros.common import latched_qos, parameter, twist_message


class CommandMuxNode(Node):
    def __init__(self):
        super().__init__('command_mux')
        self.mux=CommandMux(parameter(self,'command_timeout',.3),parameter(self,'initial_mode','auto'),
                            parameter(self,'max_linear_speed',.6),parameter(self,'max_angular_speed',1.5))
        self.output_pub=self.create_publisher(Twist,'/cmd_vel',10)
        self.mode_pub=self.create_publisher(String,'/control/mode',latched_qos())
        self.mode_pub.publish(String(data=self.mux.mode))
        self.create_subscription(Twist,'/manual/cmd_vel',lambda m:self.on_command('manual',m),10)
        self.create_subscription(Twist,'/autonomy/cmd_vel',lambda m:self.on_command('auto',m),10)
        self.create_service(SetMode,'/control/set_mode',self.set_mode)
        self.create_service(Trigger,'/control/stop',self.stop)
        self.create_timer(1/parameter(self,'control_rate',20.0),self.tick)

    def on_command(self,source,msg):
        try:
            self.mux.update(source,msg.linear.x,msg.angular.z,time.monotonic())
        except ValueError as exc:
            self.mux.stop()
            self.publish_mode()
            self.get_logger().warning(f'Invalid command; latched STOP: {exc}')

    def publish_mode(self):
        self.output_pub.publish(twist_message())
        self.mode_pub.publish(String(data=self.mux.mode))

    def set_mode(self,request,response):
        try:
            self.mux.set_mode(request.mode.strip().lower())
            self.publish_mode()
            response.success=True; response.message=f'Mode: {self.mux.mode}; previous commands cleared'
        except ValueError as exc:
            response.success=False; response.message=str(exc)
        return response

    def stop(self,request,response):
        self.mux.stop(); self.publish_mode()
        response.success=True; response.message='STOP latched; explicitly select manual or auto to move again'
        return response

    def tick(self):
        self.output_pub.publish(twist_message(self.mux.output(time.monotonic())))


def main(args=None):
    rclpy.init(args=args)
    node=CommandMuxNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok(): node.output_pub.publish(twist_message())
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
