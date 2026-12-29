import math

from geometry_msgs.msg import Quaternion, Twist
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from cleaner_app.robot.kinematics import Twist2D


def latched_qos():
    return QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


def parameter(node,name,default):
    return node.declare_parameter(name,default).value


def quaternion(yaw):
    return Quaternion(z=math.sin(yaw/2),w=math.cos(yaw/2))


def yaw_of(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))


def twist_message(command=Twist2D()):
    result = Twist()
    result.linear.x = float(command.linear)
    result.angular.z = float(command.angular)
    return result


def inventory_message(snapshot,stamp):
    from cleaner_interfaces.msg import Inventory
    result=Inventory()
    result.header.stamp=stamp; result.header.frame_id='map'
    for field in ('revision','load','capacity','collected_total','unloaded_total',
                  'remaining','unload_count'):
        setattr(result,field,int(getattr(snapshot,field)))
    result.carried_ids=list(snapshot.carried_ids)
    result.unload_history=list(snapshot.unload_history)
    return result
