"""How to carry the simulated robot somewhere else."""
import math

from ros_gz_interfaces.srv import SetEntityPose

SERVICE = '/world/building/set_pose'


def kidnap_request(x, y, heading):
    request = SetEntityPose.Request()
    request.entity.name = 'rover'
    request.entity.type = request.entity.MODEL
    request.pose.position.x, request.pose.position.y = x, y
    request.pose.position.z = 0.02
    request.pose.orientation.z = math.sin(heading / 2)
    request.pose.orientation.w = math.cos(heading / 2)
    return request
