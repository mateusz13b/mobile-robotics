"""Own the static map, obstacle set and finite waste list (no collection yet)."""
import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from visualization_msgs.msg import Marker, MarkerArray

from cleaner_interfaces.msg import Waste, WasteArray
from cleaner_app.world.grid import GridMap
from cleaner_app.world.generation import generate_world
from cleaner_app.ros.common import latched_qos, parameter


class WorldNode(Node):
    def __init__(self):
        super().__init__('world_node')
        path = parameter(self,'map_path','')
        resolution = parameter(self,'map_resolution',.01)
        spawn = (parameter(self,'spawn_x',2.5),parameter(self,'spawn_y',4.5))
        self.station = (parameter(self,'station_x',2.5),parameter(self,'station_y',4.5))
        self.world = generate_world(
            GridMap.from_png(path,resolution),seed=parameter(self,'seed',42),
            num_cabinets=parameter(self,'num_cabinets',4),num_tables=parameter(self,'num_tables',4),
            waste_count=parameter(self,'waste_count',10),robot_radius=parameter(self,'robot_radius',.25),
            safety_margin=parameter(self,'safety_margin',.05),
            min_gap=parameter(self,'min_obstacle_gap',.15),
            max_attempts=parameter(self,'placement_attempts',300),
            protected_radius=parameter(self,'protected_radius',.6),anchors=(spawn,self.station))
        self.map_pub = self.create_publisher(OccupancyGrid,'/map',latched_qos())
        self.marker_pub = self.create_publisher(MarkerArray,'/world/markers',latched_qos())
        self.waste_pub = self.create_publisher(WasteArray,'/world/waste',latched_qos())
        self.publish_world()
        requested = self.get_parameter('num_cabinets').value+self.get_parameter('num_tables').value
        message = f'World ready: {len(self.world.obstacles)}/{requested} obstacles, {len(self.world.waste)} waste items; {self.world.attempts} attempts'
        (self.get_logger().info if len(self.world.obstacles)==requested else self.get_logger().warning)(message)

    def marker(self,identity,kind,x,y,z,sx,sy,sz,color,namespace):
        marker = Marker()
        marker.header.frame_id = 'map'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns,marker.id,marker.type = namespace,identity,kind
        marker.action = Marker.ADD
        marker.pose.position.x,marker.pose.position.y,marker.pose.position.z = float(x),float(y),float(z)
        marker.pose.orientation.w = 1.
        marker.scale.x,marker.scale.y,marker.scale.z = float(sx),float(sy),float(sz)
        marker.color.r,marker.color.g,marker.color.b,marker.color.a = (*map(float,color),1.)
        return marker

    def publish_world(self):
        grid = self.world.grid
        msg = OccupancyGrid()
        msg.header.frame_id = 'map'; msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = float(grid.resolution)
        msg.info.width,msg.info.height = grid.shape[1],grid.shape[0]
        msg.info.origin.position.x,msg.info.origin.position.y = grid.origin_x,grid.origin_y
        msg.info.origin.orientation.w = 1.
        msg.data = (grid.occupied.astype('int8')*100).ravel().tolist()
        self.map_pub.publish(msg)
        markers = MarkerArray()
        for i,item in enumerate(self.world.obstacles):
            table = item.kind=='table'
            width = item.size*2 if table else item.size
            height = .40 if table else .55
            markers.markers.append(self.marker(i,Marker.CYLINDER if table else Marker.CUBE,
                item.x,item.y,height/2,width,width,height,(.65,.36,.15) if table else (.45,.24,.12),'obstacles'))
        x,y = self.station
        markers.markers.append(self.marker(0,Marker.CYLINDER,x,y,.015,.6,.6,.03,(.05,.65,.25),'station'))
        label = self.marker(0,Marker.TEXT_VIEW_FACING,x,y,.65,0.,0.,.16,(.05,.8,.25),'station_label')
        label.text = 'STATION'
        markers.markers.append(label)
        array = WasteArray()
        array.header = msg.header
        for item in self.world.waste:
            waste = Waste()
            waste.id,waste.kind = item.id,item.kind
            waste.position.x,waste.position.y = item.x,item.y
            waste.radius = item.radius
            array.items.append(waste)
            color = {'plastic':(.95,.8,.1),'glass':(.15,.8,.95),'organic':(.3,.75,.2)}[item.kind]
            markers.markers.append(self.marker(item.id,Marker.CYLINDER,item.x,item.y,.025,
                item.radius*2,item.radius*2,.05,color,'waste'))
        self.waste_pub.publish(array)
        self.marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = WorldNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
