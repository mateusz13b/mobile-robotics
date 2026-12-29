"""Finite collection mission; ROS callbacks never block on planning or actions."""
from concurrent.futures import ThreadPoolExecutor
import math
import time
import uuid

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from cleaner_interfaces.action import NavigateToPose
from cleaner_interfaces.msg import Inventory, MissionStatus, WasteArray
from cleaner_interfaces.srv import CollectWaste, SetMode, Unload
from cleaner_app.mission.controller import MissionController
from cleaner_app.mission.selection import choose_target
from cleaner_app.robot.kinematics import Pose2D
from cleaner_app.world.generation import WasteItem
from cleaner_app.world.grid import GridMap
from cleaner_app.ros.common import latched_qos, parameter, quaternion, yaw_of


REJECTION_PATIENCE=20.  # s


class MissionNode(Node):
    def __init__(self):
        super().__init__('mission_node')
        self.controller=MissionController()
        self.radius=parameter(self,'robot_radius',.25)+parameter(self,'safety_margin',.05)
        self.station=(parameter(self,'station_x',2.5),parameter(self,'station_y',4.5))
        self.pickup=parameter(self,'pickup_distance',.35)
        self.dock=parameter(self,'station_radius',.15)
        self.stopped_duration=parameter(self,'stopped_duration',.2)
        self.odom_timeout=parameter(self,'inventory_odom_timeout',.5)
        self.retry_limit=parameter(self,'mission_retry_limit',2)
        self.service_timeout=parameter(self,'mission_service_timeout',3.)
        self.navigation_timeout=parameter(self,'mission_navigation_timeout',120.)
        self.selection_timeout=parameter(self,'mission_selection_timeout',6.)
        self.autostart=parameter(self,'autostart_mission',False)
        self.grid=None; self.pose=None; self.inventory=None; self.waste=None
        self.last_odom=-math.inf; self.stopped_since=None; self.mode='stop'
        self.excluded=set(); self.retries={}; self.target_id=-1
        self.pool=ThreadPoolExecutor(max_workers=1,thread_name_prefix='pickup_planner')
        self.selection=None; self.selection_token=-1; self.selection_revision=-1
        self.nav_future=None; self.nav_handle=None; self.nav_result=None
        self.nav_token=-1; self.nav_started=0.; self.returning=False
        self.operation=None; self.operation_future=None; self.operation_started=0.; self.next_operation=0.
        self.rejected_since=None
        self.mode_future=None; self.mode_started=0.; self.wait_started=time.monotonic()
        self.last_marker=0.; self.last_status=None
        self.navigation=ActionClient(self,NavigateToPose,'/navigate_to_pose')
        self.collect_client=self.create_client(CollectWaste,'/world/collect')
        self.unload_client=self.create_client(Unload,'/world/unload')
        self.mode_client=self.create_client(SetMode,'/control/set_mode')
        self.stop_client=self.create_client(Trigger,'/control/stop')
        self.status_pub=self.create_publisher(MissionStatus,'/mission/status',latched_qos())
        self.marker_pub=self.create_publisher(MarkerArray,'/mission/markers',latched_qos())
        self.create_subscription(OccupancyGrid,'/map',self.on_map,latched_qos())
        self.create_subscription(Odometry,'/odom',self.on_odom,10)
        self.create_subscription(WasteArray,'/world/waste',self.on_waste,latched_qos())
        self.create_subscription(Inventory,'/world/inventory',self.on_inventory,latched_qos())
        self.create_subscription(String,'/control/mode',self.on_mode,latched_qos())
        for name in ('start','pause','resume','stop'):
            self.create_service(Trigger,'/mission/'+name,
                lambda req,res,command=name:self.control(command,res))
        self.create_timer(.1,self.tick)
        self.publish_status(force=True)

    def on_map(self,msg):
        try:
            if msg.header.frame_id!='map' or abs(yaw_of(msg.info.origin.orientation))>1e-6:
                raise ValueError('Expected an unrotated map')
            self.grid=GridMap(np.array(msg.data).reshape(msg.info.height,msg.info.width)!=0,
                             msg.info.resolution,msg.info.origin.position.x,msg.info.origin.position.y)
        except ValueError as exc:
            self.pause(f'Invalid map: {exc}',stop_control=True)

    def on_odom(self,msg):
        p,q=msg.pose.pose.position,msg.pose.pose.orientation
        v,w=msg.twist.twist.linear.x,msg.twist.twist.angular.z
        if not all(math.isfinite(x) for x in (p.x,p.y,q.x,q.y,q.z,q.w,v,w)):
            self.last_odom=-math.inf; self.stopped_since=None
            return
        now=time.monotonic()
        if now-self.last_odom>self.odom_timeout: self.stopped_since=None
        self.pose=Pose2D(p.x,p.y,yaw_of(q)); self.last_odom=now
        if abs(v)<=.02 and abs(w)<=.05:
            if self.stopped_since is None: self.stopped_since=now
        else: self.stopped_since=None

    def on_waste(self,msg):
        self.waste=tuple(WasteItem(w.id,w.kind,w.position.x,w.position.y,w.radius) for w in msg.items)

    def on_inventory(self,msg):
        if self.inventory is None or msg.revision>=self.inventory.revision:
            self.inventory=msg

    def on_mode(self,msg):
        self.mode=msg.data
        if self.controller.running and self.mode!='auto' and self.controller.state!='WAITING_FOR_AUTO':
            self.pause(f'Paused by {self.mode} mode')

    def cancel_pending(self):
        if self.nav_handle is not None:
            try: self.nav_handle.cancel_goal_async()
            except Exception as exc: self.get_logger().warning(f'Could not cancel navigation: {exc}')
        self.nav_future=self.nav_handle=self.nav_result=None
        if self.selection is not None: self.selection.cancel()
        self.selection=None
        self.operation=self.operation_future=None
        self.mode_future=None

    def pause(self,message,stop_control=False):
        self.controller.pause(message)
        self.cancel_pending()
        if stop_control and self.stop_client.service_is_ready():
            self.stop_client.call_async(Trigger.Request())

    def control(self,command,response):
        if command in ('start','resume'):
            if not self.mode_client.service_is_ready():
                response.success=False; response.message='Control service is not ready'
                return response
            self.cancel_pending(); self.controller.start()
            self.excluded.clear(); self.retries.clear(); self.target_id=-1; self.rejected_since=None
            self.controller.transition('WAITING_FOR_AUTO','Explicit start requested; selecting auto mode')
            self.mode_future=self.mode_client.call_async(SetMode.Request(mode='auto'))
            self.mode_started=time.monotonic(); self.wait_started=self.mode_started
            response.success=True; response.message='Mission requested; waiting for auto mode and world state'
        elif command=='pause':
            self.pause('Paused by /mission/pause',stop_control=True)
            response.success=True; response.message='Mission paused; resume explicitly'
        else:
            self.controller.stop('Stopped by /mission/stop'); self.cancel_pending()
            if self.stop_client.service_is_ready(): self.stop_client.call_async(Trigger.Request())
            response.success=True; response.message='Mission stopped; start explicitly'
        self.publish_status(force=True)
        return response

    def ready(self):
        return (self.grid is not None and self.pose is not None and self.inventory is not None and
                self.waste is not None and len(self.waste)==self.inventory.remaining and
                time.monotonic()-self.last_odom<=self.odom_timeout and
                self.navigation.server_is_ready() and self.collect_client.service_is_ready() and
                self.unload_client.service_is_ready())

    def stopped(self):
        return self.stopped_since is not None and time.monotonic()-self.stopped_since>=self.stopped_duration

    def at_station(self):
        return self.pose is not None and math.hypot(self.pose.x-self.station[0],self.pose.y-self.station[1])<=self.dock

    def send_navigation(self,point,returning):
        self.returning=returning
        self.controller.transition('RETURNING' if returning else 'NAVIGATING',
            'Returning to station' if returning else f'Navigating to waste {self.target_id}')
        goal=NavigateToPose.Goal(); goal.target.header.frame_id='map'
        goal.target.header.stamp=self.get_clock().now().to_msg()
        goal.target.pose.position.x,goal.target.pose.position.y=map(float,point)
        goal.target.pose.orientation=quaternion(0.)
        token=self.controller.generation
        self.nav_token=token; self.nav_started=time.monotonic()
        self.nav_future=self.navigation.send_goal_async(goal)
        # A late acknowledgement must still cancel its own accepted goal after
        # pause/stop, even though the main state machine discarded the future.
        def late_ack(future):
            if token!=self.controller.generation:
                try:
                    handle=future.result()
                    if handle.accepted: handle.cancel_goal_async()
                except Exception: pass
        self.nav_future.add_done_callback(late_ack)

    def navigation_failure(self,message):
        text=message.lower()
        if 'superseded' in text or 'stale' in text or 'odometr' in text or 'mode' in text:
            self.pause(message,stop_control=('stale' in text or 'odometr' in text))
            return
        key='station' if self.returning else self.target_id
        self.retries[key]=self.retries.get(key,0)+1
        if self.retries[key]>self.retry_limit:
            if self.returning:
                self.controller.transition('ERROR','Cannot return to station: '+message)
            else:
                self.excluded.add(self.target_id)
                self.controller.transition('SELECTING',f'Skipping waste {self.target_id}: {message}')
        else:
            self.controller.transition('SELECTING','Retrying navigation: '+message)

    def poll_navigation(self):
        if self.nav_token!=self.controller.generation: return
        if time.monotonic()-self.nav_started>self.navigation_timeout:
            if self.nav_handle: self.nav_handle.cancel_goal_async()
            self.nav_future=self.nav_handle=self.nav_result=None
            self.navigation_failure('Navigation deadline exceeded')
            return
        if self.nav_future is not None:
            if not self.nav_future.done(): return
            handle=self.nav_future.result(); self.nav_future=None
            if not handle.accepted:
                # Targets are chosen to be valid, so navigation is probably still waiting for
                # its map. Only a lasting rejection counts against the target.
                now=time.monotonic()
                if self.rejected_since is None: self.rejected_since=now
                if now-self.rejected_since<REJECTION_PATIENCE:
                    self.controller.transition('SELECTING','Navigation is not ready yet')
                else: self.navigation_failure('Navigation goal rejected')
                return
            self.rejected_since=None
            self.nav_handle=handle; self.nav_result=handle.get_result_async()
        if self.nav_result is not None and self.nav_result.done():
            result=self.nav_result.result().result
            self.nav_result=self.nav_handle=None
            if result.success:
                self.controller.transition('UNLOADING' if self.returning else 'COLLECTING',
                    'Waiting for robot to stop before transaction')
                self.operation=(('unload' if self.returning else 'collect'),str(uuid.uuid4()))
                self.operation_started=time.monotonic(); self.next_operation=0.
            else: self.navigation_failure(result.message)

    def poll_operation(self):
        now=time.monotonic()
        if now-self.operation_started>self.service_timeout:
            self.operation=self.operation_future=None
            self.navigation_failure('World transaction deadline exceeded')
            return
        kind,identity=self.operation
        if self.operation_future is None:
            if not self.stopped() or now<self.next_operation: return
            if kind=='collect':
                request=CollectWaste.Request(operation_id=identity,waste_id=self.target_id)
                self.operation_future=self.collect_client.call_async(request)
            else:
                self.operation_future=self.unload_client.call_async(Unload.Request(operation_id=identity))
            return
        if not self.operation_future.done(): return
        result=self.operation_future.result(); self.operation_future=None
        self.on_inventory(result.inventory)  # Reject old cached revisions.
        if result.success:
            self.operation=None
            self.controller.transition('SELECTING',result.message)
        elif result.code in ('NOT_STOPPED','STALE_ODOM'):
            self.next_operation=now+.1
        elif result.code=='NOT_AUTO':
            self.pause(result.message)
        elif result.code=='FULL':
            self.operation=None; self.controller.transition('SELECTING',result.message)
        else:
            self.operation=None; self.navigation_failure(result.message)

    def tick(self):
        try:
            self.advance()
        except Exception as exc:
            self.pause(f'Mission error: {exc}',stop_control=True)
            self.get_logger().error(self.controller.message)
        self.publish_status()

    def advance(self):
        now=time.monotonic()
        if self.autostart and self.mode_client.service_is_ready() and self.navigation.server_is_ready():
            self.autostart=False
            self.control('start',Trigger.Response())
        if not self.controller.running: return
        if self.controller.state=='WAITING_FOR_AUTO':
            if self.mode_future is not None and self.mode_future.done():
                response=self.mode_future.result(); self.mode_future=None
                if not response.success:
                    self.pause(response.message); return
            if self.mode=='auto' and self.mode_future is None:
                self.controller.transition('WAITING_FOR_WORLD','Waiting for synchronized world state')
            elif now-self.mode_started>self.service_timeout:
                self.pause('Auto mode request timed out'); return
            else: return
        if self.pose is not None and now-self.last_odom>self.odom_timeout:
            self.pause('Odometry is stale',stop_control=True); return
        if not self.ready():
            if now-self.wait_started>30.:
                self.pause('World/inventory synchronization timed out',stop_control=True)
            return
        self.wait_started=now
        if self.nav_future is not None or self.nav_result is not None:
            self.poll_navigation(); return
        if self.operation is not None:
            self.poll_operation(); return
        if self.selection is not None:
            if not self.selection.done(): return
            future=self.selection; self.selection=None
            if self.selection_token!=self.controller.generation: return
            if self.selection_revision!=self.inventory.revision:
                self.controller.transition('SELECTING','Inventory changed; selecting again'); return
            try:
                target=future.result()
            except ValueError as exc:
                self.excluded.update(w.id for w in self.waste)
                self.controller.transition('SELECTING',str(exc)); return
            self.target_id=target.waste_id
            self.send_navigation(target.approach,False); return
        available=[w for w in self.waste if w.id not in self.excluded]
        decision=self.controller.next_decision(self.inventory,len(available))
        if decision=='COMPLETED' and (not self.at_station() or not self.stopped()): decision='RETURNING'
        if decision=='COMPLETED':
            self.controller.transition('COMPLETED','All waste collected and unloaded at the station'); return
        if decision=='BLOCKED':
            self.controller.transition('BLOCKED',f'{self.inventory.remaining} waste items could not be reached'); return
        if decision=='RETURNING':
            self.target_id=-1; self.send_navigation(self.station,True); return
        self.controller.transition('SELECTING','Planning reachable pickup approaches')
        self.selection_token=self.controller.generation; self.selection_revision=self.inventory.revision
        self.selection=self.pool.submit(choose_target,self.grid,self.pose,self.waste,
            tuple(self.excluded),self.radius,self.pickup,30,self.selection_timeout)

    def publish_status(self,force=False):
        inventory=self.inventory
        signature=(self.controller.state,self.controller.message,self.target_id,len(self.excluded),
                   self.controller.running,None if inventory is None else inventory.revision)
        if force or signature!=self.last_status:
            self.last_status=signature
            self.get_logger().info(f'{self.controller.state}: {self.controller.message}')
            msg=MissionStatus(); msg.header.frame_id='map'; msg.header.stamp=self.get_clock().now().to_msg()
            msg.state=self.controller.state; msg.message=self.controller.message
            msg.target_waste_id=self.target_id; msg.running=self.controller.running; msg.skipped=len(self.excluded)
            if inventory is not None:
                for field in ('collected_total','remaining','load','capacity'): setattr(msg,field,getattr(inventory,field))
            self.status_pub.publish(msg)
        if force or time.monotonic()-self.last_marker>.5:
            self.last_marker=time.monotonic()
            marker=Marker(); marker.header.frame_id='map'; marker.header.stamp=self.get_clock().now().to_msg()
            marker.ns='mission'; marker.id=0; marker.type=Marker.TEXT_VIEW_FACING; marker.action=Marker.ADD
            marker.pose.position.x,marker.pose.position.y=self.station; marker.pose.position.z=1.0
            marker.pose.orientation.w=1.; marker.scale.z=.13
            marker.color.r=.9; marker.color.g=.95; marker.color.b=1.; marker.color.a=1.
            marker.text=self.controller.state
            if inventory is not None:
                marker.text+=f' | load {inventory.load}/{inventory.capacity}\ncollected {inventory.collected_total}, remaining {inventory.remaining}'
            self.marker_pub.publish(MarkerArray(markers=[marker]))


def main(args=None):
    rclpy.init(args=args)
    node=MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.controller.stop('ROS shutdown'); node.cancel_pending()
        node.pool.shutdown(wait=False,cancel_futures=True)
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
