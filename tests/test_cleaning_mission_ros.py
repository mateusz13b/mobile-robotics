"""Finite 10-item cleaning mission, checked against authoritative ROS inventory."""

import math
import os
import signal
import subprocess
import time

import pytest
from test_ros_runtime import Runtime

_ENABLED=os.environ.get('RUN_ROS_TESTS')=='1'
pytestmark=[pytest.mark.ros,pytest.mark.skipif(not _ENABLED,reason='Set RUN_ROS_TESTS=1')]
if _ENABLED:
    import cv2
    import numpy as np
    import yaml
    import rclpy
    from rclpy.context import Context
    from rclpy.qos import DurabilityPolicy,QoSProfile
    from std_srvs.srv import Trigger
    from cleaner_interfaces.msg import Inventory,MissionStatus


class MissionRuntime(Runtime):
    def __init__(self,*args):
        super().__init__(*args)
        latched=QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.inventories=[]
        def inventory(message):
            self.latest['inventory']=message
            self.inventories.append(message)
        self.subs.extend([
            self.node.create_subscription(Inventory,'/world/inventory',inventory,latched),
            self.node.create_subscription(MissionStatus,'/mission/status',lambda m:self.latest.update(mission=m),10),
        ])
        self.services={name:self.node.create_client(Trigger,'/mission/'+name)
                       for name in ['start','pause','resume','stop']}

    def mission_call(self,name):
        result=self.future(self.services[name].call_async(Trigger.Request()),timeout=10)
        assert result.success,result.message

    def completed(self):
        message=self.latest.get('mission')
        return message is not None and message.state.upper()=='COMPLETED'


@pytest.fixture
def mission_runtime(tmp_path,monkeypatch):
    monkeypatch.setenv('ROS_DOMAIN_ID',os.environ.get('CLEANER_TEST_DOMAIN_ID','73'))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY','1')
    image=np.full((210,210),255,dtype=np.uint8)
    image[:10,:]=0;image[-10:,:]=0;image[:,:10]=0;image[:,-10:]=0
    map_path=tmp_path/'compact.png'
    assert cv2.imwrite(str(map_path),image)
    config=tmp_path/'compact.yaml'
    config.write_text(yaml.safe_dump({'/**':{'ros__parameters':{
        'map_resolution':.01,'robot_radius':.25,'safety_margin':.05,
        'spawn_x':1.05,'spawn_y':1.05,'spawn_yaw':0.,'station_x':1.05,'station_y':1.05,
        'num_cabinets':0,'num_tables':0,'waste_count':10,'seed':42,'container_capacity':4,
        'max_linear_speed':.6,'max_angular_speed':1.5,'initial_mode':'auto',
        'autostart_mission':False,'pickup_distance':.35,'station_radius':.15,
        'stopped_duration':.2,'inventory_odom_timeout':.5,'mission_retry_limit':2,
        'mission_service_timeout':3.,'mission_navigation_timeout':30.,
        'mission_selection_timeout':6.,'protected_radius':.6,
    }}}))
    log_path=tmp_path/'mission-launch.log'
    log_file=log_path.open('w')
    process=subprocess.Popen(['ros2','launch','cleaner_bringup','demo.launch.py','rviz:=false',
                              'autostart_mission:=false',f'map:={map_path}',f'config:={config}'],
                             env=os.environ.copy(),start_new_session=True,stdout=log_file,stderr=subprocess.STDOUT)
    context=Context();rclpy.init(context=context)
    node=rclpy.create_node('independent_full_mission_check',context=context)
    runtime=MissionRuntime(node,context,process,log_path)
    try:
        runtime.until(lambda:all(key in runtime.latest for key in ['inventory','odom','map','mode'])
                      and all(client.service_is_ready() for client in runtime.services.values()),timeout=60)
        yield runtime
    finally:
        runtime.executor.remove_node(node)
        runtime.executor.shutdown()
        node.destroy_node()
        if context.ok():rclpy.shutdown(context=context)
        if process.poll() is None:
            os.killpg(process.pid,signal.SIGINT)
            try:process.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGTERM)
                try:process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid,signal.SIGKILL);process.wait(timeout=5)
        log_file.close()


def test_finite_cleaning_cycle_manual_stop_and_final_partial_unload(mission_runtime):
    r=mission_runtime
    initial=r.latest['inventory']
    assert initial.remaining==10 and initial.capacity==4 and initial.load==0
    r.mission_call('start')
    r.until(lambda:r.latest['inventory'].collected_total>=1,timeout=40)

    # Manual selection preempts the mission. Merely returning to auto must not resume.
    r.set_mode('manual')
    r.until(lambda:'mission' in r.latest and not r.latest['mission'].running,timeout=10)
    r.until(r.stopped)
    paused=r.latest['inventory'].collected_total
    position=r.pose()
    r.spin(.4)
    assert r.latest['inventory'].collected_total==paused
    assert math.dist(position,r.pose())<.02
    r.set_mode('auto')
    r.spin(.4)
    assert not r.latest['mission'].running
    assert r.latest['inventory'].collected_total==paused
    r.mission_call('resume')
    r.until(lambda:r.latest['inventory'].collected_total>paused,timeout=40)

    # STOP also requires explicit mission resume; it must retain the real container.
    result=r.future(r.stop_client.call_async(Trigger.Request()))
    assert result.success
    r.until(lambda:not r.latest['mission'].running,timeout=10)
    r.until(r.stopped)
    load=r.latest['inventory'].load
    collected=r.latest['inventory'].collected_total
    r.set_mode('auto')
    r.spin(.4)
    assert not r.latest['mission'].running
    assert r.latest['inventory'].load==load
    assert r.latest['inventory'].collected_total==collected
    r.mission_call('resume')
    r.until(r.completed,timeout=120)
    r.until(r.stopped)
    final=r.latest['inventory']
    assert final.collected_total==final.unloaded_total==10
    assert final.remaining==0 and final.load==0 and not final.carried_ids
    assert final.unload_count==3
    assert list(final.unload_history)==[4,4,2]
    assert math.dist(r.pose(),(1.05,1.05))<=.15
    assert not r.latest['mission'].running
    assert all(0<=item.load<=item.capacity==4 for item in r.inventories)
    revisions=[item.revision for item in r.inventories]
    assert revisions==sorted(revisions)
