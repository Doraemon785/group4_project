"""Test-only fixture scheduler. World geometry is never a robot navigation input."""
import json
import math
from pathlib import Path
import threading
import xml.etree.ElementTree as ET
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from gazebo_msgs.srv import GetEntityState
from geometry_msgs.msg import PointStamped
from std_msgs.msg import String
from std_srvs.srv import SetBool
from .common import ros_seconds, latched, publish_json
from .topology_geometry import yaw


class CourseEvents(Node):
    def __init__(self):
        super().__init__('course_event_scheduler')
        for key, value in [('events_file', ''), ('world_file', ''), ('scene_scale_x', 1.), ('scene_scale_y', 1.), ('enabled', True)]:
            self.declare_parameter(key, value)
        self.config = yaml.safe_load(Path(self.get_parameter('events_file').value).read_text())
        world = ET.parse(self.get_parameter('world_file').value).getroot().find('world')
        self.boxes = {}
        sx, sy = [self.get_parameter('scene_scale_'+axis).value for axis in ['x','y']]
        for model in world.findall('model'):
            pose = model.findtext('pose'); size = model.findtext('link/collision/geometry/box/size')
            if pose and size:
                self.boxes[model.get('name')] = (np.array(list(map(float, pose.split())))[:2]*[sx,sy],
                                              np.array(list(map(float, size.split())))[:2]*[sx,sy])
        self.mission = {}; self.traffic = {}; self.scene = {}; self.events = {}
        self.run_id = ''; self.error = ''; self.stop_event = threading.Event()
        self.last_clock=None
        self.physical = self.create_client(GetEntityState, '/traffic/test/gazebo/get_entity_state')
        self.fixture_clients = {key:self.create_client(SetBool, '/traffic/test/'+key)
                        for key in ['set_stop','set_light','set_green']}
        self.placements = {key:self.create_publisher(PointStamped, '/traffic/test/place_'+key+'_world', 10)
                           for key in ['stop','light']}
        self.publisher = self.create_publisher(String, '/scenario/state', latched())
        for topic, attribute in [('/mission/state','mission'),('/traffic/state','traffic'),('/traffic/test/state','scene')]:
            self.create_subscription(String, topic, lambda message,a=attribute:self.receive(a,message), latched())
        self.create_timer(.5, self.publish)
        self.worker = threading.Thread(target=self.run, daemon=True); self.worker.start()

    def receive(self, attribute, message):
        try:
            setattr(self, attribute, json.loads(message.data))
        except ValueError:
            pass

    def publish(self):
        publish_json(self.publisher, dict(enabled=self.get_parameter('enabled').value,
            run_id=self.run_id, events=self.events, error=self.error))

    def call(self, client, request):
        deadline = ros_seconds(self) + 2.
        while not client.service_is_ready():
            if self.stop_event.wait(.04):
                raise InterruptedError()
            if ros_seconds(self) >= deadline:
                raise RuntimeError('Service unavailable: '+client.srv_name)
        future = client.call_async(request); deadline = ros_seconds(self)+18.
        while not future.done():
            if self.stop_event.wait(.04):
                raise InterruptedError()
            if ros_seconds(self) > deadline:
                raise RuntimeError('Service timeout: '+client.srv_name)
        value = future.result()
        if value is None or not value.success:
            raise RuntimeError(getattr(value,'message','Gazebo operation failed'))
        return value

    def set(self, name, value):
        return self.call(self.fixture_clients[name], SetBool.Request(data=value))

    def physical_pose(self):
        return self.call(self.physical, GetEntityState.Request(name='tony_slam_robot',reference_frame='world')).state

    def clock(self):
        return self.get_clock().now().nanoseconds/1e9

    def arm(self, kind, physical):
        center = np.array([physical.pose.position.x, physical.pose.position.y])
        if kind == 'stop':
            lower,size = self.boxes['south_wall']
            obstacle,extent = self.boxes['lower_left_block']
            end_y = (lower[1]+size[1]/2+obstacle[1]-extent[1]/2)/2
        else:
            upper,size = self.boxes['north_wall']
            park,extent = self.boxes['park_north_wall']
            end_y = (upper[1]-size[1]/2+park[1]+extent[1]/2)/2
        target = center.copy()
        target[1] += self.config[kind]['edge_fraction']*(end_y-center[1])
        message = PointStamped();message.header.frame_id='world'
        message.point.x=float(target[0]);message.point.y=float(target[1])
        self.placements[kind].publish(message)
        deadline=ros_seconds(self)+6.
        while ros_seconds(self)<deadline:
            item=self.scene.get('positions',{}).get(kind,{})
            if abs(item.get('x',1e9)-target[0])<.02 and abs(item.get('y',1e9)-target[1])<.02:
                break
            if self.stop_event.wait(.05):raise InterruptedError()
        else:raise RuntimeError('Fixture placement was not acknowledged')
        event=dict(phase='armed',corner=center.tolist(),position=target.tolist(),
                   length=float(np.linalg.norm(target-center)),direction=[0.,float(np.sign(target[1]-center[1]))])
        self.get_logger().info('ARM '+kind+' '+json.dumps(event))
        self.events={**self.events,kind:event}

    def step(self):
        physical=self.physical_pose()
        p=np.array([physical.pose.position.x,physical.pose.position.y])
        speed=math.hypot(physical.twist.linear.x,physical.twist.linear.y)
        stopped=speed<.015 and abs(physical.twist.angular.z)<.05
        now=self.clock()
        if self.last_clock is not None and now<self.last_clock-.5:
            raise RuntimeError('Simulation clock reset: use full test reset to re-arm events')
        self.last_clock=now
        nodes={node['id'] for node in self.mission.get('learned_nodes',[])}
        for kind in ['stop','light']:
            if kind not in self.events and self.config[kind]['after'] in nodes:
                self.arm(kind,physical)
            if kind not in self.events:continue
            event=dict(self.events[kind]);phase=event['phase']
            key='stop_sign' if kind=='stop' else 'waiting_green'
            if phase=='armed':
                progress=float((p-np.array(event['corner']))@np.array(event['direction']))
                if progress>=event['length']*.5:
                    if progress>event['length']*.8:raise RuntimeError('Missed halfway trigger: '+kind)
                    self.set('set_'+kind,True)
                    event.update(phase='recognizing',appeared_at=now,trigger_progress=progress,
                                 trigger_fraction=progress/event['length'])
                    self.get_logger().info('APPEAR '+kind+' '+json.dumps(event))
            elif phase=='recognizing':
                if self.traffic.get(key) and stopped:
                    event.update(phase='holding',stopped_at=now)
                    self.get_logger().info('STOPPED '+kind)
                elif now-event['appeared_at']>7.:
                    raise RuntimeError('No real-camera standstill confirmation: '+kind)
            elif phase=='holding' and now-event['stopped_at']>=self.config[kind]['stopped_duration']:
                if kind=='stop':
                    self.set('set_stop',False);event.update(phase='clearing',removed_at=self.clock())
                else:
                    self.set('set_green',True);event.update(phase='green',green_at=self.clock())
            elif phase=='clearing' and not self.traffic.get('stop_sign',True):
                event.update(phase='complete',complete_at=now)
                self.get_logger().info('COMPLETE stop '+json.dumps(event))
            elif phase=='green' and now-event['green_at']>=self.config[kind]['green_duration']:
                confirmed=not self.traffic.get('waiting_green',True)
                self.set('set_light',False)
                if not confirmed:raise RuntimeError('Green sphere was not confirmed during its visibility window')
                event.update(phase='complete',removed_at=self.clock(),complete_at=self.clock(),green_confirmed=True)
                self.get_logger().info('COMPLETE light '+json.dumps(event))
            self.events={**self.events,kind:event}

    def run(self):
        while not self.stop_event.wait(.10):
            try:
                if not self.get_parameter('enabled').value or not self.mission.get('active') or self.error:
                    continue
                if self.run_id != self.mission.get('run_id'):
                    self.run_id=self.mission['run_id'];self.events={}
                self.step()
            except InterruptedError:
                return
            except Exception as error:
                self.error=str(error);self.get_logger().error(self.error)


def main():
    rclpy.init();node=CourseEvents()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        node.stop_event.set();node.worker.join(timeout=3.);node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
