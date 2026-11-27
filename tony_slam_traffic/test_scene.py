"""Official Gazebo factory adapter for the interactive STOP/ball test case."""
import json
import math
import threading
import time
import uuid
from pathlib import Path
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from gazebo_msgs.srv import GetModelList, GetEntityState, SpawnEntity, DeleteEntity
from geometry_msgs.msg import PointStamped
from std_srvs.srv import SetBool
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from .common import ros_seconds, latched, publish_json
from .props import marker_sdf


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class TrafficTestScene(Node):
    def __init__(self):
        super().__init__('traffic_test_scene')
        self.declare_parameter('require_gui_confirmation', True)
        self.declare_parameter('marker_height', .496)
        self.declare_parameter('initial_stop', False)
        self.share = get_package_share_directory('tony_slam')
        self.items = {kind: {'present': False, 'x': -3.501803, 'y': 3.055563,
                            'yaw': 0.} for kind in ['stop','light']}
        self.items['stop']['present'] = self.get_parameter('initial_stop').value
        self.items['light']['y'] = 3.30  # Separate simultaneous test objects.
        self.color = 'red'; self.status = 'Select Place STOP or Place Light, then enable presence'
        clients = ReentrantCallbackGroup()
        def client(kind,name):return self.create_client(kind,name,callback_group=clients)
        self.models = client(GetModelList, '/get_model_list')
        self.physical = client(GetEntityState, '/traffic/test/gazebo/get_entity_state')
        self.spawn = client(SpawnEntity, '/spawn_entity')
        self.delete = client(DeleteEntity, '/delete_entity')
        self.gui_models = client(GetModelList, '/traffic/test/gui/get_visuals')
        self.gui_delete = client(DeleteEntity, '/traffic/test/gui/delete_visual')
        self.tf = Buffer(); self.listener = TransformListener(self.tf,self)
        self.publisher = self.create_publisher(String,'/traffic/test/state',latched())
        self.create_service(SetBool,'/traffic/test/set_stop',lambda req,res:self.set_presence('stop',req,res))
        self.create_service(SetBool,'/traffic/test/set_light',lambda req,res:self.set_presence('light',req,res))
        self.create_service(SetBool,'/traffic/test/set_green',self.set_green)
        for kind in self.items:
            self.create_subscription(PointStamped,'/traffic/test/place_'+kind,
                lambda point,k=kind:self.place(k,point),10)
            # Test automation already owns simulator coordinates. Avoid a
            # moving-robot map/world round trip for physical fixture placement.
            self.create_subscription(PointStamped,'/traffic/test/place_'+kind+'_world',
                lambda point,k=kind:self.place_world(k,point),10)
        self.create_timer(.5,self.publish)

    def call(self,client,request):
        deadline = ros_seconds(self) + 1.
        while not client.service_is_ready():
            if not rclpy.ok() or ros_seconds(self) >= deadline:
                raise RuntimeError('Service unavailable: '+client.srv_name)
            time.sleep(.02)
        done = threading.Event(); future=client.call_async(request)
        future.add_done_callback(lambda _:done.set())
        deadline = ros_seconds(self) + 12.
        while not done.wait(.02):
            if not rclpy.ok() or ros_seconds(self) >= deadline:
                raise RuntimeError('Timed out: '+client.srv_name)
        response=future.result()
        if response is None or not response.success:
            raise RuntimeError(getattr(response,'status_message','Gazebo operation failed'))
        return response

    def names(self,kind):
        return [n for n in self.call(self.models,GetModelList.Request()).model_names
                if n.startswith('traffic_test_'+kind+'_')]

    def publish(self):
        publish_json(self.publisher, {'stop_present':self.items['stop']['present'],
            'light_present':self.items['light']['present'],'color':self.color,
            'height':self.get_parameter('marker_height').value,
            'positions':self.items,'status':self.status})

    def sync_gui(self):
        if not self.get_parameter('require_gui_confirmation').value:return
        physical={n for n in self.call(self.models,GetModelList.Request()).model_names if n.startswith('traffic_test_')}
        deadline=ros_seconds(self)+6
        while ros_seconds(self)<deadline:
            visual=set(self.call(self.gui_models,GetModelList.Request()).model_names)
            for name in visual-physical:
                self.call(self.gui_delete,DeleteEntity.Request(name=name))
            if visual==physical:return
            time.sleep(.05)
        raise RuntimeError('Gazebo display has not confirmed fixture state')

    def apply(self,kind,present):
        for name in self.names(kind):
            self.call(self.delete,DeleteEntity.Request(name=name))
        item=self.items[kind]; item['present']=False
        if present:
            name='traffic_test_'+kind+'_'+uuid.uuid4().hex[:10]
            request=SpawnEntity.Request();request.name=name;request.reference_frame='world'
            request.xml=marker_sdf(name,kind,self.color,self.share)
            request.initial_pose.position.x=item['x'];request.initial_pose.position.y=item['y']
            request.initial_pose.position.z=self.get_parameter('marker_height').value
            request.initial_pose.orientation.z=math.sin(item['yaw']/2)
            request.initial_pose.orientation.w=math.cos(item['yaw']/2)
            self.call(self.spawn,request)
            query=GetEntityState.Request(name=name,reference_frame='world')
            actual=self.call(self.physical,query).state.pose.position
            if math.hypot(actual.x-item['x'],actual.y-item['y'])>.003 or abs(actual.z-request.initial_pose.position.z)>.003:
                raise RuntimeError('Marker physical pose was not confirmed')
        item['present']=bool(self.names(kind))
        if item['present'] != present:raise RuntimeError('Marker presence was not confirmed')
        self.sync_gui()

    def set_presence(self,kind,request,response):
        try:
            self.apply(kind,request.data);response.success=True
            self.status=f'{kind}: '+('present' if request.data else 'removed')+' (confirmed)'
        except Exception as error:
            response.success=False;self.status=str(error)
        response.message=self.status;self.publish();return response

    def set_green(self,request,response):
        try:
            self.color='green' if request.data else 'red'
            if self.items['light']['present']:self.apply('light',True)
            self.status='Light color: '+self.color+' (confirmed)';response.success=True
        except Exception as error:
            response.success=False;self.status=str(error)
        response.message=self.status;self.publish();return response

    def place(self,kind,point):
        try:
            if point.header.frame_id!='map':raise ValueError('Use the map frame')
            if not all(math.isfinite(v) for v in [point.point.x,point.point.y]):raise ValueError('Invalid point')
            pose=self.call(self.physical,GetEntityState.Request(name='tony_slam_robot',reference_frame='world')).state.pose
            robot=self.tf.lookup_transform('map','base_link',rclpy.time.Time()).transform
            dx=point.point.x-robot.translation.x;dy=point.point.y-robot.translation.y
            if math.hypot(dx,dy)<.45:raise ValueError('Place the marker at least 0.45 m from the robot')
            angle=yaw(pose.orientation)-yaw(robot.rotation)
            item=self.items[kind]
            item['x']=pose.position.x+math.cos(angle)*dx-math.sin(angle)*dy
            item['y']=pose.position.y+math.sin(angle)*dx+math.cos(angle)*dy
            item['yaw']=math.atan2(pose.position.y-item['y'],pose.position.x-item['x'])
            if item['present']:self.apply(kind,True)
            self.status=f'{kind} position selected; fixed center height 0.496 m'
        except Exception as error:self.status=str(error)
        self.publish()

    def place_world(self,kind,point):
        try:
            if point.header.frame_id!='world':raise ValueError('Fixture world placement requires world frame')
            x,y=point.point.x,point.point.y
            if not all(math.isfinite(value) for value in [x,y]):raise ValueError('Invalid fixture position')
            robot=self.call(self.physical,GetEntityState.Request(name='tony_slam_robot',reference_frame='world')).state.pose
            if math.hypot(robot.position.x-x,robot.position.y-y)<.45:
                raise ValueError('Place fixture at least 0.45m from the robot')
            item=self.items[kind]
            item.update(x=x,y=y,yaw=math.atan2(robot.position.y-y,robot.position.x-x))
            if item['present']:self.apply(kind,True)
            self.status=f'{kind}: physical test placement selected'
        except Exception as error:self.status=str(error)
        self.publish()


def main():
    rclpy.init();node=TrafficTestScene();executor=MultiThreadedExecutor(num_threads=4);executor.add_node(node)
    try:executor.spin()
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        executor.shutdown();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
