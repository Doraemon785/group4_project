#!/usr/bin/env python3
"""RGB-D observations only: yellow cube, support surface and obstacle cloud."""
import json,time
from collections import deque
from pathlib import Path
import cv2,numpy as np,yaml
from cv_bridge import CvBridge
from sensor_msgs.msg import Image,CameraInfo,JointState,PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import String
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import Buffer,TransformListener,TransformException
from ament_index_python.packages import get_package_share_directory
from tony_slam_arm.geometry import CollisionModel
from tony_slam_arm.bowl_vision import UprightBowlModel, detect_bowl, draw_bowl
from tony_slam_arm.field_targets import bowl_geometry, marker_pose, floor_squares
from tony_slam_traffic.common import ros_seconds, matrix,publish_json,latched,spin,stamp_seconds

class RGBD(Node):
    def __init__(self):
        super().__init__('course_rgbd');cv2.setNumThreads(1)
        self.frozen_arm = self.declare_parameter('frozen_arm', False).value
        share=Path(get_package_share_directory('tony_slam'))
        self.cfg=yaml.safe_load((share/'config/full_course.yaml').read_text())['perception']
        self.real = self.declare_parameter('real', False).value
        self.surveyed_field = self.declare_parameter('surveyed_field', self.real).value
        self.pickup_detect_after = None if self.surveyed_field else -1.
        self.field_cfg = (yaml.safe_load((share/'config/field_task.yaml').read_text())
                          if self.declare_parameter('field_task', False).value else None)
        if self.field_cfg:
            self.tape_side = (yaml.safe_load((share/'config/field/real_scene.yaml').read_text())['pickup']['tape_side']
                              if self.surveyed_field and not self.real else
                              self.field_cfg['tape']['real_side' if self.real else 'sim_side'])
            tape = self.field_cfg['tape']
            self.tape_side_bounds = (tape['real_min_side'], tape['real_max_side']) if self.real else None
        self.tf=Buffer();self.listener=TransformListener(self.tf,self);self.bridge=CvBridge();self.info=None;self.rgb=None;self.joints={};self.joint_time=0.;self.payload=None
        self.model=CollisionModel(share, moving_gimbal=bool(self.field_cfg));self.seq=0;self.last=0.;self.images=deque(maxlen=12);self.depths=deque(maxlen=8)
        self.cloud=self.create_publisher(PointCloud2,'/course/depth/obstacles',5)
        self.events=self.create_publisher(String,'/course/observations',5)
        self.debug=self.create_publisher(Image,'/course/perception/image',5)
        self.bowl_debug=self.create_publisher(Image,'/course/bowl/image',qos_profile_sensor_data)
        self.bowl_pickup = self.bowl_place = False
        self.upright_bowl = (UprightBowlModel(share/'config/field/upright_bowl_model.json')
                             if self.real and self.field_cfg else None)
        self.create_subscription(CameraInfo,'/camera/camera_info',lambda m:setattr(self,'info',m),qos_profile_sensor_data)
        self.create_subscription(Image,'/camera/image_raw',lambda m:self.images.append(m),qos_profile_sensor_data)
        self.create_subscription(Image,'/camera/depth/image_raw',lambda m:self.depths.append(m),qos_profile_sensor_data)
        self.create_timer(.08,self.process_pending)
        self.create_subscription(JointState,'/robot_joint_states',self.joint,20)
        self.create_subscription(String,'/course/arm_state',lambda m:setattr(self,'payload',json.loads(m.data).get('payload_offset')),latched())
        if self.field_cfg:
            self.create_subscription(String, '/course/state', self.course_state, latched())
    def course_state(self, msg):
        state = json.loads(msg.data)
        self.pickup_detect_after = state.get('pickup_detect_after', -1.)
        self.bowl_pickup = state.get('stage') in ('pickup_view_search', 'pickup_bowl_view')
        self.bowl_place = self.real and bool(state.get('gimbal_place'))
    def joint(self,m):self.joints.update(zip(m.name,m.position));self.joint_time=ros_seconds(self)
    def process_pending(self):
        if not self.depths or not self.images:return
        msg=next((m for m in reversed(self.depths) if self.tf.can_transform(
            'odom',m.header.frame_id,Time.from_msg(m.header.stamp))),None)
        if msg is None:return
        self.rgb=min(self.images,key=lambda m:abs(stamp_seconds(m.header.stamp)-stamp_seconds(msg.header.stamp)))
        while self.depths and stamp_seconds(self.depths[0].header.stamp)<=stamp_seconds(msg.header.stamp):self.depths.popleft()
        self.depth(msg)
    def depth(self,msg):
        now=ros_seconds(self)
        if self.info is None or self.rgb is None or (not self.frozen_arm and now-self.joint_time>.5):return
        self.last=now
        if abs(stamp_seconds(msg.header.stamp)-stamp_seconds(self.rgb.header.stamp))>.08:return
        try:
            t=matrix(self.tf.lookup_transform('base_link',msg.header.frame_id,Time.from_msg(msg.header.stamp)))
            odom=matrix(self.tf.lookup_transform('odom','base_link',Time.from_msg(msg.header.stamp)))
            d=self.bridge.imgmsg_to_cv2(msg,'passthrough').astype(float)
            if msg.encoding=='16UC1':d*=.001
            rgb=self.bridge.imgmsg_to_cv2(self.rgb,'bgr8');hsv=cv2.cvtColor(rgb,cv2.COLOR_BGR2HSV)
            k=self.info.k;step=self.cfg['pixel_stride'];v,u=np.mgrid[0:d.shape[0]:step,0:d.shape[1]:step]
            z=d[v,u];valid=np.isfinite(z)&(z>.09)&(z<self.cfg['max_depth'])
            u,v,z=u[valid],v[valid],z[valid]
            optical=np.c_[(u-k[2])*z/k[0],(v-k[5])*z/k[4],z]
            base=optical@t[:3,:3].T+t[:3,3]
            half_size = .025 if self.field_cfg else .017
            _,keep=self.model.filter_and_footprint(self.joints,base,self.payload,payload_half_size=half_size)
            # Keep observed ground endpoints for clearing rays; VoxelLayer's height
            # threshold prevents them from marking obstacles.
            self.cloud.publish(create_cloud_xyz32(msg.header,optical[keep].astype(np.float32).tolist()))
            if self.field_cfg:
                self.field_observations(msg, rgb, d, base[keep], t, odom)
                return
            yellow=cv2.inRange(hsv,np.array(self.cfg['yellow_hsv_lower']),np.array(self.cfg['yellow_hsv_upper']))
            brown=cv2.inRange(hsv,np.array([6,70,20]),np.array([27,255,210]))
            yellow=cv2.morphologyEx(yellow,cv2.MORPH_OPEN,np.ones((3,3),np.uint8))
            # A 30 mm cube is only a few pixels wide at the search distance.
            # Decimate the costmap cloud, never the object localization samples.
            ov,ou=np.nonzero(((yellow>0)|(brown>0))&np.isfinite(d)&(d>.09)&(d<self.cfg['max_depth']))
            oz=d[ov,ou];object_optical=np.c_[(ou-k[2])*oz/k[0],(ov-k[5])*oz/k[4],oz]
            object_base=object_optical@t[:3,:3].T+t[:3,3]
            _,object_keep=self.model.filter_and_footprint(self.joints,object_base,self.payload)
            objects={};debug=rgb.copy()
            for kind,mask in [('cube',yellow),('box',brown)]:
                contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
                candidates=[]
                for contour in contours:
                    if cv2.contourArea(contour)<(6 if kind=='cube' else 80):continue
                    x,y,w,h=cv2.boundingRect(contour)
                    inside=(ou>=x)&(ou<x+w)&(ov>=y)&(ov<y+h)&(mask[ov,ou]>0)&object_keep
                    if kind=='cube' and inside.sum()>=3:
                        # RGB raster edges can contain the background depth.
                        # Retain the compact depth cluster before measuring XYZ extent.
                        inside&=np.abs(oz-np.median(oz[inside]))<.04
                    points=object_base[inside]
                    if len(points)<(3 if kind=='cube' else 10):continue
                    points=points[(points[:,2]>.06)&(points[:,2]<.38)]
                    if len(points)<3:continue
                    lo,hi=np.quantile(points,[.05,.95],axis=0)
                    if kind=='cube':
                        if np.max(hi-lo)>.08:continue
                        center=np.median(points,axis=0)
                        # Near the station the camera mainly sees the top face.
                        # Adding a horizontal half-side here would shift the target.
                        top=points[points[:,2]>hi[2]-.004]
                        if len(top)>=3:
                            center=np.median(top,axis=0);center[2]=hi[2]-.015
                        else:
                            ray=center[:2]-t[:2,3];ray/=np.linalg.norm(ray)
                            center[:2]+=ray*.015
                    else:
                        if hi[2]<.17 or hi[0]-lo[0]>.5 or hi[1]-lo[1]>.5:continue
                        center_x=hi[0]-.075 if hi[2]-lo[2]<.03 else lo[0]+.075
                        center=np.array([center_x,(lo[1]+hi[1])/2,hi[2]-.11])
                    p=odom[:3,:3]@center+odom[:3,3]
                    candidates.append((float(np.linalg.norm(center[:2])),dict(position=p.tolist(),base_position=center.tolist(),
                        bounds_base=[lo.tolist(),hi.tolist()],size=self.cfg['box_size'] if kind=='box' else [.03]*3)))
                    cv2.rectangle(debug,(x,y),(x+w,y+h),(0,255,255),2)
                if candidates:objects[kind]=min(candidates,key=lambda x:x[0])[1]
            self.seq+=1
            publish_json(self.events,dict(stamp=stamp_seconds(msg.header.stamp),frame='odom',sequence=self.seq,objects=objects,
                cloud_points=int(keep.sum())))
            im=self.bridge.cv2_to_imgmsg(debug,'bgr8');im.header=msg.header;self.debug.publish(im)
        except (TransformException,ValueError,cv2.error) as error:
            self.get_logger().warn('RGB-D frame skipped: '+str(error),throttle_duration_sec=5.)

    def field_observations(self, msg, rgb, depth, points, optical_to_base, base_to_odom):
        after = getattr(self, 'pickup_detect_after', -1.)
        allowed = after is not None and min(stamp_seconds(msg.header.stamp), stamp_seconds(self.rgb.header.stamp)) > after
        real = getattr(self, 'real', False)
        preview = real and self.bowl_debug.get_subscription_count() > 0
        if not allowed and not preview:
            return
        cfg = self.field_cfg
        intrinsics = np.asarray(self.info.k).reshape(3, 3)
        bowl_pickup = real and self.bowl_pickup
        bowl_place = real and self.bowl_place
        bowl = None
        if bowl_place:
            bowl = self.upright_bowl.detect(rgb, depth, intrinsics, optical_to_base, **cfg['bowl'])
        elif bowl_pickup or preview:
            bowl = detect_bowl(rgb, depth, intrinsics, optical_to_base, **cfg['bowl'])
        if preview:
            image = self.bridge.cv2_to_imgmsg(draw_bowl(rgb, bowl), 'bgr8')
            image.header = self.rgb.header
            self.bowl_debug.publish(image)
        if not allowed:
            return
        gray = cv2.cvtColor(rgb, cv2.COLOR_BGR2GRAY)
        distortion = np.asarray(self.info.d)
        marker = marker_pose(gray, intrinsics, distortion, cfg['marker']['real_black_side' if self.surveyed_field else 'black_side'],
                             optical_to_base, depth=depth)
        objects = {}
        if marker is not None:
            _, top, orientation = marker
            center = top - orientation[:, 2] * cfg['marker']['workpiece_height'] / 2
            direction = base_to_odom[:3, :3] @ orientation[:, 0]
            objects['workpiece'] = {
                'position': (base_to_odom[:3, :3] @ center + base_to_odom[:3, 3]).tolist(),
                'yaw': float(np.arctan2(direction[1], direction[0]))}
        squares = floor_squares(gray, depth, intrinsics, distortion, optical_to_base, self.tape_side,
                                strict=True, side_bounds=self.tape_side_bounds)
        tape = squares[0][0] if squares else None
        if squares:
            objects['tapes'] = []
            rgb = rgb.copy()
            for center, corners in squares:
                position = base_to_odom[:3, :3] @ center + base_to_odom[:3, 3]
                objects['tapes'].append({'position': position.tolist()})
                cv2.polylines(rgb, [corners], True, (0, 220, 0), 2)
            objects['tape'] = objects['tapes'][0]
        fit = (bowl.center, bowl.radius) if bowl and (bowl_pickup or bowl_place) else None
        if fit is None and not bowl_pickup:
            # In real placement, fit the bowl independently: the tape is not a
            # localization input, even when present in the image.
            fit = bowl_geometry(points, **cfg['bowl'], tape=None if bowl_place else tape)
        if fit is not None:
            center, radius = fit
            objects['bowl'] = {
                'position': (base_to_odom[:3, :3] @ center + base_to_odom[:3, 3]).tolist(),
                'radius': radius}
            if bowl_place and bowl is not None:
                objects['bowl']['source'] = 'upright_rgbd'
        self.seq += 1
        publish_json(self.events, dict(stamp=stamp_seconds(msg.header.stamp), frame='odom',
                     sequence=self.seq, objects=objects, cloud_points=len(points),
                     observing_base=base_to_odom[:2, 3].tolist()))
        image = self.bridge.cv2_to_imgmsg(rgb, 'bgr8')
        image.header = msg.header
        self.debug.publish(image)
if __name__=='__main__':spin(RGBD)
