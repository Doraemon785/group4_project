"""Joint-aware collision envelopes shared by self filtering and navigation."""
from pathlib import Path
import struct
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
from tony_slam_traffic.footprint import origin


CHASSIS_RADIUS = .1775
GIMBAL_AXES = {'pan_tilt_yaw_joint': '0 0 1', 'pan_tilt_pitch_joint': '0 1 0'}


def moving_gimbal_joints(robot):
    joints = []
    for name, axis in GIMBAL_AXES.items():
        joint = robot.find(f"joint[@name='{name}']")
        joint.set('type', 'revolute')
        ET.SubElement(joint, 'axis', xyz=axis)
        joints.append(joint)
    return joints


def chassis_footprint():
    """Circumscribed bumper polygon in base_link, including the drive wheels."""
    angles = np.arange(64)*2*np.pi/64
    return CHASSIS_RADIUS/np.cos(np.pi/64)*np.c_[np.cos(angles),np.sin(angles)]


class CollisionModel:
    def __init__(self,share, *, moving_gimbal=False):
        share=Path(share);robot=ET.parse(share/'urdf/robot.urdf').getroot()
        if moving_gimbal:
            moving_gimbal_joints(robot)
        self.joints=robot.findall('joint');self.shapes=[];self.outline_vertices=[]
        for link in robot.findall('link'):
            for collision in link.findall('collision'):
                shape=list(collision.find('geometry'))[0]
                if shape.tag=='mesh':
                    path=share/shape.get('filename').removeprefix('package://tony_slam/')
                    data=path.read_bytes();n=struct.unpack_from('<I',data,80)[0]
                    if len(data)==84+50*n:
                        dt=np.dtype([('normal','<f4',3),('vertices','<f4',(3,3)),('attr','<u2')])
                        pts=np.frombuffer(data,dt,offset=84)['vertices'].reshape(-1,3).astype(float)
                    else:pts=np.array([[float(x) for x in l.split()[1:]] for l in data.decode().splitlines() if l.strip().startswith('vertex ')])
                    pts*=np.array([float(x) for x in shape.get('scale','1 1 1').split()])
                    lo,hi=pts.min(0),pts.max(0)
                elif shape.tag=='box':
                    hi=np.array([float(x) for x in shape.get('size').split()])/2;lo=-hi
                else:
                    r=float(shape.get('radius'));hi=np.array([r,r,float(shape.get('length',2*r))/2]);lo=-hi
                corners=np.array(np.meshgrid(*zip(lo,hi))).reshape(3,-1).T
                vertices = corners
                if shape.tag == 'cylinder':
                    angles = np.arange(64)*2*np.pi/64
                    ring = r / np.cos(np.pi/64) * np.c_[np.cos(angles), np.sin(angles)]
                    vertices = np.vstack([np.column_stack((ring, np.full(64, z))) for z in (-hi[2], hi[2])])
                elif shape.tag == 'mesh':
                    vertices = pts[ConvexHull(pts).vertices]
                self.outline_vertices.append(vertices)
                self.shapes.append((link.get('name'),origin(collision.find('origin')),lo,hi,corners))

    def transforms(self,positions):
        out={'base_link':np.eye(4)};pending=self.joints[:]
        while pending:
            nxt=[]
            for j in pending:
                parent=j.find('parent').get('link')
                if parent not in out:nxt.append(j);continue
                motion=np.eye(4);q=positions.get(j.get('name'),0.)
                axis=j.find('axis');axis=np.array([float(x) for x in axis.get('xyz').split()]) if axis is not None else np.array([1.,0,0])
                if j.get('type') in ('revolute','continuous'):motion[:3,:3]=Rotation.from_rotvec(axis*q).as_matrix()
                if j.get('type')=='prismatic':motion[:3,3]=axis*q
                out[j.find('child').get('link')]=out[parent]@origin(j.find('origin'))@motion
            if len(nxt)==len(pending):raise ValueError('Disconnected model')
            pending=nxt
        return out

    def forward_extent(self, positions, direction, links):
        """Project the collision bounds of the selected links onto an axis."""
        transforms = self.transforms(positions)
        extents = []
        for name, offset, _, _, corners in self.shapes:
            if name not in links:
                continue
            transform = transforms[name] @ offset
            points = corners @ transform[:3, :3].T + transform[:3, 3]
            extents.append(float(np.max(points @ direction)))
        return max(extents)

    def arm_radius(self, positions):
        frames = self.transforms(positions)
        radius = 0.
        for link, offset, _, _, corners in self.shapes:
            if link.startswith('px100/'):
                transform = frames[link] @ offset
                xy = corners @ transform[:2, :3].T + transform[:2, 3]
                radius = max(radius, float(np.linalg.norm(xy, axis=1).max()))
        return radius

    def filter_and_footprint(self,positions,points=None,payload=None,payload_half_size=.017):
        transforms=self.transforms(positions);cloud=[];keep=None if points is None else np.ones(len(points),bool)
        for (link,offset,lo,hi,_), vertices in zip(self.shapes, self.outline_vertices):
            t=transforms[link]@offset
            cloud.append((vertices@t[:3,:3].T+t[:3,3])[:,:2])
            if points is not None:
                local=(points-t[:3,3])@t[:3,:3]
                keep&=~np.all((local>=lo-.012)&(local<=hi+.012),axis=1)
        if payload is not None:
            t=transforms['px100/ee_gripper_link'];center=np.array(payload)
            cube=np.array(np.meshgrid(*[[-payload_half_size,payload_half_size]]*3)).reshape(3,-1).T+center
            cloud.append((cube@t[:3,:3].T+t[:3,3])[:,:2])
            if points is not None:
                local=(points-t[:3,3])@t[:3,:3]-center
                keep&=~np.all(abs(local)<payload_half_size+.008,axis=1)
        cloud.append(chassis_footprint())
        xy=np.concatenate(cloud);poly=xy[ConvexHull(xy).vertices]
        return poly,keep
