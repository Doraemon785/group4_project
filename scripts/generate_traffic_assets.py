#!/usr/bin/env python3
"""Generate the deterministic textured test sign; no learned visual assets."""
from pathlib import Path
import cv2
import numpy as np


def generate(destination):
    destination=Path(destination);destination.mkdir(parents=True,exist_ok=True)
    image=np.zeros((256,256,4),np.uint8)
    angles=np.arange(8)*np.pi/4+np.pi/8
    points=np.column_stack([128+124*np.cos(angles),128+124*np.sin(angles)]).astype(np.int32)
    cv2.fillConvexPoly(image,points,(255,255,255,255))
    points=np.column_stack([128+114*np.cos(angles),128+114*np.sin(angles)]).astype(np.int32)
    cv2.fillConvexPoly(image,points,(0,0,235,255))
    font=cv2.FONT_HERSHEY_SIMPLEX;scale=1.85;thickness=7
    (width,height),_=cv2.getTextSize('STOP',font,scale,thickness)
    cv2.putText(image,'STOP',((256-width)//2,(256+height)//2),font,scale,
                (255,255,255,255),thickness,cv2.LINE_AA)
    cv2.imwrite(str(destination/'stop_face.png'),image)
    (destination/'stop_face.dae').write_text('''<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
 <asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
 <library_images><image id="texture"><init_from>stop_face.png</init_from></image></library_images>
 <library_effects><effect id="effect"><profile_COMMON>
  <newparam sid="surface"><surface type="2D"><init_from>texture</init_from></surface></newparam>
  <newparam sid="sampler"><sampler2D><source>surface</source></sampler2D></newparam>
  <technique sid="common"><phong>
   <emission><texture texture="sampler" texcoord="UVMap"/></emission>
   <ambient><color>1 1 1 1</color></ambient>
   <diffuse><texture texture="sampler" texcoord="UVMap"/></diffuse>
   <transparent opaque="A_ONE"><texture texture="sampler" texcoord="UVMap"/></transparent>
   <transparency><float>1</float></transparency>
  </phong></technique>
 </profile_COMMON></effect></library_effects>
 <library_materials><material id="material"><instance_effect url="#effect"/></material></library_materials>
 <library_geometries><geometry id="face"><mesh>
  <source id="positions"><float_array id="positions-array" count="12">0.013 -0.13 -0.13 0.013 0.13 -0.13 0.013 0.13 0.13 0.013 -0.13 0.13</float_array>
   <technique_common><accessor source="#positions-array" count="4" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
  <source id="normals"><float_array id="normals-array" count="3">1 0 0</float_array>
   <technique_common><accessor source="#normals-array" count="1" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
  <source id="uv"><float_array id="uv-array" count="8">0 0 1 0 1 1 0 1</float_array>
   <technique_common><accessor source="#uv-array" count="4" stride="2"><param name="S" type="float"/><param name="T" type="float"/></accessor></technique_common></source>
  <vertices id="vertices"><input semantic="POSITION" source="#positions"/></vertices>
  <triangles material="material" count="2"><input semantic="VERTEX" source="#vertices" offset="0"/><input semantic="NORMAL" source="#normals" offset="1"/><input semantic="TEXCOORD" source="#uv" offset="2" set="0"/><p>0 0 0 1 0 1 2 0 2 0 0 0 2 0 2 3 0 3</p></triangles>
 </mesh></geometry></library_geometries>
 <library_visual_scenes><visual_scene id="scene"><node><instance_geometry url="#face"><bind_material><technique_common><instance_material symbol="material" target="#material"><bind_vertex_input semantic="UVMap" input_semantic="TEXCOORD" input_set="0"/></instance_material></technique_common></bind_material></instance_geometry></node></visual_scene></library_visual_scenes>
 <scene><instance_visual_scene url="#scene"/></scene>
</COLLADA>
''')


if __name__=='__main__':
    generate(Path(__file__).resolve().parents[1]/'gazebo/traffic')
