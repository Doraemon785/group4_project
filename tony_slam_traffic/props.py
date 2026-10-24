"""Test-fixture geometry only. Never used by recognition or scan filtering."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET


def marker_sdf(name, kind, color, share):
    root = ET.Element('sdf', version='1.7')
    model = ET.SubElement(root, 'model', name=name)
    ET.SubElement(model, 'static').text = 'true'
    link = ET.SubElement(model, 'link', name='marker')
    collision = ET.SubElement(link, 'collision', name='collision')
    geometry = ET.SubElement(collision, 'geometry')
    if kind == 'stop':
        ET.SubElement(ET.SubElement(geometry, 'box'), 'size').text = '.025 .26 .26'
    else:
        ET.SubElement(ET.SubElement(geometry, 'sphere'), 'radius').text = '.10'
    visual = ET.SubElement(link, 'visual', name='visual')
    geometry = ET.SubElement(visual, 'geometry')
    if kind == 'stop':
        mesh = ET.SubElement(geometry, 'mesh')
        ET.SubElement(mesh, 'uri').text = (Path(share)/'gazebo/traffic/stop_face.dae').as_uri()
    else:
        ET.SubElement(ET.SubElement(geometry, 'sphere'), 'radius').text = '.10'
        material = ET.SubElement(visual, 'material')
        rgba = '1 0 0 1' if color == 'red' else '0 1 0 1'
        for tag in ['ambient','diffuse','emissive']:
            ET.SubElement(material, tag).text = rgba
        ET.SubElement(material, 'specular').text = '0 0 0 1'
    return ET.tostring(root, encoding='unicode')
