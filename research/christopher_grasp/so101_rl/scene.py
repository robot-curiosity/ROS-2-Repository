"""Derive task scene; never modify the pinned upstream source."""
import xml.etree.ElementTree as ET
from .config import ROOT


def scene_xml(cfg):
    source = ROOT / 'vendor/SO-ARM100/Simulation/SO101'
    root = ET.parse(source / 'so101_new_calib.xml').getroot()
    root.find('compiler').set('meshdir', str(source / 'assets'))
    ET.SubElement(root, 'option', timestep=str(cfg.timestep), gravity='0 0 -9.81', integrator='implicitfast', cone='elliptic', iterations='50')
    ET.SubElement(root, 'visual').append(ET.Element('global', offwidth='640', offheight='480'))
    world = root.find('worldbody')
    ET.SubElement(world, 'light', pos='0.2 -0.3 0.8', dir='0 0 -1', diffuse='0.8 0.8 0.8')
    ET.SubElement(world, 'geom', name='table', type='box', pos=f'0.25 0 {cfg.table_z - .025}', size='0.35 0.35 0.025', rgba='0.25 0.32 0.38 1', friction='1 0.005 0.0001')
    # Upstream explicitly omits base collision; add a fixed mounting envelope.
    base = world.find("body[@name='base']")
    ET.SubElement(base, 'geom', name='base_collision', type='box', pos='0 0 0.025', size='0.04 0.035 0.025', rgba='0.3 0.3 0.3 0', contype='1', conaffinity='1')
    gripper = world.find(".//body[@name='gripper']")
    jaw = world.find(".//body[@name='moving_jaw_so101_v1']")
    # Convex hull of the concave fixed jaw fills the grasp opening. Replace only
    # the two jaw collision meshes with explicit palm/finger boxes, in meters.
    for body, mesh in ((gripper,'wrist_roll_follower_so101_v1'),(jaw,'moving_jaw_so101_v1')):
        for geom in list(body.findall('geom')):
            if geom.get('class')=='collision' and geom.get('mesh')==mesh:
                body.remove(geom)
    common=dict(type='box',contype='1',conaffinity='1',friction='1.2 0.005 0.0001',condim='4',solref='0.006 1',rgba='0.15 0.18 0.2 1',group='3')
    ET.SubElement(gripper,'geom',name='palm_collision',pos='0 0 -0.025',size='0.027 0.025 0.024',**common)
    ET.SubElement(gripper,'geom',name='fixed_pad',pos='-0.016 0 -0.088',size='0.0081 0.008 0.017',**common)
    ET.SubElement(jaw,'geom',name='moving_pad',pos='-0.006 -0.065 0.0189',size='0.006 0.017 0.008',**common)
    ET.SubElement(gripper,'site',name='pinch',pos='0.0041 -0.000218121 -0.09',quat='0.707107 0 0.707107 0',size='0.003',rgba='0 1 0 1')
    actuator=root.find("actuator/position[@name='gripper']")
    actuator.set('forcerange','-0.4 0.4')
    actuator.set('kp','80')
    actuator.set('kv','1')
    # Base overlaps the adjacent shoulder at its rotating bearing by design.
    contact=ET.SubElement(root,'contact')
    ET.SubElement(contact,'exclude',body1='base',body2='shoulder')
    obj = ET.SubElement(world, 'body', name='object', pos=f'{cfg.object_x} {cfg.object_y} {cfg.table_z + cfg.object_halfsize}')
    ET.SubElement(obj, 'freejoint', name='object_free')
    ET.SubElement(obj, 'geom', name='object_geom', type='box', size=' '.join([str(cfg.object_halfsize)]*3), mass=str(cfg.object_mass), rgba='0.95 0.25 0.10 1', friction='1.2 0.005 0.0001', condim='4', solref='0.006 1')
    ET.SubElement(world, 'camera', name='overview', pos='0.65 -0.65 0.45', xyaxes='0.707 0.707 0 -0.35 0.35 0.866')
    return ET.tostring(root, encoding='unicode')
