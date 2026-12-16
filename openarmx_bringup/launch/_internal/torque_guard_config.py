"""Shared launch-only configuration; no robot I/O."""
import math
import os
import xml.etree.ElementTree as ET
import yaml
from launch.actions import DeclareLaunchArgument

DEFAULT_ARGS = dict(torque_guard_enable='false', torque_guard_config='',
                    torque_guard_trip_ratio='0.90', torque_guard_release_ratio='0.85',
                    torque_guard_trip_duration_s='0.10', torque_guard_release_duration_s='1.0',
                    torque_guard_scope='per_arm')

def declarations():
    return [DeclareLaunchArgument(k, default_value=v) for k, v in DEFAULT_ARGS.items()]

def is_enabled(value):
    """Validate the same flag before dispatching either supported or legacy paths."""
    raw = value('torque_guard_enable').lower()
    if raw not in ('true', 'false'):
        raise ValueError('torque_guard_enable must be true or false')
    return raw == 'true'

def configure(root, value, share, sides, mode, controllers=None, side_modes=None):
    if not is_enabled(value):
        return False
    modes_to_check = [side_modes.get(s, mode) for s in sides] if side_modes else [mode]
    if any(m not in ('mit', 'csp') for m in modes_to_check):
        raise ValueError('torque guard currently supports CSP/MIT')
    if value('torque_guard_scope') not in ('per_arm', 'both_arms'):
        raise ValueError('torque_guard_scope must be per_arm/both_arms')
    path = value('torque_guard_config') or os.path.join(share, 'config/controllers/torque_guard.yaml')
    with open(path) as f:
        config = yaml.safe_load(f)
    fake = value('use_fake_hardware').lower() == 'true'
    if fake and (os.environ.get('OPENARMX_GUARD_TESTING') != '1' or
                 os.environ.get('ROS_DOMAIN_ID', '0') == '0'):
        raise ValueError('Fake torque guard requires OPENARMX_GUARD_TESTING=1 and an isolated nonzero ROS_DOMAIN_ID')
    for component in root.findall('ros2_control'):
        side = next((s for s in sides if any(j.attrib['name'] == f'openarmx_{s}_joint1' for j in component.findall('joint'))), None)
        if side is None:
            # Independent end-effector / gripper <ros2_control> blocks are decoupled from 7-DOF arm TorqueGuard.
            continue
        arm_mode = (side_modes or {}).get(side, mode)
        hardware = component.find('hardware')
        settings = dict(config['common'])
        settings.update(config.get(side, {}))
        gravity = (controllers or {}).get(side+'_forward_position_controller', {}).get('ros__parameters', {}).get('gravity', [0.,0.,-9.81])
        if len(gravity)!=3 or not all(math.isfinite(float(x)) for x in gravity):
            raise ValueError('gravity requires three finite values')
        element=ET.SubElement(hardware,'param',{'name':'torque_guard_gravity'})
        element.text=' '.join(map(str,gravity))
        settings['torque_guard_enable'] = True
        for key in ('torque_guard_trip_ratio', 'torque_guard_release_ratio',
                    'torque_guard_trip_duration_s', 'torque_guard_release_duration_s'):
            settings[key] = float(value(key))
        if not 0 < settings['torque_guard_release_ratio'] < settings['torque_guard_trip_ratio'] <= 1:
            raise ValueError('guard requires 0 < release < trip <= 1')
        for key, item in settings.items():
            if isinstance(item, list):
                if len(item) != 7 or not all(isinstance(x,(int,float)) and math.isfinite(x) and x>0 for x in item):
                    raise ValueError(key+' requires seven finite positive numbers')
                text = ','.join(map(str,item))
            elif isinstance(item,bool):
                text = str(item).lower()
            else:
                if not math.isfinite(float(item)):
                    raise ValueError(key+' must be finite')
                text = str(item)
            element = next((x for x in hardware.findall('param') if x.attrib['name'] == key),None)
            if element is None:
                element=ET.SubElement(hardware,'param',{'name':key})
            element.text = text
        if fake:
            hardware.find('plugin').text='openarmx_hardware/TorqueGuardTestSystem'
        for key,text in (('arm_prefix',side+'_'), ('control_mode',arm_mode)):
            element=hardware.find(f"param[@name='{key}']")
            if element is None: element=ET.SubElement(hardware,'param',{'name':key})
            element.text=text
        joint=component.findall('joint')[0]
        for interface in ('torque_guard_state','torque_guard_event'):
            ET.SubElement(joint,'state_interface',{'name':interface})
    return True
