"""OpenArmX control stack v2 — unified on the shared per-arm modular composer."""
import importlib.util
import math
import os
import xml.etree.ElementTree as ET
import yaml
import xacro

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _load_common():
    path = os.path.join(
        get_package_share_directory('openarmx_bringup'),
        'launch', '_internal', 'modular_launch_common.py',
    )
    spec = importlib.util.spec_from_file_location('openarmx_modular_launch_common', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


_COMMON = _load_common()
# Re-export for unit tests (e.g. test_startup_diagnostics.py).
StartupDiagnostics = _COMMON.StartupDiagnostics


def guard_module():
    return _COMMON.load_torque_guard_module()


def setup(context):
    value = lambda key: LaunchConfiguration(key).perform(context)
    common = _load_common()
    guard = guard_module()

    mode = value('control_mode')
    if mode not in ('mit', 'csp', 'speed'):
        raise ValueError('control_mode must be mit, csp or speed')
    execution = value('execution')
    if execution not in ('unified', 'forward', 'trajectory', 'cartesian', 'cartesian_rt'):
        raise ValueError('execution must be unified, forward, trajectory, cartesian or cartesian_rt')
    namespace = value('namespace').strip('/')
    selection = value('arm_selection')
    if selection not in ('both', 'left', 'right'):
        raise ValueError('arm_selection must be both, left or right')
    sides = ('left', 'right') if selection == 'both' else (selection,)
    side_modes = {
        'left': value('left_control_mode') or mode,
        'right': value('right_control_mode') or mode,
    }
    for side in sides:
        smode = side_modes[side]
        if smode not in ('mit', 'csp', 'speed'):
            raise ValueError('control_mode must be mit, csp or speed')
        if execution in ('trajectory', 'cartesian') and smode == 'speed':
            raise ValueError('Speed is a realtime velocity interface; use forward execution.')
        if execution == 'cartesian' and smode != 'csp':
            raise ValueError('cartesian execution currently requires control_mode:=csp')
    if execution == 'cartesian' and guard.is_enabled(value):
        raise ValueError(
            'cartesian execution currently requires torque_guard_enable:=false; '
            'use trajectory execution for guarded CSP'
        )

    # Orthogonal gripper control mode: default ALWAYS 'mit'; arm mode NEVER alters J8.
    base_gripper_mode = common.resolve_gripper_control_mode(value('gripper_control_mode'))
    left_gripper_mode = common.resolve_gripper_control_mode(
        base_gripper_mode, value('left_gripper_control_mode')
    )
    right_gripper_mode = common.resolve_gripper_control_mode(
        base_gripper_mode, value('right_gripper_control_mode')
    )

    hand_flag = value('hand').lower() in ('true', '1', 'yes', 'on')
    side_ee = {
        s: (value(f'{s}_ee_type') or 'openarmx_hand') if hand_flag else 'none'
        for s in ('left', 'right')
    }
    side_has_gripper = {s: side_ee[s] == 'openarmx_hand' for s in ('left', 'right')}

    lower_body_slot = (value('lower_body_slot') or 'none').strip().lower()
    if lower_body_slot not in ('none', 'humanoid_stub'):
        raise ValueError("lower_body_slot must be 'none' or 'humanoid_stub'")
    parent_link = 'pelvis_upper_mount' if lower_body_slot == 'humanoid_stub' else 'world'

    description_pkg = common.resolve_description_package(value('description_package'))
    description = get_package_share_directory(description_pkg)
    xml = xacro.process_file(
        os.path.join(description, 'urdf/robot', value('description_file')),
        mappings={
            'bimanual': 'true',
            'ros2_control': 'true',
            'parent': 'world',
            'create_parent_link': 'true',
            'lower_body_slot': lower_body_slot,
            'left_ros2_control': 'true' if 'left' in sides else 'false',
            'right_ros2_control': 'true' if 'right' in sides else 'false',
            'hand': value('hand'),
            'left_ee_type': value('left_ee_type'),
            'right_ee_type': value('right_ee_type'),
            'arm_type': value('arm_type'),
            'can_fd': value('can_fd'),
            'node_namespace': namespace,
            'use_fake_hardware': value('use_fake_hardware'),
            'fake_sensor_commands': value('fake_sensor_commands'),
            'control_mode': mode,
            'left_control_mode': value('left_control_mode'),
            'right_control_mode': value('right_control_mode'),
            'gripper_control_mode': base_gripper_mode,
            'left_gripper_control_mode': left_gripper_mode,
            'right_gripper_control_mode': right_gripper_mode,
            'gripper_csp_speed_limit': value('gripper_csp_speed_limit'),
            'left_can_interface': value('left_can_interface'),
            'right_can_interface': value('right_can_interface'),
            'left_gripper_transport': value('left_gripper_transport'),
            'right_gripper_transport': value('right_gripper_transport'),
            'left_gripper_can_interface': value('left_gripper_can_interface'),
            'right_gripper_can_interface': value('right_gripper_can_interface'),
            'gripper_bus_divider': value('gripper_bus_divider'),
            'left_gripper_bus_divider': value('left_gripper_bus_divider'),
            'right_gripper_bus_divider': value('right_gripper_bus_divider'),
            'speed_velocity_law': '2',
            'speed_mode_limit': value('speed_limit'),
            'speed_acceleration': value('speed_acceleration'),
            'csp_speed_limit': value('csp_speed_limit') or value('speed_limit'),
        },
    ).toxml()
    xml = common.apply_active_calibration(xml, description_package=description_pkg)

    root = ET.fromstring(xml)
    arm_hw_sides = tuple(
        s for s in ('left', 'right')
        if any(
            j.attrib.get('name') == f'openarmx_{s}_joint1'
            for comp in root.findall('ros2_control')
            for j in comp.findall('joint')
        )
    )
    if arm_hw_sides != tuple(sides):
        raise ValueError('Selected arms do not match hardware components in robot_description')

    share = get_package_share_directory('openarmx_bringup')
    # Single runtime source of truth: compose directly from atomic module YAMLs.
    # (config/controllers/openarmx_control_v2.yaml is kept in parity for external tools such as openarmx_teleop_vr.)
    module_yamls = [f'{s}_arm_controllers.yaml' for s in sides]
    for s in sides:
        if side_has_gripper[s]:
            module_yamls.append(f'{s}_gripper_controllers.yaml')
    config = common.load_merged_module_yamls(module_yamls, update_rate=int(value('update_rate')))
    custom = value('config_file')
    if custom:
        with open(custom) as f:
            supplied = yaml.safe_load(f)
        common.deep_merge(config, supplied)

    guard_enabled = guard.configure(root, value, share, sides, mode, config, side_modes=side_modes)

    enabled = value('enable_forward_effort').lower()
    if enabled not in ('true', 'false', '1', '0'):
        raise ValueError('enable_forward_effort must be true/false')

    arm_limits = {}
    for key, maximum in (('max_velocity', 1.5), ('max_acceleration', 2.0)):
        requested = value(key)
        if requested:
            number = float(requested)
            if not math.isfinite(number) or not 0 < number <= maximum:
                raise ValueError(f'{key} must be finite in (0,{maximum}]')
            arm_limits[key] = number

    gripper_control = value('gripper_control')
    if gripper_control == 'auto':
        # Plan B: always keep the ultra-lightweight Topic ForwardCommandController inside
        # ros2_control_node (zero Action preemption storms during high-rate VR/KER teleop),
        # while legacy_gripper_relay exposes the external GripperCommand Action -> Topic bridge
        # for MoveIt / teach / panel buttons. Explicit gripper_control:=action remains supported.
        gripper_control = 'topic'
    if gripper_control not in ('topic', 'action'):
        raise ValueError('gripper_control must be auto, topic or action')

    xml, config, names, adapters, guard_startup = common.configure_arm_controllers_and_adapters(
        root=root,
        config=config,
        sides=sides,
        side_modes=side_modes,
        side_has_gripper=side_has_gripper,
        execution=execution,
        gripper_control=gripper_control,
        enable_forward_effort=enabled in ('true', '1'),
        feedforward_scale=value('feedforward_scale'),
        side_feedforward_scales={
            'left': value('left_feedforward_scale'),
            'right': value('right_feedforward_scale'),
        },
        guard_enabled=guard_enabled,
        guard_scope=value('torque_guard_scope'),
        update_rate=int(value('update_rate')),
        namespace=namespace,
        arm_limits=arm_limits,
        speed_kout=value('speed_kout'),
        trajectory_retime_enable=value('trajectory_retime_enable').lower() == 'true',
        forward_controller_name=value('forward_controller_name'),
        gripper_topic_controller_suffix='gripper_controller',
        cartesian_solver=value('cartesian_solver'),
        cartesian_response_mode=value('cartesian_response_mode'),
        cartesian_nonconverged_policy=value('cartesian_nonconverged_policy'),
        cartesian_validation_mode=value('cartesian_validation_mode'),
        node_factory=Node,
    )

    configuration = (
        f'control_mode={mode}, execution={execution}, arm_selection={selection}, '
        f'left_can={value("left_can_interface")}, right_can={value("right_can_interface")}, '
        f'hand={value("hand")}, left_gripper_mode={left_gripper_mode}, '
        f'right_gripper_mode={right_gripper_mode}, lower_body_slot={lower_body_slot}'
    )
    return common.build_staged_control_stack(
        xml=xml,
        config=config,
        controller_names=names,
        adapters=adapters,
        guard_startup=guard_startup,
        guard_enabled=guard_enabled,
        namespace=namespace,
        configuration_summary=configuration,
        launch_rviz=(value('launch_rviz').lower() == 'true'),
        rviz_config_path=os.path.join(description, 'rviz/bimanual.rviz'),
        staged_hardware_activation=True,
        node_factory=Node,
    )


def generate_launch_description():
    defaults = dict(
        use_fake_hardware='true',
        arm_selection='both',
        hand='true',
        control_mode='mit',
        execution='unified',
        left_control_mode='',
        right_control_mode='',
        left_ee_type='',
        right_ee_type='',
        left_gripper_transport='shared_can',
        right_gripper_transport='shared_can',
        left_gripper_can_interface='',
        right_gripper_can_interface='',
        gripper_bus_divider='5',
        left_gripper_bus_divider='',
        right_gripper_bus_divider='',
        gripper_control_mode='mit',
        left_gripper_control_mode='',
        right_gripper_control_mode='',
        gripper_csp_speed_limit='1.0',
        lower_body_slot='none',
        update_rate='250',
        left_can_interface='can1',
        right_can_interface='can0',
        speed_limit='0.5',
        config_file='',
        gripper_control='auto',
        enable_forward_effort='true',
        feedforward_scale='',
        left_feedforward_scale='',
        right_feedforward_scale='',
        namespace='',
        description_package='openarmx_integrated_description',
        description_file='openarmx.urdf.xacro',
        arm_type='openarmx',
        can_fd='false',
        launch_rviz='true',
        csp_speed_limit='1.0',
        fake_sensor_commands='false',
        speed_acceleration='10.0',
        speed_kout='',
        max_velocity='',
        max_acceleration='',
        trajectory_retime_enable='false',
        forward_controller_name='forward_position_controller',
        cartesian_solver='qp',
        cartesian_response_mode='precision',
        cartesian_nonconverged_policy='best_effort',
        cartesian_validation_mode='',
    )
    return LaunchDescription(
        [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
        + guard_module().declarations()
        + [OpaqueFunction(function=setup)]
    )
