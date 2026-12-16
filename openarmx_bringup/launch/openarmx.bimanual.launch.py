# Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
#
# Copyright (c) 2026 Tianjin Oribot Intelligent Robot Co., Ltd.
# https://www.openarmx.com
#
# This work is licensed under the Creative Commons Attribution-NonCommercial-ShareAlike
# 4.0 International License (CC BY-NC-SA 4.0).
# To view a copy of this license, visit:
#
# http://creativecommons.org/licenses/by-nc-sa/4.0/
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND.

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """Start the platform FPC/JTC stack with internal MIT dynamics."""
    declared_arguments = [
        DeclareLaunchArgument(
            "description_package",
            default_value="openarmx_integrated_description",
            description="Description package with robot URDF/xacro files.",
        ),
        DeclareLaunchArgument(
            "description_file",
            default_value="openarmx.urdf.xacro",
            description="URDF/XACRO description file with the robot.",
        ),
        DeclareLaunchArgument(
            "arm_type",
            default_value="openarmx",
            description="Arm selector (e.g., openarmx).",
        ),
        DeclareLaunchArgument(
            "use_fake_hardware",
            default_value="false",
            description="Use fake hardware instead of real hardware.",
        ),
        DeclareLaunchArgument(
            "fake_sensor_commands",
            default_value="false",
            description="Mirror command interfaces into sensor state interfaces for fake hardware.",
        ),
        DeclareLaunchArgument(
            "hand",
            default_value="true",
            description="是否包含夹爪关节和夹爪电机（false 只启动 7 个手臂关节）",
        ),
        DeclareLaunchArgument(
            "gripper_controller_mode",
            default_value="topic",
            choices=["topic", "action"],
            description="J8 独立控制后端：topic 用于连续遥操作，action 用于任务式夹持",
        ),
        DeclareLaunchArgument(
            "robot_controller",
            default_value="joint_trajectory_controller",
            choices=["forward_position_controller",
                     "forward_velocity_controller",
                     "joint_trajectory_controller"],
            description="Robot controller to start.",
        ),
        DeclareLaunchArgument(
            "runtime_config_package",
            default_value="openarmx_bringup",
            description="Package with the controller's configuration in config folder.",
        ),
        DeclareLaunchArgument(
            "arm_prefix",
            default_value="",
            description="Prefix for the arm for topic namespacing.",
        ),
        DeclareLaunchArgument(
            "right_can_interface",
            default_value="can0",
            description="CAN interface to use for the right arm.",
        ),
        DeclareLaunchArgument(
            "left_can_interface",
            default_value="can1",
            description="CAN interface to use for the left arm.",
        ),
        DeclareLaunchArgument(
            "controllers_file",
            default_value="openarmx_bimanual_controllers.yaml",
            description="Base controllers YAML file under runtime_config_package/config/controllers.",
        ),
        DeclareLaunchArgument(
            "controller_override_file",
            default_value="",
            description="Optional additional controller-manager YAML file, such as MIT candidate parameters.",
        ),
        DeclareLaunchArgument(
            "can_fd",
            default_value="false",
            description="Enable CAN-FD for both arms (true) or use classic CAN (false).",
        ),
        DeclareLaunchArgument(
            "control_mode",
            default_value="mit",
            choices=["mit", "csp", "speed"],
            description="Low-level arm motor mode: MIT, CSP position, or Speed velocity; J8 remains MIT position controlled in Speed mode.",
        ),
        DeclareLaunchArgument(
            "csp_speed_limit",
            default_value="0.5",
            description="CSP motor-side speed limit in rad/s; passed to the hardware plugin.",
        ),
        DeclareLaunchArgument("speed_mode_limit", default_value="0.5",
            description="Motor-side velocity command cap in rad/s."),
        DeclareLaunchArgument("speed_velocity_law", default_value="0",
            description="Speed law: 0=Kout*position error, 1=dq_ref+Kout*error, 2=dq_ref."),
        DeclareLaunchArgument("speed_kout", default_value="20.0",
            description="Outer speed feedback gain Kout in s^-1."),
        DeclareLaunchArgument("speed_acceleration", default_value="10.0",
            description="Motor-side Speed acceleration acc_rad in rad/s^2."),
        DeclareLaunchArgument(
            "enable_forward_effort",
            default_value="true",
            description="Enable internal RNEA feedforward in MIT FPC.",
        ),
        DeclareLaunchArgument(
            "launch_rviz",
            default_value="true",
            description="Start the package's default bimanual RViz. Set false when using the Cartesian panel RViz config.",
        ),
    ]
    declarations = declared_arguments
    import importlib.util
    spec = importlib.util.spec_from_file_location('openarmx_torque_guard_config', os.path.join(get_package_share_directory('openarmx_bringup'), 'launch/_internal/torque_guard_config.py'))
    guard = importlib.util.module_from_spec(spec); spec.loader.exec_module(guard)
    declarations += guard.declarations()
    declarations += [DeclareLaunchArgument('feedforward_scale', default_value=''),
                     DeclareLaunchArgument('left_feedforward_scale', default_value=''),
                     DeclareLaunchArgument('right_feedforward_scale', default_value=''),
                     DeclareLaunchArgument('gripper_control_mode', default_value='mit'),
                     DeclareLaunchArgument('update_rate', default_value='250'),
                     DeclareLaunchArgument('max_velocity', default_value=''),
                     DeclareLaunchArgument('max_acceleration', default_value=''),
                     DeclareLaunchArgument('trajectory_retime_enable', default_value='false')]
    def dispatch(context):
        val = lambda k: LaunchConfiguration(k).perform(context)
        guard.is_enabled(val)
        if val('robot_controller') not in ('forward_position_controller', 'forward_velocity_controller', 'joint_trajectory_controller'):
            raise ValueError('Unsupported robot_controller; use platform FPC or JTC')
        if val('robot_controller') == 'forward_velocity_controller' and val('control_mode') != 'speed':
            raise ValueError('forward_velocity_controller requires control_mode:=speed')
        # Package-owned old YAML paths are aliases; custom YAML is explicit.
        config_name = val('controllers_file')
        known = {'openarmx_bimanual_controllers.yaml','openarmx_bimanual_controllers_namespaced.yaml',
                 'openarmx_v10_bimanual_controllers.yaml','openarmx_v10_bimanual_controllers_namespaced.yaml',
                 'openarmx_bimanual_controllers_gripper_forward.yaml'}
        config_file = ''
        if config_name not in known or val('runtime_config_package') != 'openarmx_bringup':
            config_file = config_name if os.path.isabs(config_name) else os.path.join(
                get_package_share_directory(val('runtime_config_package')), 'config/controllers', config_name)
        override = val('controller_override_file')
        if override:
            if config_file: raise ValueError('Use one custom config/override file with the compatibility launch')
            config_file = override
        args = {k:val(k) for k in ('use_fake_hardware','hand','control_mode','left_can_interface',
            'right_can_interface','description_package','description_file','arm_type','can_fd','launch_rviz',
            'enable_forward_effort','feedforward_scale','left_feedforward_scale','right_feedforward_scale',
            'gripper_control_mode','update_rate','csp_speed_limit','fake_sensor_commands',
            'speed_acceleration','speed_kout','max_velocity','max_acceleration','trajectory_retime_enable')}
        args.update({k:val(k) for k in guard.DEFAULT_ARGS})
        args.update(execution='trajectory' if val('robot_controller') == 'joint_trajectory_controller' else 'forward',
                    gripper_control=val('gripper_controller_mode'), namespace=val('arm_prefix'),
                    speed_limit=val('speed_mode_limit'), config_file=config_file)
        if val('robot_controller') == 'forward_velocity_controller':
            args['forward_controller_name'] = 'forward_velocity_controller'
        path=os.path.join(get_package_share_directory('openarmx_bringup'),'launch/openarmx.control_v2.launch.py')
        return [IncludeLaunchDescription(PythonLaunchDescriptionSource(path), launch_arguments=args.items())]
    return LaunchDescription(declarations+[OpaqueFunction(function=dispatch)])
