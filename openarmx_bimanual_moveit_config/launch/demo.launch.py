"""Original MoveIt entry point, enhanced control stack."""
import os
import math
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription, RegisterEventHandler, EmitEvent, LogInfo
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def setup(context):
    val=lambda key:LaunchConfiguration(key).perform(context)
    if val('robot_controller') != 'joint_trajectory_controller':
        raise ValueError('MoveIt execution requires joint_trajectory_controller')
    for key, maximum in (('max_velocity', 1.5), ('max_acceleration', 2.0), ('csp_speed_limit', 15.0)):
        requested = val(key)
        if key == 'csp_speed_limit' and not requested:
            continue
        number = float(requested)
        if not math.isfinite(number) or not 0 < number <= maximum:
            raise ValueError(key + ' must be finite in (0,' + str(maximum) + ']')
    try:
        rate = int(val('update_rate'))
        if rate <= 0:
            raise ValueError
    except ValueError:
        raise ValueError('update_rate must be a positive integer in Hz') from None
    tolerance = float(val('allowed_start_tolerance'))
    if not math.isfinite(tolerance) or not 0 < tolerance <= math.radians(5):
        raise ValueError('allowed_start_tolerance must be finite in (0, 5 degrees] radians')
    bringup=os.path.join(get_package_share_directory('openarmx_bringup'),'launch/openarmx.bimanual.launch.py')
    args={key:val(key) for key in ('use_fake_hardware','control_mode','update_rate','description_package','description_file',
          'arm_type','right_can_interface','left_can_interface','can_fd','controllers_file','runtime_config_package',
          'enable_forward_effort','feedforward_scale','arm_prefix','csp_speed_limit','max_velocity','max_acceleration','trajectory_retime_enable','torque_guard_enable','torque_guard_config','torque_guard_trip_ratio','torque_guard_release_ratio','torque_guard_trip_duration_s','torque_guard_release_duration_s','torque_guard_scope')}
    # Empty CSP override follows the requested planning velocity.
    args['csp_speed_limit'] = val('csp_speed_limit') or val('max_velocity')
    args.update(robot_controller='joint_trajectory_controller',gripper_controller_mode='action',launch_rviz='false')
    moveit=os.path.join(get_package_share_directory('openarmx_bimanual_moveit_config'),'launch/move_group_v2.launch.py')
    moveit_action = IncludeLaunchDescription(PythonLaunchDescriptionSource(moveit),
        launch_arguments={'launch_rviz':val('launch_rviz'),'namespace':val('arm_prefix'),
            'max_velocity':val('max_velocity'),'max_acceleration':val('max_acceleration'),
            'allowed_start_tolerance':val('allowed_start_tolerance')}.items())
    expected = '/' + '/'.join(filter(None, (val('arm_prefix').strip('/'), 'openarmx_controllers_ready')))

    def controller_spawner(action):
        if not isinstance(action, Node):
            return False
        try:
            return action.node_name == expected
        except RuntimeError:
            return False

    def start_moveit(event, context):
        if context.is_shutdown:
            return []
        if event.returncode != 0:
            reason = 'Controller activation failed; MoveIt startup cancelled'
            return [LogInfo(msg=reason), EmitEvent(event=Shutdown(reason=reason))]
        return [LogInfo(msg='Controllers ready; starting MoveIt'), moveit_action]

    # Register the readiness dependency before starting bringup.
    return [RegisterEventHandler(OnProcessExit(
        target_action=controller_spawner, on_exit=start_moveit)),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(bringup), launch_arguments=args.items())]

def generate_launch_description():
    defaults=dict(update_rate='250',use_fake_hardware='false',control_mode='csp',robot_controller='joint_trajectory_controller',
        description_package='openarmx_integrated_description',description_file='openarmx.urdf.xacro',arm_type='openarmx',
        right_can_interface='can0',left_can_interface='can1',can_fd='false',controllers_file='openarmx_bimanual_controllers.yaml',
        runtime_config_package='openarmx_bringup',allowed_start_tolerance='0.02',max_velocity='1.0',max_acceleration='1.0',csp_speed_limit='',trajectory_retime_enable='true',enable_forward_effort='true',feedforward_scale='',arm_prefix='',launch_rviz='true')
    defaults.update(torque_guard_enable='false',torque_guard_config='',torque_guard_trip_ratio='0.90',torque_guard_release_ratio='0.85',torque_guard_trip_duration_s='0.10',torque_guard_release_duration_s='1.0',torque_guard_scope='per_arm')
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]+[OpaqueFunction(function=setup)])
