"""Attach MoveGroup to an existing S21 trajectory stack and its exact model."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, EmitEvent, LogInfo
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def start_tolerance(value):
    import math
    tolerance = float(value)
    if not math.isfinite(tolerance) or not 0 < tolerance <= math.radians(5):
        raise ValueError('allowed_start_tolerance must be finite in (0, 5 degrees] radians; zero disables MoveIt validation')
    return tolerance

def controller_plugin_environment(config):
    """Keep the affected Humble action plugin mapped until process exit."""
    import os
    import sys
    import xml.etree.ElementTree as ET
    from pathlib import Path
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    package = 'moveit_simple_controller_manager'
    if (sys.platform != 'linux' or config.get('moveit_controller_manager') !=
            package + '/MoveItSimpleControllerManager'):
        return {}
    manifest = Path(get_package_share_directory(package)) / 'package.xml'
    if ET.parse(manifest).getroot().findtext('version') != '2.5.10':
        return {}
    # 2.5.10 destroys its plugin loader before the controller node callback
    # groups. Their type-erased destructors may live in the unloaded DSO. A
    # process-scoped loader reference preserves those destructors; normal ROS
    # cleanup and exit status remain intact. Do not change the system library.
    library = Path(get_package_prefix(package)) / 'lib' / ('lib' + package + '.so')
    if not library.is_file() or any(c.isspace() or c == ':' for c in str(library)):
        raise RuntimeError('Cannot locate an unambiguous MoveIt 2.5.10 controller library: ' + str(library))
    previous = os.environ.get('LD_PRELOAD', '')
    preload = previous.split()
    if str(library) not in preload:
        preload.append(str(library))
    return {'LD_PRELOAD': ' '.join(preload)}

def setup(context):
    import time
    import rclpy
    from std_msgs.msg import String
    from rclpy.qos import QoSProfile, DurabilityPolicy
    value = lambda key: LaunchConfiguration(key).perform(context)
    namespace = value('namespace').strip('/')
    velocity = float(value('max_velocity'))
    acceleration = float(value('max_acceleration'))
    tolerance = start_tolerance(value('allowed_start_tolerance'))
    if not 0 < velocity <= 1.5 or not 0 < acceleration <= 2.:
        raise ValueError('MoveIt v2 limits: velocity (0,1.5] rad/s, acceleration (0,2] rad/s^2')
    ctx = rclpy.context.Context()
    # This helper only reads robot_description. Launch arguments such as
    # control_mode:=csp are not ROS remap rules for this temporary node.
    rclpy.init(args=[], context=ctx)
    node = rclpy.create_node('move_group_v2_model_loader', namespace=namespace, context=ctx)
    executor = rclpy.executors.SingleThreadedExecutor(context=ctx)
    executor.add_node(node)
    models = []
    sub = node.create_subscription(String, 'robot_description', lambda m: models.append(m.data), QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    deadline = time.monotonic() + 10
    try:
        while not models and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.1)
        if not models:
            raise RuntimeError('Start control_v2 execution:=trajectory first; no robot_description received')
        xml = models[-1]
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=ctx)
    config = MoveItConfigsBuilder('openarmx_bimanual', package_name='openarmx_bimanual_moveit_config').to_moveit_configs().to_dict()
    config['robot_description'] = xml
    config['moveit_manage_controllers'] = False
    config['trajectory_execution.allowed_start_tolerance'] = tolerance
    # TOTG's default 0.001 joint-distance threshold is 1 mm for the prismatic
    # gripper. Preserve sub-mm moves near its 0/44 mm named endpoints.
    config.setdefault('ompl', {})['min_angle_change'] = .00001
    import xml.etree.ElementTree as ET
    urdf_limits = {j.attrib['name']: float(j.find('limit').attrib['velocity'])
                   for j in ET.fromstring(xml).findall('joint')
                   if j.find('limit') is not None and 'velocity' in j.find('limit').attrib}
    for name, limits in config.get('robot_description_planning', {}).get('joint_limits', {}).items():
        if 'finger' not in name:
            limits.update(has_velocity_limits=True, max_velocity=min(velocity, urdf_limits.get(name, velocity)), has_acceleration_limits=True, max_acceleration=acceleration)
    environment = controller_plugin_environment(config)
    # Keep the executable's default move_group name. A process-wide __node
    # remap also renames its internal moveit_simple_controller_manager node,
    # producing duplicate /move_group parameter services. The dedicated
    # manager service is the one whose callback updates live TEM tolerances.
    critical_nodes = [Node(package='moveit_ros_move_group', executable='move_group', namespace=namespace, parameters=[config], additional_env=environment, output='screen')]
    rviz_nodes = []
    if value('launch_rviz').lower() == 'true':
        import os
        from ament_index_python.packages import get_package_share_directory
        rviz_nodes.append(Node(package='rviz2', executable='rviz2', namespace=namespace, parameters=[config], arguments=['-d', os.path.join(get_package_share_directory('openarmx_bimanual_moveit_config'),'config/moveit.rviz')]))
    def critical_exit(event, context):
        if context.is_shutdown:
            return []
        reason = f'MoveIt critical process {event.process_name} exited ({event.returncode})'
        return [LogInfo(msg=reason), EmitEvent(event=Shutdown(reason=reason))]
    return [RegisterEventHandler(OnProcessExit(target_action=child, on_exit=critical_exit))
            for child in critical_nodes] + critical_nodes + rviz_nodes

def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('namespace', default_value=''), DeclareLaunchArgument('launch_rviz', default_value='true'), DeclareLaunchArgument('max_velocity', default_value='1.0'), DeclareLaunchArgument('max_acceleration', default_value='1.0'), DeclareLaunchArgument('allowed_start_tolerance', default_value='0.02', description='MoveIt execution start mismatch tolerance in radians; (0, 5 degrees]'), OpaqueFunction(function=setup)])
