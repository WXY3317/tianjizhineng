from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def validate_flow_files(context):
    from pathlib import Path
    import yaml
    names = ('a1_config_file', 'a2_config_file', 'a3_config_file', 'place_config_file')
    seen = set()
    for name in names:
        path = Path(LaunchConfiguration(name).perform(context))
        if not path.is_file():
            raise RuntimeError(f'Missing flow configuration: {path}')
        data = yaml.safe_load(path.read_text())
        try:
            values = data['scene_vision_targets']['ros__parameters']
        except (KeyError, TypeError):
            raise RuntimeError(f'Expected scene_vision_targets.ros__parameters in {path}')
        if not isinstance(values, dict) or not values:
            raise RuntimeError(f'Empty/invalid flow parameters: {path}')
        duplicate = seen.intersection(values)
        if duplicate:
            raise RuntimeError(f'Duplicate flow parameters in {path}: {sorted(duplicate)}')
        seen.update(values)
    return []


def generate_launch_description():
    defaults = {'status_publish_rate_hz': ('2.0', float)}

    return LaunchDescription([DeclareLaunchArgument(k, default_value=v)
                              for k, (v, _) in defaults.items()] + [
        DeclareLaunchArgument('a1_config_file', default_value=PathJoinSubstitution([FindPackageShare('scene'), 'config', 'A1.yaml'])),
        DeclareLaunchArgument('a2_config_file', default_value=PathJoinSubstitution([FindPackageShare('scene'), 'config', 'A2.yaml'])),
        DeclareLaunchArgument('a3_config_file', default_value=PathJoinSubstitution([FindPackageShare('scene'), 'config', 'A3.yaml'])),
        DeclareLaunchArgument('place_config_file', default_value=PathJoinSubstitution([FindPackageShare('scene'), 'config', 'place.yaml'])),
        DeclareLaunchArgument('arm_positions_file',
                              default_value=PathJoinSubstitution([FindPackageShare('scene'), 'config', 'arm_positions.json'])),
        DeclareLaunchArgument('workpiece_range_file',
                              default_value=PathJoinSubstitution([FindPackageShare('scene'), 'config', 'workpieceRange.yaml'])),
        DeclareLaunchArgument('mqtt_host', default_value='127.0.0.1'),
        DeclareLaunchArgument('mqtt_port', default_value='1883'),
        DeclareLaunchArgument('mqtt_topic', default_value='vs/workpiece/6d_pose'),
        DeclareLaunchArgument('place_mqtt_topic', default_value='vs/workpiece/place_pose'),
        DeclareLaunchArgument('car_http_base_url', default_value='http://6.6.7.6:8092'),
        DeclareLaunchArgument('car_http_timeout_s', default_value='20.0'),
        DeclareLaunchArgument('place_photo_request_topic', default_value='waitingforphoto'),
        DeclareLaunchArgument('dry_run', default_value='false'),
        # 法兰沿自身局部 +Z 到夹具尖端的距离，单位米；换 10 cm 夹具时改为 '0.10'。
        # 若尖端位于法兰局部 -Z 方向，使用负值。启动命令传同名参数可临时覆盖。
        DeclareLaunchArgument('tool_tip_offset_z_m', default_value='0.20'),
        # 测试时跳过S6到站检查；正式运行设为true。
        DeclareLaunchArgument('grasp_require_s6_ready', default_value='false'),
        DeclareLaunchArgument('last_rotation_file', default_value='~/.ros/scene_last_rotation.json'),
        DeclareLaunchArgument('tool_z_angle_file', default_value='~/.ros/scene_tool_z_angle.json'),
        OpaqueFunction(function=validate_flow_files),
        Node(package='scene', executable='vision_targets', name='scene_vision_targets',
             output='screen', parameters=[
                 LaunchConfiguration('a1_config_file'),
                 LaunchConfiguration('a2_config_file'),
                 LaunchConfiguration('a3_config_file'),
                 LaunchConfiguration('place_config_file'), {
                 'arm_positions_file': LaunchConfiguration('arm_positions_file'),
                 'workpiece_range_file': LaunchConfiguration('workpiece_range_file'),
                 'mqtt_host': LaunchConfiguration('mqtt_host'),
                 'mqtt_port': ParameterValue(LaunchConfiguration('mqtt_port'), value_type=int),
                 'mqtt_topic': LaunchConfiguration('mqtt_topic'),
                 'place_mqtt_topic': LaunchConfiguration('place_mqtt_topic'),
                 'car_http_base_url': LaunchConfiguration('car_http_base_url'),
                 'car_http_timeout_s': ParameterValue(LaunchConfiguration('car_http_timeout_s'), value_type=float),
                 'place_photo_request_topic': LaunchConfiguration('place_photo_request_topic'),
                 'dry_run': ParameterValue(LaunchConfiguration('dry_run'), value_type=bool),
                 'tool_tip_offset_z_m': ParameterValue(LaunchConfiguration('tool_tip_offset_z_m'), value_type=float),
                 'grasp_require_s6_ready': ParameterValue(LaunchConfiguration('grasp_require_s6_ready'), value_type=bool),
                 'last_rotation_file': LaunchConfiguration('last_rotation_file'),
                 'tool_z_angle_file': LaunchConfiguration('tool_z_angle_file'),
                 **{k: ParameterValue(LaunchConfiguration(k), value_type=t)
                    for k, (_, t) in defaults.items()},
             }]),
    ])
