from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    defaults = {
        # position1 完成后到发送 position2 的间隔，单位秒。
        'interval': ('1.0', float),
        # /scene/status 定时发布频率，单位 Hz。
        'status_publish_rate_hz': ('2.0', float),
        # 抓取后回退、左臂 pre、躯干回零，最后移动到这组左臂关节角；单位弧度。
        'left_post_grasp_joints': ('[2.845654625621635, 0.4907167724907257, '
                                   '-2.826141844584338, -1.5708835932574963, '
                                   '-2.0122948143793824, 0.49986229777117597, '
                                   '-1.035084966187757]', str),
        'right_handover_joints': ('[0.2175552912610932, -0.4690223298884362, '
                                  '-0.19600047499896323, -1.5263951506241609, '
                                  '-1.1898433109620943, -0.5670400206804377, '
                                  '-1.070166084152843]', str),
        'right_post_grasp_joints': ('[2.84704,0.46903,-2.82737,-1.54347,-1.98059,0.51953,-1.08505]', str),
        'left_handover_joints': ('[0.21863,-0.49051,-0.19696,-1.55473,-1.15677,-0.54807,-1.01652]', str),
        'handover_y_offset_m': ('0.065', float),
        'left_handover_y_offset_m': ('0.063', float),
        'body_x_forward_m': ('0.25', float), #根据工件的位置躯干向前大平移距离
        'body_x_mid_forward_m': ('0.10', float),#根据工件的位置躯干向前中平移距离
        'body_x_backward_m': ('0.20', float),#根据工件的位置躯干向后大平移距离
        # position1.X 的躯干 X 平移分界，单位米，边界包含。
        'body_x_backward_threshold_m': ('0.53', float), #根据工件的位置躯干向后大平移边界
        'body_x_forward_threshold_m': ('0.82', float), #根据工件的位置躯干向前大平移边界
        'body_x_mid_forward_threshold_m': ('0.70', float),#根据工件的位置躯干向前中平移边界
        'body_z_lower_m': ('0.00', float),
        # 躯干 J6 绝对目标角幅值：左臂取负，右臂取正；只改 J6。
        'body_j6_small_turn_rad': ('0.5', float),
        # 首次抓取 J6 转动区间；第二次小角度分支也使用相同外边界。
        'body_j6_y_min_m': ('-0.10', float),
        'body_j6_y_max_m': ('0.10', float),
    }

    return LaunchDescription([DeclareLaunchArgument(k, default_value=v)
                              for k, (v, _) in defaults.items()] + [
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
        DeclareLaunchArgument('allow_tool_z_rotation', default_value='true'),
        DeclareLaunchArgument('last_rotation_file', default_value='~/.ros/scene_last_rotation.json'),
        DeclareLaunchArgument('tool_z_angle_file', default_value='~/.ros/scene_tool_z_angle.json'),
        Node(package='scene', executable='vision_targets', name='scene_vision_targets',
             output='screen', parameters=[{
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
                 'allow_tool_z_rotation': ParameterValue(LaunchConfiguration('allow_tool_z_rotation'), value_type=bool),
                 'last_rotation_file': LaunchConfiguration('last_rotation_file'),
                 'tool_z_angle_file': LaunchConfiguration('tool_z_angle_file'),
                 **{k: ParameterValue(LaunchConfiguration(k), value_type=t)
                    for k, (_, t) in defaults.items()},
             }]),
    ])
