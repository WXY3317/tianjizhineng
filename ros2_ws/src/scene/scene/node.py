"""Convert MQTT object poses in body_base to sequential flange targets."""
import copy
import base64
import json
import math
import os
import re
import tempfile
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import paho.mqtt.client as mqtt
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from gripper.msg import GripperCommand, GripperState
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Int8, String
from std_srvs.srv import Trigger

from .arm_positions import load_arm_positions
from .place import parse_place_target, car_position, flange_place_target
from .car_http import CarHttpClient, CarNavigation
from .workpiece_range import load_workpiece_range, position2_in_range, outside_y_a1
from .geometry import (_parse_payload, flange_target_from_tip, joint5_restore_waypoints,
                       parse_vision_message, relative_pose, compose_pose, classify_grasp, high_to_low_push, high_side_edge, high_side_inset, vertical_tool_orientation, rotate_vector, rotation_matrix, quaternion_multiply,
                       route_targets, tool_z_rotation_matrix,
                       tool_z_rotations, undo_tool_z_matrix, undo_tool_z_rotation,
                       workpiece_pose_from_flange)


class VisionTargets(Node):
    def __init__(self):
        super().__init__('scene_vision_targets')
        self.declare_parameter('mqtt_host', '127.0.0.1')
        self.declare_parameter('mqtt_port', 1883)
        self.declare_parameter('mqtt_topic', 'vs/workpiece/6d_pose')
        self.declare_parameter('place_mqtt_topic', 'vs/workpiece/place_pose')
        self.declare_parameter('place_photo_request_topic', 'waitingforphoto')
        self.declare_parameter('car_http_base_url', 'http://6.6.7.6:8092')
        self.declare_parameter('car_http_timeout_s', 20.0)
        self.declare_parameter('dry_run', True)
        from .action_parameters import declare_actions
        declare_actions(self)
        self.declare_parameter('interval', 1.0)
        self.declare_parameter('status_publish_rate_hz', 2.0)
        self.declare_parameter('tool_tip_offset_z_m', .20)
        self.declare_parameter('grasp_tilt_threshold_deg', 30.)
        self.declare_parameter('outside_grasp_tilt_threshold_deg', 45.)
        self.declare_parameter('a2_workpiece_diameter_m', 0.162)
        self.declare_parameter('a2_push_outside_m', 0.01)
        self.declare_parameter('a3_high_side_drop_m', .015)
        self.declare_parameter('a3_high_side_inset_m', .010)
        self.declare_parameter('a3_back_diameter_m', .080)
        self.declare_parameter('a2_push_distance_m', 0.08)
        self.declare_parameter('a2_push_opening_m', 0.0)
        self.declare_parameter('a2_body_j6_turn_rad', .5)
        self.declare_parameter('body_x_forward_m', .25)
        self.declare_parameter('body_x_mid_forward_m', .10)
        self.declare_parameter('body_x_backward_m', .20)
        self.declare_parameter('body_x_backward_threshold_m', .53)
        self.declare_parameter('body_x_forward_threshold_m', .75)
        self.declare_parameter('body_x_mid_forward_threshold_m', .70)
        self.declare_parameter('a3_body_x_mid_threshold_m', .70)
        self.declare_parameter('a3_body_x_forward_threshold_m', .84)
        self.declare_parameter('body_z_lower_m', .00)
        self.declare_parameter('body_j6_small_turn_rad', .5)
        self.declare_parameter('body_j6_y_min_m', -.10)
        self.declare_parameter('body_j6_y_max_m', .10)
        self.declare_parameter('max_arm_pose_age_s', .5)
        self.declare_parameter('grasp_require_s6_ready', False)
        self.declare_parameter('allow_tool_z_rotation', True)
        self.declare_parameter('a1_rank_candidates', True)
        self.declare_parameter('a2_rank_candidates', True)
        self.declare_parameter('last_rotation_file', '~/.ros/scene_last_rotation.json')
        self.declare_parameter('tool_z_angle_file', '~/.ros/scene_tool_z_angle.json')
        self.declare_parameter('left_post_grasp_joints',
                               '[2.845654625621635, 0.4907167724907257, '
                               '-2.826141844584338, -1.5708835932574963, '
                               '-2.0122948143793824, 0.49986229777117597, '
                               '-1.035084966187757]')
        self.declare_parameter('right_handover_joints',
                               '[0.2175552912610932, -0.4690223298884362, '
                               '-0.19600047499896323, -1.5263951506241609, '
                               '-1.1898433109620943, -0.5670400206804377, '
                               '-1.070166084152843]')
        self.declare_parameter('right_post_grasp_joints',
                               '[2.84704, 0.46903, -2.82737, -1.54347, -1.98059, 0.51953, -1.08505]')
        self.declare_parameter('left_handover_joints',
                               '[0.21863, -0.49051, -0.19696, -1.55473, -1.15677, -0.54807, -1.01652]')
        self.declare_parameter('handover_y_offset_m', .065)
        self.declare_parameter('left_handover_y_offset_m', .063)
        self.declare_parameter('arm_positions_file',
                               str(Path(get_package_share_directory('scene')) / 'config' / 'arm_positions.json'))
        self.declare_parameter('workpiece_range_file',
                               str(Path(get_package_share_directory('scene')) / 'config' / 'workpieceRange.yaml'))
        host = self.get_parameter('mqtt_host').value
        port = self.get_parameter('mqtt_port').value
        topic = self.get_parameter('mqtt_topic').value
        place_topic = self.get_parameter('place_mqtt_topic').value
        if not place_topic or place_topic == topic:
            raise ValueError('place_mqtt_topic must differ from mqtt_topic')
        self.dry_run = self.get_parameter('dry_run').value
        self.interval = float(self.get_parameter('interval').value)
        self.status_publish_rate_hz = float(self.get_parameter('status_publish_rate_hz').value)
        self.tool_tip_offset_z_m = float(self.get_parameter('tool_tip_offset_z_m').value)
        self.a2_workpiece_diameter_m = float(self.get_parameter('a2_workpiece_diameter_m').value)
        self.a2_push_outside_m = float(self.get_parameter('a2_push_outside_m').value)
        self.a3_high_side_drop_m = float(self.get_parameter('a3_high_side_drop_m').value)
        if not math.isfinite(self.a3_high_side_drop_m) or self.a3_high_side_drop_m < 0:
            raise ValueError('a3_high_side_drop_m must be finite and nonnegative')
        self.a3_back_diameter_m = float(self.get_parameter('a3_back_diameter_m').value)
        if not math.isfinite(self.a3_back_diameter_m) or self.a3_back_diameter_m <= 0:
            raise ValueError('a3_back_diameter_m must be finite and positive')
        self.a3_high_side_inset_m = float(self.get_parameter('a3_high_side_inset_m').value)
        if not math.isfinite(self.a3_high_side_inset_m) or self.a3_high_side_inset_m < 0:
            raise ValueError('a3_high_side_inset_m must be finite and nonnegative')
        self.a2_push_distance_m = float(self.get_parameter('a2_push_distance_m').value)
        self.a2_body_j6_turn_rad = float(self.get_parameter('a2_body_j6_turn_rad').value)
        if not math.isfinite(self.a2_body_j6_turn_rad) or self.a2_body_j6_turn_rad < 0.:
            raise ValueError('Invalid A2 J6 turn magnitude')
        self.a2_push_opening_m = float(self.get_parameter('a2_push_opening_m').value)
        if not all(math.isfinite(v) and v > 0. for v in
                   (self.a2_workpiece_diameter_m, self.a2_push_distance_m,
                    )) or not math.isfinite(self.a2_push_opening_m) or self.a2_push_opening_m < 0. or not math.isfinite(self.a2_push_outside_m) or self.a2_push_outside_m < 0.:
            raise ValueError('Invalid A2 push parameters')
        self.grasp_tilt_threshold_deg = float(self.get_parameter('grasp_tilt_threshold_deg').value)
        if (not math.isfinite(self.grasp_tilt_threshold_deg) or
                not 0. < self.grasp_tilt_threshold_deg <= 90.):
            raise ValueError('grasp_tilt_threshold_deg must be in (0, 90]')
        self.outside_grasp_tilt_threshold_deg = float(self.get_parameter('outside_grasp_tilt_threshold_deg').value)
        if (not math.isfinite(self.outside_grasp_tilt_threshold_deg) or
                not 0. < self.outside_grasp_tilt_threshold_deg <= 90.):
            raise ValueError('outside_grasp_tilt_threshold_deg must be in (0,90]')
        self.body_x_forward_m = float(self.get_parameter('body_x_forward_m').value)
        self.body_x_mid_forward_m = float(self.get_parameter('body_x_mid_forward_m').value)
        self.body_x_backward_m = float(self.get_parameter('body_x_backward_m').value)
        self.body_x_backward_threshold_m = float(self.get_parameter('body_x_backward_threshold_m').value)
        self.body_x_forward_threshold_m = float(self.get_parameter('body_x_forward_threshold_m').value)
        self.body_x_mid_forward_threshold_m = float(self.get_parameter('body_x_mid_forward_threshold_m').value)
        self.a3_body_x_mid_threshold_m = float(self.get_parameter('a3_body_x_mid_threshold_m').value)
        self.a3_body_x_forward_threshold_m = float(self.get_parameter('a3_body_x_forward_threshold_m').value)
        self.body_z_lower_m = float(self.get_parameter('body_z_lower_m').value)
        self.body_j6_small_turn_rad = float(self.get_parameter('body_j6_small_turn_rad').value)
        self.body_j6_y_min_m = float(self.get_parameter('body_j6_y_min_m').value)
        self.body_j6_y_max_m = float(self.get_parameter('body_j6_y_max_m').value)
        self.max_arm_pose_age_ns = int(self.get_parameter('max_arm_pose_age_s').value * 1e9)
        self.grasp_require_s6_ready = bool(self.get_parameter('grasp_require_s6_ready').value)
        self.allow_tool_z_rotation = bool(self.get_parameter('allow_tool_z_rotation').value)
        self.a1_rank_candidates = bool(self.get_parameter('a1_rank_candidates').value)
        self.a2_rank_candidates = bool(self.get_parameter('a2_rank_candidates').value)
        self.last_rotation_file = Path(self.get_parameter('last_rotation_file').value).expanduser()
        self.tool_z_angle_file = Path(self.get_parameter('tool_z_angle_file').value).expanduser()
        try:
            joint_values = json.loads(self.get_parameter('left_post_grasp_joints').value)
            if (not isinstance(joint_values, list) or len(joint_values) != 7 or
                    any(isinstance(v, bool) or not isinstance(v, (int, float)) or
                        not math.isfinite(v) for v in joint_values)):
                raise ValueError('expected seven finite joint angles in radians')
            self.left_post_grasp_joints = tuple(float(v) for v in joint_values)
        except (TypeError, ValueError) as exc:
            raise ValueError(f'Invalid left_post_grasp_joints: {exc}') from exc
        self.arm_positions = load_arm_positions(self.get_parameter('arm_positions_file').value)
        self.workpiece_range = load_workpiece_range(self.get_parameter('workpiece_range_file').value)
        if any(('home', side) not in self.arm_positions for side in ('left', 'right')):
            raise ValueError('Arm positions must contain left and right home targets')
        if not any(('body_photo', kind) in self.arm_positions
                   for kind in ('body_pose', 'body_pose_ptp')):
            raise ValueError(
                'Arm positions must contain body_photo body_pose or body_pose_ptp for body restoration')
        if ('body_home', 'body_joints') not in self.arm_positions:
            raise ValueError('Arm positions must contain body_home body_joints for back handover')
        self.right_handover_joints = self.parse_joint_parameter('right_handover_joints')
        self.right_post_grasp_joints = self.parse_optional_joint_parameter('right_post_grasp_joints')
        self.left_handover_joints = self.parse_optional_joint_parameter('left_handover_joints')
        self.handover_y_offset_m = float(self.get_parameter('handover_y_offset_m').value)
        self.left_handover_y_offset_m = float(self.get_parameter('left_handover_y_offset_m').value)
        if (not math.isfinite(self.handover_y_offset_m) or self.handover_y_offset_m <= 0 or
                not math.isfinite(self.left_handover_y_offset_m) or self.left_handover_y_offset_m <= 0):
            raise ValueError('Handover Y offsets must be positive and finite')
        if (not host or not 1 <= port <= 65535 or not topic or self.max_arm_pose_age_ns <= 0
                or not math.isfinite(self.interval) or self.interval < 0
                or not math.isfinite(self.status_publish_rate_hz) or self.status_publish_rate_hz <= 0
                or not -1. <= self.tool_tip_offset_z_m <= 1.):
            raise ValueError('Invalid MQTT, interval, status rate, tool offset, or arm feedback parameters')
        if any(not math.isfinite(value) or value < 0 for value in
               (self.body_x_forward_m, self.body_x_mid_forward_m,
                self.body_x_backward_m, self.body_z_lower_m)):
            raise ValueError('Body X/Z movement distances must be finite and nonnegative')
        if not math.isfinite(self.body_j6_small_turn_rad) or self.body_j6_small_turn_rad <= 0:
            raise ValueError('Body J6 turn angles must be finite and positive')
        if (not all(math.isfinite(value) for value in
                    (self.body_x_backward_threshold_m, self.body_x_forward_threshold_m,
                     self.body_x_mid_forward_threshold_m,
                     self.body_j6_y_min_m, self.body_j6_y_max_m)) or
                not (self.body_x_backward_threshold_m < self.body_x_mid_forward_threshold_m
                     < self.body_x_forward_threshold_m) or
                self.body_j6_y_min_m > -.05 or self.body_j6_y_max_m < .05):
            raise ValueError('Invalid body X thresholds or J6 Y range')

        if (not all(math.isfinite(v) for v in (self.a3_body_x_mid_threshold_m,
                                                self.a3_body_x_forward_threshold_m)) or
                not self.body_x_backward_threshold_m < self.a3_body_x_mid_threshold_m
                    < self.a3_body_x_forward_threshold_m):
            raise ValueError('Invalid outside A2 body X thresholds')

        self.arm_poses = {}
        self.arm_joints = None
        self.body_joints = None
        self.control_state = None
        self.last_task_id = None
        self.queue = None
        self.queue_lock = threading.Lock()
        self.targets = []
        self.state = 'idle'
        self.sent_at = 0.
        self.next_at = 0.
        self.waiting_task_id = None
        self.yaw_candidates = None
        self.yaw_index = 0
        self.position1_solution = None
        self.position1_goal = None
        self.grasp_workpiece_pose = None
        self.workpiece_grasp_records = {}
        self.position1_tip = None
        self.descent_retry_count = 0
        self.grasp_target = None
        self.vision_label = None
        self.grasp_flow = 'A1'
        self.a2_gripper_opened = False
        self.a2_wait_state = 'idle'
        self.body_pre_grasp_pending = False
        self.body_pre_grasp_used = False
        self.body_shift_pending = False
        self.body_shift_used = False
        self.body_shift_m = 0.
        self.body_lower_pending = False
        self.body_lower_used = False
        self.body_lower_m = 0.
        self.body_pose_feedback = None
        self.attached_workpiece = None
        self.workpiece_faces = {'left': None, 'right': None}
        self.front_grasp_arms = []
        self.second_grasp_skipped = False
        self.back_first_arm = None
        self.back_empty_place_pending = False
        self.back_second_payload = None
        self.back_second_skip = False
        self.back_second_y = None
        self.post_grasp_targets = []
        self.post_grasp_dual_pending = False
        self.gripper_pending = None
        self.gripper_states = {}
        self.workpiece_relative = None
        self.place_actions = []
        self.place_step = None
        self.place_payload = None
        self.place_target = None
        self.place_side = None
        self.place_mode = None
        self.place_slot = 1
        self.place_approach_pose = None
        self.place_active = False
        self.workpiece_attachments = {}
        self.saw_motion = False
        self.restore_mode = False
        self.joint_restore_steps = None
        self.joint_restore_index = 0
        self.preset_targets = []
        self.preset_name = None
        self.body_move_pending = False
        self.preset_body_j4_pending = False
        self.start_sequence_stage = None
        self.grasp_photo_ready = False
        self.parallel_gripper_pending = {}
        self.workflow_state = 'running'
        self.status_reason = None
        self.completed_grasps = None
        self.last_status_data = None
        self.target_publishers = {
            side: self.create_publisher(PoseStamped, f'/gento_control/{side}/target_pose', 1)
            for side in ('left', 'right')}
        self.ptp_publishers = {
            side: self.create_publisher(PoseStamped, f'/gento_control/{side}/target_pose_ptp', 1)
            for side in ('left', 'right')}
        self.elbow_target_publishers = {
            side: self.create_publisher(String, f'/gento_control/{side}/target_pose_elbow', 1)
            for side in ('left', 'right')}
        self.elbow_ptp_publishers = {
            side: self.create_publisher(String, f'/gento_control/{side}/target_pose_ptp_elbow', 1)
            for side in ('left', 'right')}
        self.elbow_joint_publishers = {
            side: self.create_publisher(String, f'/gento_control/{side}/target_joints_elbow', 1)
            for side in ('left', 'right')}
        self.a1_rank_publishers = {
            side: self.create_publisher(String, f'/gento_control/{side}/target_pose_a1_ranked', 1)
            for side in ('left', 'right')}
        self.a1_ranking_pending = False
        self.status_pub = self.create_publisher(String, '/scene/status', 10)
        self.car_position_target = None
        self.auto_cycle_active = False
        self.car_place_requested = False
        self.car_grasp_entry_pending = False
        self.grasp_entry_arrived = False
        self.car_navigation = CarNavigation(CarHttpClient(
            self.get_parameter('car_http_base_url').value,
            self.get_parameter('car_http_timeout_s').value))
        self.workpiece_pose_pub = self.create_publisher(PoseStamped, '/scene/workpiece_pose', 10)
        self.workpiece_pose_pubs = {
            side: self.create_publisher(PoseStamped, f'/scene/workpiece_pose/{side}', 10)
            for side in ('left', 'right')}
        self.joint_publishers = {
            side: self.create_publisher(JointState, f'/gento_control/{side}/target_joints', 1)
            for side in ('left', 'right')}
        self.dual_joint_publisher = self.create_publisher(
            JointState, '/gento_control/dual/target_joints', 1)
        self.body_pose_publisher = self.create_publisher(
            PoseStamped, '/gento_control/body/target_pose', 1)
        self.body_pose_ptp_publisher = self.create_publisher(
            PoseStamped, '/gento_control/body/target_pose_ptp', 1)
        self.body_joint_publisher = self.create_publisher(
            JointState, '/gento_control/body/target_joints', 1)
        self.gripper_publishers = {side: self.create_publisher(
            GripperCommand, f'/{side}_gripper/command', 1) for side in ('left', 'right')}
        for side in ('left', 'right'):
            self.create_subscription(GripperState, f'/{side}_gripper/state',
                                     lambda msg, arm=side: self.on_gripper_state(arm, msg), 10)
        for side in ('left', 'right'):
            self.create_subscription(PoseStamped, f'/gento_feedback/{side}/tcp_pose_body_base',
                                     lambda message, arm=side: self.on_arm_pose(arm, message), 10)
        self.create_subscription(String, '/gento_control/status', self.on_control_status, 10)
        self.create_subscription(JointState, '/gento_feedback/joint_states', self.on_joint_states, 10)
        self.create_subscription(JointState, '/gento_feedback/body/joint_states', self.on_body_joint_states, 10)
        self.create_subscription(PoseStamped, '/gento_feedback/body/tcp_pose',
                                 self.on_body_pose, 10)
        self.create_subscription(Int8, '/scene/arm_position', self.on_arm_position, 10)
        self.create_subscription(Int8, '/scene/body_move', self.on_body_move, 10)
        self.create_subscription(String, '/scene/start', self.on_start, 10)
        self.create_service(Trigger, '/scene/car_retry', self.retry_car_navigation)
        self.create_service(Trigger, '/scene/restore_tool_z', self.restore_tool_z)
        self.create_service(Trigger, '/scene/attach_workpiece', self.attach_workpiece)
        self.create_service(Trigger, '/scene/detach_workpiece', self.detach_workpiece)
        self.create_timer(.05, self.tick)
        self.status_timer = self.create_timer(1. / self.status_publish_rate_hz, self.publish_status)

        self.mqtt = mqtt.Client(client_id='scene_vision_targets', clean_session=True)
        self.mqtt_topic = topic
        self.place_mqtt_topic = place_topic
        self.place_photo_request_topic = self.get_parameter('place_photo_request_topic').value
        self.mqtt.on_connect = self.on_connect
        self.mqtt.on_message = self.on_message
        self.mqtt.connect_async(host, port, keepalive=30)
        self.mqtt.loop_start()
        self.report('waiting_for_target')

    def status_json(self):
        state = getattr(self, 'workflow_state', 'running')
        status = {'state': state,
                  'workpieces': getattr(self, 'workpiece_faces', {'left': None, 'right': None})}
        if state == 'failed':
            status['reason'] = getattr(self, 'status_reason', None) or 'rejected'
        elif state in ('success', 'scrap_success') and getattr(self, 'completed_grasps', None) is not None:
            status['completed_grasps'] = self.completed_grasps
        return json.dumps(status)

    def publish_status(self):
        data = VisionTargets.status_json(self)
        self.status_pub.publish(String(data=data))
        self.last_status_data = data

    def report(self, state, **details):
        if state in ('grasp_started', 'start_started', 'start_navigation_started', 'end_started', 'place_started', 'body_move_sent'):
            self.workflow_state = 'running'
            self.status_reason = None
            self.completed_grasps = None
        elif state in ('post_grasp_completed', 'post_grasp_skipped_completed'):
            self.workflow_state = 'scrap_success'
            self.status_reason = None
            self.completed_grasps = details.get('completed_grasps', 2)
        elif state == 'place_completed':
            self.workflow_state = 'place_success'
            self.status_reason = None
            self.completed_grasps = None
        elif state == 'rejected':
            self.workflow_state = 'failed'
            self.status_reason = details.get('reason', state)
            self.completed_grasps = None
        data = VisionTargets.status_json(self)
        if data != getattr(self, 'last_status_data', None):
            VisionTargets.publish_status(self)
        if state == 'rejected':
            self.get_logger().warning(str(details.get('reason', state)))
        else:
            self.get_logger().info(f'{state}: {details}')

    def on_connect(self, client, _userdata, _flags, result_code):
        if result_code == 0:
            client.subscribe(self.mqtt_topic, qos=0)
            client.subscribe(self.place_mqtt_topic, qos=0)
            self.get_logger().info(f'MQTT subscribed: {self.mqtt_topic}')
            self.get_logger().info(f'MQTT subscribed: {self.place_mqtt_topic}')
        else:
            self.get_logger().warning(f'MQTT connection rejected: {result_code}')

    def log_raw_mqtt(self, topic, message):
        """Log before filtering; preserve original text or exact invalid UTF-8 bytes."""
        logger = getattr(self, 'get_logger', lambda: None)()
        info = getattr(logger, 'info', None)
        if info is None:
            return
        raw = bytes(message.payload)
        record = {'received_unix_ns': time.time_ns(), 'topic': topic,
                  'retain': bool(message.retain), 'qos': getattr(message, 'qos', None),
                  'scene_state': getattr(self, 'state', None)}
        try:
            record['payload'] = raw.decode('utf-8')
        except UnicodeDecodeError:
            record['payload'] = None
            record['payload_base64'] = base64.b64encode(raw).decode('ascii')
        info('mqtt_target_received: ' + json.dumps(record, ensure_ascii=False))

    def on_message(self, _client, _userdata, message):
        topic = getattr(message, 'topic', getattr(self, 'mqtt_topic', 'vs/workpiece/6d_pose'))
        if topic in (getattr(self, 'mqtt_topic', 'vs/workpiece/6d_pose'),
                     getattr(self, 'place_mqtt_topic', None)):
            VisionTargets.log_raw_mqtt(self, topic, message)
        # Retained positions may be old; never turn them into a new motion.
        if message.retain:
            return
        if topic == getattr(self, 'place_mqtt_topic', None):
            with self.queue_lock:
                if self.state == 'place_mqtt_wait' and self.place_payload is None:
                    self.place_payload = bytes(message.payload)
            return
        if topic != getattr(self, 'mqtt_topic', 'vs/workpiece/6d_pose'):
            return
        empty_result = False
        try:
            value = _parse_payload(message.payload)
            label = value.get('label')
        except (ValueError, UnicodeError):
            # Keep malformed payloads on the existing rejection path in tick().
            pass
        else:
            empty_result = value == dict.fromkeys(('label', 'position1', 'position2', 'orientation'), 'no')
            if not empty_result and label not in ('无遮挡正面', '无遮挡背面', '有遮挡正面', '有遮挡背面'):
                return
        with self.queue_lock:
            if (self.queue is None and self.state in ('idle', 'awaiting_second_target')
                    and getattr(self, 'grasp_photo_ready', False)
                    and not self.restore_mode and
                    (self.attached_workpiece is None or self.state == 'awaiting_second_target' or empty_result)):
                self.queue = bytes(message.payload)
            else:
                self.get_logger().warning('Vision target ignored while another target is active')

    def on_arm_pose(self, side, message):
        if message.header.frame_id == 'body_base':
            self.arm_poses[side] = message
            if (side in getattr(self, 'workpiece_attachments', {}) or
                    (self.attached_workpiece is not None and self.attached_workpiece[0] == side)):
                if self.current_arm_pose(side) is not None:
                    try:
                        if self.attached_workpiece is not None and self.attached_workpiece[0] == side:
                            self.publish_workpiece_pose(message)
                        else:
                            VisionTargets.publish_workpiece_pose(self, message, side=side)
                    except ValueError as exc:
                        self.get_logger().warning(f'Invalid flange pose for workpiece tracking: {exc}')

    def publish_workpiece_pose(self, flange, side=None):
        attached = self.attached_workpiece
        if side is None:
            if attached is None:
                raise ValueError('No workpiece selected for pose publishing')
            side = attached[0]
        attachments = getattr(self, 'workpiece_attachments', {})
        if side in attachments:
            yaw_deg, relative = attachments[side]
        elif attached is not None and attached[0] == side:
            yaw_deg, relative = attached[1], getattr(self, 'workpiece_relative', None)
        else:
            raise ValueError(f'No {side} workpiece attachment for pose publishing')
        flange_position = tuple(getattr(flange.pose.position, axis) for axis in 'xyz')
        flange_orientation = tuple(getattr(flange.pose.orientation, axis) for axis in 'xyzw')
        if relative is not None:
            position, orientation = compose_pose(flange_position, flange_orientation, relative)
        else:
            # Legacy/manual records only; new captures always store full relative poses.
            position, orientation = workpiece_pose_from_flange(
                flange_position, flange_orientation, self.tool_tip_offset_z_m, yaw_deg)
        output = PoseStamped()
        output.header.stamp = flange.header.stamp
        output.header.frame_id = 'body_base'
        output.pose.position.x, output.pose.position.y, output.pose.position.z = position
        (output.pose.orientation.x, output.pose.orientation.y,
         output.pose.orientation.z, output.pose.orientation.w) = orientation
        if self.attached_workpiece is not None and self.attached_workpiece[0] == side:
            self.workpiece_pose_pub.publish(output)
        side_publisher = getattr(self, 'workpiece_pose_pubs', {}).get(side)
        if side_publisher is not None:
            side_publisher.publish(output)

    def final_cleanup_targets(self):
        return [
            ('body_zero', 'body_joints', (0.,) * 6, None),
            ('left_home', 'joints', self.arm_positions['home', 'left'], None),
            ('right_home', 'joints', self.arm_positions['home', 'right'], None),
        ]

    def attach_workpiece(self, _request, response):
        """Record the position2 workpiece and begin the post-grasp sequence."""
        if (getattr(self, 'grasp_flow', 'A1') in ('A2', 'A3') or
                getattr(self, 'occluded_grasp', False)):
            response.success, response.message = False, 'Adjustment does not attach or count a workpiece'
            return response
        second_front_grasp = (len(getattr(self, 'front_grasp_arms', [])) == 1 and
                              getattr(self, 'vision_label', None) in ('无遮挡正面', '无遮挡背面') and
                              self.grasp_target is not None and
                              self.grasp_target[0] != self.front_grasp_arms[0])
        if self.attached_workpiece is not None and not second_front_grasp:
            response.success, response.message = False, 'A workpiece is already attached'
        elif (self.grasp_target is None or self.position1_goal is None or
              self.state != 'idle' or self.queue is not None or getattr(self, 'gripper_pending', None)):
            response.success, response.message = False, 'No completed position2 target ready for attachment'
        else:
            side, yaw_deg = self.grasp_target
            if self.position1_goal[0] != side:
                response.success, response.message = False, 'Grasp arm does not match the active vision label'
            elif self.control_state in ('running', 'recovering'):
                response.success, response.message = False, 'Arm control is busy'
            elif (self.target_publishers[side].get_subscription_count() == 0 or
                  any(self.joint_publishers[arm].get_subscription_count() == 0
                      for arm in ('left', 'right')) or
                  self.body_joint_publisher.get_subscription_count() == 0):
                response.success, response.message = False, 'Post-grasp motion subscriber is unavailable'
            elif (flange := self.current_arm_pose(side)) is None:
                response.success, response.message = False, f'No fresh {side} flange pose'
            else:
                previous_attachment = self.attached_workpiece
                previous_relative = getattr(self, 'workpiece_relative', None)
                attachments = getattr(self, 'workpiece_attachments', {})
                previous_entry = attachments.get(side)
                try:
                    mqtt_pose = getattr(self, 'grasp_workpiece_pose', None)
                    if mqtt_pose is None:
                        raise ValueError('Original MQTT position2 pose is required for attachment')
                    flange_p = tuple(getattr(flange.pose.position, axis) for axis in 'xyz')
                    flange_q = tuple(getattr(flange.pose.orientation, axis) for axis in 'xyzw')
                    relative = relative_pose(flange_p, flange_q, *mqtt_pose)
                    tool_pose = workpiece_pose_from_flange(flange_p, flange_q, self.tool_tip_offset_z_m, 0.)
                    tool_relative = relative_pose(*tool_pose, *mqtt_pose)
                    self.attached_workpiece = (side, yaw_deg)
                    self.workpiece_relative = relative
                    self.workpiece_attachments = attachments
                    attachments[side] = (yaw_deg, relative)
                    self.publish_workpiece_pose(flange)
                except ValueError as exc:
                    self.attached_workpiece = previous_attachment
                    self.workpiece_relative = previous_relative
                    if previous_entry is None:
                        attachments.pop(side, None)
                    else:
                        attachments[side] = previous_entry
                    response.success, response.message = False, f'Cannot capture workpiece attachment: {exc}'
                else:
                    record = {'mqtt_workpiece_pose': mqtt_pose,
                              'grasp_flange_pose': (flange_p, flange_q), 'grasp_tool_pose': tool_pose,
                              'flange_to_workpiece': relative, 'tool_to_workpiece': tool_relative,
                              'tool_z_rotation_deg': yaw_deg}
                    if not hasattr(self, 'workpiece_grasp_records'):
                        self.workpiece_grasp_records = {}
                    self.workpiece_grasp_records[side] = record
                    self.report('workpiece_attachment_geometry', arm=side, **record)
                    if not hasattr(self, 'workpiece_faces'):
                        self.workpiece_faces = {'left': None, 'right': None}
                    label = getattr(self, 'vision_label', None)
                    self.workpiece_faces[side] = ('front' if label == '无遮挡正面' else
                                                  'back' if label == '无遮挡背面' else None)
                    _, retreat_position, retreat_orientation = self.position1_goal
                    j4_clearance = [('body_j4_clearance', 'body_joints', None, None)]
                    body_restore = []
                    if (getattr(self, 'body_pre_grasp_used', False) or
                            getattr(self, 'body_shift_used', False) or
                            getattr(self, 'body_lower_used', False)):
                        xyz, xyzw = VisionTargets.body_photo_pose(self.arm_positions)
                        body_restore.append(('body_photo_restore', 'body_pose', xyz, xyzw))
                    if (getattr(self, 'vision_label', None) == '无遮挡正面' or
                            getattr(self, 'front_grasp_arms', [])):
                        other = 'right' if side == 'left' else 'left'
                        self.front_grasp_arms.append(side)
                        if len(self.front_grasp_arms) == 1 and not body_restore:
                            xyz, xyzw = VisionTargets.body_photo_pose(self.arm_positions)
                            body_restore = [('body_photo_restore', 'body_pose', xyz, xyzw)]
                        self.post_grasp_targets = [
                            (f'{side}_retreat', 'cartesian', retreat_position, retreat_orientation),
                            *j4_clearance,
                            (f'{side}_grasp_pre', 'joints', self.arm_positions['pre', side], None),
                            (f'{other}_grasp_pre', 'joints', self.arm_positions['pre', other], None),
                            *body_restore,
                        ]
                        if len(self.front_grasp_arms) == 2:
                            self.post_grasp_targets.extend(VisionTargets.final_cleanup_targets(self))
                    elif side == 'left':
                        self.back_first_arm = side
                        xyz, xyzw = VisionTargets.body_photo_pose(self.arm_positions)
                        self.post_grasp_targets = [
                            ('retreat', 'cartesian', retreat_position, retreat_orientation),
                            *j4_clearance,
                            ('pre', 'joints', self.arm_positions['pre', 'left'], None),
                            ('body_photo_restore', 'body_pose', xyz, xyzw),
                        ]
                    else:
                        self.back_first_arm = side
                        xyz, xyzw = VisionTargets.body_photo_pose(self.arm_positions)
                        self.post_grasp_targets = [
                            ('right_retreat', 'cartesian', retreat_position, retreat_orientation),
                            *j4_clearance,
                            ('right_grasp_pre', 'joints', self.arm_positions['pre', 'right'], None),
                            ('body_photo_restore', 'body_pose', xyz, xyzw),
                        ]
                    self.grasp_target = None
                    self.report('workpiece_attached', arm=side, tool_z_rotation_deg=yaw_deg)
                    response.success = self.send_post_grasp_next()
                    response.message = ('Workpiece attached; retreat started, then configured post-grasp steps'
                                        if response.success else
                                        'Workpiece attached, but retreat could not start; check /scene/status')
        return response

    @staticmethod
    def arm_position_id(arm_positions, name):
        return next((key for key, value in arm_positions.items()
                     if isinstance(key, int) and value == name), None)

    @staticmethod
    def body_photo_pose(arm_positions):
        for kind in ('body_pose', 'body_pose_ptp'):
            if ('body_photo', kind) in arm_positions:
                return arm_positions['body_photo', kind]
        raise KeyError(('body_photo', 'body_pose'))

    def parse_joint_parameter(self, name):
        values = json.loads(self.get_parameter(name).value)
        if (not isinstance(values, list) or len(values) != 7 or
                any(isinstance(v, bool) or not isinstance(v, (int, float)) or
                    not math.isfinite(v) for v in values)):
            raise ValueError(f'{name} must contain seven finite joint angles')
        return tuple(float(v) for v in values)

    def parse_optional_joint_parameter(self, name):
        values = json.loads(self.get_parameter(name).value)
        if values == []:
            return None
        return self.parse_joint_parameter(name)

    def send_gripper(self, side, position, step):
        publisher = self.gripper_publishers[side]
        if publisher.get_subscription_count() == 0:
            self.state = 'fault'
            self.report('rejected', reason=f'No {side} gripper command subscriber')
            return False
        command = GripperCommand()
        command.action = GripperCommand.MOVE
        command.position_m = position
        publisher.publish(command)
        self.gripper_pending = (side, position, step, time.monotonic())
        self.state = 'gripper_waiting'
        self.report('gripper_sent', arm=side, step=step, position_m=position)
        return True

    def on_gripper_state(self, side, message):
        if side in getattr(self, 'parallel_gripper_pending', {}):
            sent_at = self.parallel_gripper_pending[side]
            if time.monotonic() - sent_at < .1:
                return
            if not message.valid or message.error_code or not message.enabled:
                sequence = self.start_sequence_stage
                self.parallel_gripper_pending.clear()
                self.start_sequence_stage = None
                self.state = 'fault'
                self.report('rejected', reason=f'{side} gripper invalid or fault during {sequence}')
                return
            if (message.at_target and abs(message.position_m) <= .002 and
                    abs(message.target_position_m) <= .002):
                del self.parallel_gripper_pending[side]
                is_start = self.start_sequence_stage == 'start_grippers'
                self.report('gripper_completed', arm=side,
                            step=f'{"start" if is_start else "end"}_{side}_close',
                            completion='at_target', position_m=message.position_m)
                if not self.parallel_gripper_pending:
                    if is_start:
                        self.start_sequence_stage = 'pre'
                        self.state = 'idle'
                        VisionTargets.on_arm_position(self, SimpleNamespace(data=1))
                        if self.state != 'waiting' or self.preset_name != 'pre':
                            self.start_sequence_stage = None
                    else:
                        self.start_sequence_stage = None
                        self.state = 'idle'
                        self.report('end_completed')
            return
        if self.gripper_pending is None or side != self.gripper_pending[0]:
            return
        _, target, step, sent_at = self.gripper_pending
        if time.monotonic() - sent_at < .1:
            return
        if not message.valid or message.error_code or not message.enabled:
            self.gripper_pending = None
            self.state = 'fault'
            self.start_sequence_stage = None
            if getattr(self, 'place_active', False):
                self.place_active = False
                self.place_actions.clear()
                self.place_step = None
            self.report('rejected', reason=f'{side} gripper invalid or fault at {step}')
            return
        at_target = (message.at_target and
                     abs(message.position_m - target) <= .002 and
                     abs(message.target_position_m - target) <= .002)
        held_by_current_limit = (step in ('left_grasp', 'right_grasp', 'right_direct_grasp',
                                         'left_handover_grasp',
                                         'left_occluded_grasp', 'right_occluded_grasp',
                                         'place_handover_grasp_left', 'place_handover_grasp_right') and
                                 message.target_active and message.current_limit_reached and
                                 message.holding_position and
                                 math.isfinite(message.position_m) and
                                 math.isfinite(message.target_position_m) and
                                 abs(message.position_m - message.target_position_m) <= .002)
        if not (at_target or held_by_current_limit):
            return
        self.gripper_pending = None
        self.report('gripper_completed', arm=side, step=step,
                    completion='current_limit_hold' if held_by_current_limit else 'at_target',
                    position_m=message.position_m)
        if getattr(self, 'place_step', None) in (('release', side),
                                                ('handover_grasp', side),
                                                ('handover_release', side)):
            kind = self.place_step[0]
            if kind == 'handover_grasp':
                source = 'right' if side == 'left' else 'left'
                if source not in self.workpiece_attachments:
                    self.place_active = False
                    self.state = 'fault'
                    self.report('rejected', reason='Source workpiece attachment missing for handover')
                    return
                self.attached_workpiece = (source, self.workpiece_attachments[source][0])
                try:
                    VisionTargets.capture_attachment(self, side)
                except ValueError as exc:
                    self.place_active = False
                    self.state = 'fault'
                    self.report('rejected', reason=str(exc))
                    return
            elif kind == 'handover_release':
                receiving = 'right' if side == 'left' else 'left'
                self.workpiece_faces[side] = None
                self.workpiece_faces[receiving] = 'front'
                self.workpiece_attachments.pop(side, None)
                getattr(self, 'workpiece_grasp_records', {}).pop(side, None)
            else:
                self.workpiece_faces[side] = None
                self.workpiece_attachments.pop(side, None)
                getattr(self, 'workpiece_grasp_records', {}).pop(side, None)
                if self.attached_workpiece is not None and self.attached_workpiece[0] == side:
                    self.attached_workpiece = None
                    self.workpiece_relative = None
            self.place_actions.pop(0)
            self.place_step = None
            self.state = 'next'
            self.next_at = time.monotonic() + .2
            return
        if step in ('left_a2_open', 'right_a2_open'):
            self.a2_gripper_opened = True
            self.state = 'next'
            self.next_at = time.monotonic() + .2
        elif step in ('left_occluded_grasp', 'right_occluded_grasp'):
            _, position, orientation = self.position1_goal
            position = (position[0], position[1], position[2] + getattr(self, 'a1_occluded_retreat_lift_m', .060))
            xyz, xyzw = VisionTargets.body_photo_pose(self.arm_positions)
            self.grasp_target = None
            self.post_grasp_targets = [
                (f'{side}_occluded_retreat', 'cartesian', position, orientation),
                (f'{side}_occluded_release', 'gripper', 0., None),
                (f'{side}_occluded_pre', 'joints', self.arm_positions['pre', side], None),
                ('occluded_body_photo_restore', 'body_pose', xyz, xyzw),
            ]
            self.state = 'next'
            self.next_at = time.monotonic() + .2
        elif step in ('left_a2_reset', 'right_a2_reset',
                      'left_occluded_release', 'right_occluded_release'):
            self.post_grasp_targets.pop(0)
            self.state = 'next'
            self.next_at = time.monotonic() + .2
        elif step in ('left_grasp', 'right_direct_grasp'):
            self.state = 'idle'
            response = self.attach_workpiece(None, SimpleNamespace(success=False, message=''))
            if not response.success:
                self.state = 'fault'
                self.report('rejected', reason=f'Automatic workpiece attachment failed: {response.message}')
        elif step in ('right_grasp', 'left_handover_grasp'):
            receiving = 'right' if step == 'right_grasp' else 'left'
            releasing = 'left' if receiving == 'right' else 'right'
            try:
                if receiving == 'right':
                    self.capture_right_attachment()
                else:
                    self.capture_attachment('left')
            except ValueError as exc:
                self.state = 'fault'
                self.report('rejected', reason=str(exc))
                return
            handover_joints = (self.right_handover_joints if receiving == 'right'
                               else self.left_handover_joints)
            self.post_grasp_targets = [(f'{releasing}_release', 'gripper', 0., None),
                                       (f'{receiving}_handover_retreat', 'joints', handover_joints, None)]
            self.state = 'next'
            self.next_at = time.monotonic() + .2
        elif step in ('left_release', 'right_release'):
            releasing = 'left' if step == 'left_release' else 'right'
            receiving = 'right' if releasing == 'left' else 'left'
            self.workpiece_faces[releasing] = None
            self.workpiece_faces[receiving] = 'front'
            getattr(self, 'workpiece_attachments', {}).pop(releasing, None)
            getattr(self, 'workpiece_grasp_records', {}).pop(releasing, None)
            self.report('workpiece_transfer_released', arm=receiving)
            self.post_grasp_targets.pop(0)
            self.state = 'next'
            self.next_at = time.monotonic() + .2

    def finish_post_grasp(self):
        """Finish after both home motions; retained gripper workpieces stay attached."""
        self.state = 'idle'
        completed_two_grasps = len(self.front_grasp_arms) == 2
        skipped_second = getattr(self, 'second_grasp_skipped', False)
        if completed_two_grasps or skipped_second:
            VisionTargets.update_car_position(self)
        if completed_two_grasps:
            self.report('post_grasp_completed', completed_grasps=2)
        elif skipped_second:
            self.report('post_grasp_skipped_completed', completed_grasps=1)
        else:
            self.report('rejected', reason='Final home motions finished without a completed grasp')

    def capture_attachment(self, receiving):
        releasing = 'left' if receiving == 'right' else 'right'
        source = self.current_arm_pose(releasing)
        target = self.current_arm_pose(receiving)
        if source is None or target is None:
            raise ValueError('Fresh poses from both arms are required for workpiece transfer')
        source_p = tuple(getattr(source.pose.position, axis) for axis in 'xyz')
        source_q = tuple(getattr(source.pose.orientation, axis) for axis in 'xyzw')
        target_p = tuple(getattr(target.pose.position, axis) for axis in 'xyz')
        target_q = tuple(getattr(target.pose.orientation, axis) for axis in 'xyzw')
        source_yaw, source_relative = getattr(self, 'workpiece_attachments', {}).get(
            releasing, (self.attached_workpiece[1], None))
        if source_relative is None:
            work_p, work_q = workpiece_pose_from_flange(
                source_p, source_q, self.tool_tip_offset_z_m, source_yaw)
        else:
            work_p, work_q = compose_pose(source_p, source_q, source_relative)
        if getattr(self, 'workpiece_faces', {}).get(releasing) == 'back':
            # Express the front face frame by rotating about the workpiece's local X.
            work_q = quaternion_multiply(work_q, (1., 0., 0., 0.))
        receiving_relative = relative_pose(target_p, target_q, work_p, work_q)
        measured_offset = receiving_relative[0]
        # The source estimate includes the handover gap between grippers.
        # Keep measured XY/orientation, but use the calibrated receiver depth
        # so that the gap cannot raise the subsequent placement target.
        calibrated_relative = (
            (measured_offset[0], measured_offset[1], self.tool_tip_offset_z_m),
            receiving_relative[1])
        calibrated_work_pose = compose_pose(target_p, target_q, calibrated_relative)
        receiving_tool_pose = workpiece_pose_from_flange(target_p, target_q, self.tool_tip_offset_z_m, 0.)
        receiving_tool_relative = relative_pose(*receiving_tool_pose, *calibrated_work_pose)
        self.workpiece_relative = calibrated_relative
        self.attached_workpiece = (receiving, 0.)
        if not hasattr(self, 'workpiece_attachments'):
            self.workpiece_attachments = {}
        self.workpiece_attachments[receiving] = (0., self.workpiece_relative)
        if not hasattr(self, 'workpiece_grasp_records'):
            self.workpiece_grasp_records = {}
        self.workpiece_grasp_records[receiving] = {
            'source_arm': releasing, 'transferred_workpiece_pose': (work_p, work_q),
            'grasp_flange_pose': (target_p, target_q), 'grasp_tool_pose': receiving_tool_pose,
            'measured_flange_to_workpiece': receiving_relative,
            'calibrated_workpiece_pose': calibrated_work_pose,
            'flange_to_workpiece': calibrated_relative,
            'tool_to_workpiece': receiving_tool_relative}
        self.report('workpiece_transfer_geometry', arm=receiving,
                    source_flange_position=source_p, source_flange_orientation=source_q,
                    receiving_flange_position=target_p, receiving_flange_orientation=target_q,
                    estimated_workpiece_position=work_p, estimated_workpiece_orientation=work_q,
                    measured_receiving_local_offset=measured_offset,
                    receiving_local_offset=self.workpiece_relative[0],
                    receiving_relative_orientation=self.workpiece_relative[1])
        self.publish_workpiece_pose(target)
        self.report('workpiece_transferred', arm=receiving)

    def capture_right_attachment(self):
        VisionTargets.capture_attachment(self, 'right')

    def finish_a2_push(self, side, position, orientation):
        xyz, xyzw = VisionTargets.body_photo_pose(self.arm_positions)
        self.grasp_target = None
        self.post_grasp_targets = [
            (f'{side}_a2_pre', 'joints', self.arm_positions['pre', side], None),
            (f'{side}_a2_reset', 'gripper', getattr(self,
                'a3_reset_opening_m' if getattr(self, 'a3_grasp', False) else 'a2_reset_opening_m', 0.), None),
            ('a2_body_photo_restore', 'body_pose', xyz, xyzw),
        ]
        self.state = 'next'
        self.next_at = time.monotonic() + .2

    def send_post_grasp_next(self):
        step, mode, target, orientation = self.post_grasp_targets[0]
        if len(self.post_grasp_targets) >= 2:
            pair = self.post_grasp_targets[:2]
            names = [item[0] for item in pair]
            sides = [name.split('_', 1)[0] for name in names]
            if (set(sides) == {'left', 'right'} and
                    all(item[1] == 'joints' for item in pair) and
                    all(name.endswith(('_grasp_pre', '_return_pre', '_home')) for name in names)):
                if self.dual_joint_publisher.get_subscription_count() == 0:
                    self.post_grasp_targets.clear()
                    self.state = 'idle'
                    self.report('rejected', reason='No dual-arm control subscriber for post-grasp')
                    return False
                targets = {side: item[2] for side, item in zip(sides, pair)}
                message = JointState()
                message.header.stamp = self.get_clock().now().to_msg()
                message.name = [f'{side}_joint_{index}'
                                for side in ('left', 'right') for index in range(1, 8)]
                message.position = list(targets['left']) + list(targets['right'])
                self.waiting_task_id = None
                self.saw_motion = False
                self.sent_at = time.monotonic()
                self.post_grasp_dual_pending = True
                self.state = 'waiting'
                self.dual_joint_publisher.publish(message)
                self.report('post_grasp_sent', arm='both', steps=names,
                            motion_mode='dual_joints', joints_rad=list(message.position))
                return True
        side = 'right' if step.startswith('right_') else 'left'
        if mode == 'gripper':
            return self.send_gripper(side, target, step)
        if step in ('right_approach', 'left_approach'):
            approach_side = step.split('_')[0]
            flange = self.current_arm_pose(approach_side)
            if flange is None:
                self.state = 'fault'
                self.report('rejected', reason=f'No fresh {approach_side} flange pose for handover approach')
                return False
            direction = 1 if approach_side == 'right' else -1
            offset = (self.handover_y_offset_m if approach_side == 'right'
                      else self.left_handover_y_offset_m)
            target = (flange.pose.position.x, flange.pose.position.y + direction * offset,
                      flange.pose.position.z)
            orientation = tuple(getattr(flange.pose.orientation, axis) for axis in 'xyzw')
        if step == 'body_j4_clearance':
            joints = self.current_body_joints()
            if joints is None:
                self.post_grasp_targets.clear()
                self.state = 'fault'
                self.report('rejected', reason='No fresh body joint feedback for J4 clearance')
                return False
            target = list(joints)
            target[3] += getattr(self, 'a1_body_j4_clearance_rad', .25)
        publisher = (self.body_joint_publisher if mode == 'body_joints' else
                     self.body_pose_publisher if mode == 'body_pose' else
                     self.body_pose_ptp_publisher if mode == 'body_pose_ptp' else
                     self.joint_publishers[side] if mode == 'joints' else
                     self.ptp_publishers[side] if mode == 'ptp' else
                     self.target_publishers[side])
        if (getattr(self, 'outside_elbow_grasp', False) and mode == 'cartesian'
                and step in ('retreat', 'left_retreat', 'right_retreat',
                             'left_occluded_retreat', 'right_occluded_retreat')):
            publisher = self.elbow_target_publishers[side]
        if publisher.get_subscription_count() == 0:
            self.post_grasp_targets.clear()
            self.state = 'idle'
            self.report('rejected', reason=f'No control subscriber for post-grasp {step}')
            return False
        if mode in ('joints', 'body_joints'):
            message = JointState()
            message.header.stamp = self.get_clock().now().to_msg()
            message.name = ([f'body_joint_{index}' for index in range(1, 7)]
                            if mode == 'body_joints' else
                            [f'{side}_joint_{index}' for index in range(1, 8)])
            message.position = list(target)
        else:
            message = PoseStamped()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = 'body_base'
            message.pose.position.x, message.pose.position.y, message.pose.position.z = target
            (message.pose.orientation.x, message.pose.orientation.y,
             message.pose.orientation.z, message.pose.orientation.w) = orientation
        self.waiting_task_id = None
        self.saw_motion = False
        self.sent_at = time.monotonic()
        self.state = 'waiting'
        if (getattr(self, 'outside_elbow_grasp', False) and mode == 'cartesian'
                and step in ('retreat', 'left_retreat', 'right_retreat',
                             'left_occluded_retreat', 'right_occluded_retreat')):
            message = VisionTargets.elbow_message(self, message)
        publisher.publish(message)
        details = {'arm': 'body' if mode in ('body_joints', 'body_pose', 'body_pose_ptp') else side,
                   'step': step, 'motion_mode': mode}
        if mode in ('joints', 'body_joints'):
            details['joints_rad'] = list(target)
        else:
            details.update(flange_position=target, flange_orientation=orientation)
        self.report('post_grasp_sent', **details)
        return True

    def detach_workpiece(self, _request, response):
        """Operator confirms the workpiece has been released."""
        if self.attached_workpiece is None:
            response.success, response.message = False, 'No workpiece is attached'
        elif self.post_grasp_targets:
            response.success, response.message = False, 'Post-grasp motion is still active'
        elif self.state != 'idle':
            response.success, response.message = False, 'Scene is busy or faulted'
        else:
            side, _ = self.attached_workpiece
            self.attached_workpiece = None
            self.workpiece_faces = {'left': None, 'right': None}
            self.workpiece_relative = None
            getattr(self, 'workpiece_attachments', {}).clear()
            getattr(self, 'workpiece_grasp_records', {}).clear()
            self.grasp_workpiece_pose = None
            self.grasp_target = None
            self.front_grasp_arms.clear()
            self.back_first_arm = None
            self.back_empty_place_pending = False
            self.back_second_payload = None
            self.back_second_skip = False
            self.back_second_y = None
            self.second_grasp_skipped = False
            response.success, response.message = True, f'{side} workpiece detached'
            self.report('workpiece_detached', arm=side)
        return response

    def on_joint_states(self, message):
        self.arm_joints = message

    def on_body_joint_states(self, message):
        self.body_joints = message

    def current_arm_joints(self, side):
        message = self.arm_joints
        if message is None:
            return None
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        age = self.get_clock().now().nanoseconds - stamp
        if age < 0 or age > self.max_arm_pose_age_ns:
            return None
        expected = [f'{side}_joint_{index}' for index in range(1, 8)]
        values = dict(zip(message.name, message.position))
        if len(message.name) != len(message.position) or not all(name in values for name in expected):
            return None
        joints = tuple(float(values[name]) for name in expected)
        return joints if all(math.isfinite(value) for value in joints) else None

    def current_body_joints(self):
        message = self.body_joints
        if message is None:
            return None
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        age = self.get_clock().now().nanoseconds - stamp
        if age < 0 or age > self.max_arm_pose_age_ns:
            return None
        expected = [f'body_joint_{index}' for index in range(1, 7)]
        values = dict(zip(message.name, message.position))
        if len(message.name) != len(message.position) or not all(name in values for name in expected):
            return None
        joints = tuple(float(values[name]) for name in expected)
        return joints if all(math.isfinite(value) for value in joints) else None

    def current_arm_pose(self, side):
        pose = self.arm_poses.get(side)
        if pose is None:
            return None
        stamp = pose.header.stamp.sec * 10**9 + pose.header.stamp.nanosec
        age = self.get_clock().now().nanoseconds - stamp
        if age < 0 or age > self.max_arm_pose_age_ns:
            return None
        return pose

    def current_arm_orientation(self, side):
        pose = self.current_arm_pose(side)
        if pose is None:
            return None
        q = pose.pose.orientation
        return q.x, q.y, q.z, q.w

    def on_body_move(self, message):
        shifts = {1: .10, -1: -.05}
        if message.data not in (*shifts, 2):
            self.report('rejected', reason='body_move accepts 1 (Z +0.10 m), -1 (Z -0.05 m), or 2 (J4 +0.15 rad)')
            return
        with self.queue_lock:
            if (self.dry_run or self.state != 'idle' or self.queue is not None or self.restore_mode
                    or self.preset_name is not None or getattr(self, 'place_active', False)
                    or getattr(self, 'start_sequence_stage', None) is not None
                    or self.control_state in ('running', 'recovering', 'resuming')):
                self.report('rejected', reason='body_move requires idle scene and control')
                return
            if message.data == 2:
                joints = self.current_body_joints()
                if joints is None:
                    self.report('rejected', reason='Fresh body joint feedback required for body_move J4')
                    return
                if self.body_joint_publisher.get_subscription_count() == 0:
                    self.report('rejected', reason='No body joint control subscriber for body_move J4')
                    return
                target = JointState()
                target.header.stamp = self.get_clock().now().to_msg()
                target.name = [f'body_joint_{index}' for index in range(1, 7)]
                target.position = list(joints)
                target.position[3] += .15
                self.waiting_task_id = None
                self.saw_motion = False
                self.sent_at = time.monotonic()
                self.body_move_pending = True
                self.state = 'waiting'
                self.body_joint_publisher.publish(target)
                self.report('body_move_sent', joint='J4', delta_rad=.15,
                            joints_rad=list(target.position))
                return
            feedback = self.body_pose_feedback
            if feedback is None or not 0. <= time.monotonic() - feedback[1] <= .5:
                self.report('rejected', reason='Fresh body pose feedback required for body_move')
                return
            current = feedback[0]
            xyz = tuple(getattr(current.pose.position, axis) for axis in 'xyz')
            q = tuple(getattr(current.pose.orientation, axis) for axis in 'xyzw')
            if (current.header.frame_id != 'body_base' or
                    not all(math.isfinite(v) for v in (*xyz, *q)) or
                    abs(sum(v*v for v in q) - 1.) > 1e-3):
                self.report('rejected', reason='Invalid body pose feedback for body_move')
                return
            if self.body_pose_publisher.get_subscription_count() == 0:
                self.report('rejected', reason='No body pose control subscriber for body_move')
                return
            target = copy.deepcopy(current)
            target.header.stamp = self.get_clock().now().to_msg()
            target.pose.position.z += shifts[message.data]
            self.waiting_task_id = None
            self.saw_motion = False
            self.sent_at = time.monotonic()
            self.body_move_pending = True
            self.state = 'waiting'
            self.body_pose_publisher.publish(target)
            self.report('body_move_sent', shift_z_m=shifts[message.data],
                        position_m=[target.pose.position.x, target.pose.position.y,
                                    target.pose.position.z])

    def on_arm_position(self, message):
        """Move both arms to a joint preset in one synchronized driver action."""
        position = self.arm_positions.get(message.data)
        if position is None:
            self.report('rejected', reason=f'Unknown arm position ID: {message.data}')
            return
        with self.queue_lock:
            if getattr(self, 'attached_workpiece', None) is not None:
                self.report('rejected', reason='Workpiece remains attached; detach it before arm_position')
                return
            if self.dry_run or self.state != 'idle' or self.queue is not None or self.restore_mode:
                self.report('rejected', reason='Scene is in dry_run or has an active/queued target')
                return
            if self.control_state in ('running', 'recovering'):
                self.report('rejected', reason='Arm control is busy')
                return
            pose_kind = next((kind for kind in ('body_pose', 'body_pose_ptp')
                              if (position, kind) in self.arm_positions), None)
            if pose_kind is not None:
                publisher = (self.body_pose_publisher if (position == 'body_photo' or pose_kind == 'body_pose')
                             else self.body_pose_ptp_publisher)
                if publisher.get_subscription_count() == 0:
                    self.report('rejected', reason='No body pose control subscriber')
                    return
                if message.data == 2 and position == 'body_photo':
                    joints = self.current_body_joints()
                    if joints is None:
                        self.report('rejected', reason='Fresh body joint feedback required for body_photo')
                        return
                    if abs(joints[5]) > .01:
                        if self.body_joint_publisher.get_subscription_count() == 0:
                            self.report('rejected', reason='No body joint control subscriber')
                            return
                        self.preset_name = position
                        self.preset_targets = []
                        self.preset_body_j4_pending = True
                        target = JointState()
                        target.header.stamp = self.get_clock().now().to_msg()
                        target.name = [f'body_joint_{index}' for index in range(1, 7)]
                        target.position = list(joints)
                        target.position[3] += .15
                        self.waiting_task_id = None
                        self.saw_motion = False
                        self.sent_at = time.monotonic()
                        self.state = 'waiting'
                        self.body_joint_publisher.publish(target)
                        self.report('arm_position_j4_sent', position=position,
                                    joints_rad=list(target.position))
                        return
                self.preset_name = position
                self.preset_targets = []
                VisionTargets.send_body_pose_preset(self)
                return
            if (position, 'body_joints') in self.arm_positions:
                if self.body_joint_publisher.get_subscription_count() == 0:
                    self.report('rejected', reason='No body joint control subscriber')
                    return
                self.preset_name = position
                self.preset_targets = []
                target = JointState()
                target.header.stamp = self.get_clock().now().to_msg()
                target.name = [f'body_joint_{index}' for index in range(1, 7)]
                target.position = list(self.arm_positions[position, 'body_joints'])
                self.waiting_task_id = None
                self.saw_motion = False
                self.sent_at = time.monotonic()
                self.state = 'waiting'
                self.body_joint_publisher.publish(target)
                self.report('arm_position_sent', arm='body', position=position,
                            joints_rad=list(target.position))
                return
            sides = [side for side in ('left', 'right')
                     if (position, side) in self.arm_positions]
            if len(sides) == 2:
                if self.dual_joint_publisher.get_subscription_count() == 0:
                    self.report('rejected', reason='No dual-arm joint control subscriber')
                    return
            elif self.joint_publishers[sides[0]].get_subscription_count() == 0:
                self.report('rejected', reason=f'No {sides[0]} joint control subscriber')
                return
            self.preset_name = position
            self.preset_targets = sides
            self.send_preset_next()

    def on_start(self, message):
        VisionTargets.handle_start(self, message)

    def handle_start(self, message, station_verified=False):
        """Run the requested start or end sequence with completion feedback."""
        if message.data == 'place':
            VisionTargets.start_place(self)
            return
        if message.data not in ('start', 'grasp', 'end'):
            self.report('rejected', reason='Expected /scene/start data: start, grasp, end or place')
            return
        if self.start_sequence_stage is not None:
            self.report('rejected', reason='Start sequence is already active')
            return
        if (getattr(self, 'dry_run', False) or self.state != 'idle' or self.preset_name is not None or
                getattr(self, 'queue', None) is not None or getattr(self, 'restore_mode', False) or
                getattr(self, 'control_state', None) in ('running', 'recovering', 'resuming') or
                getattr(self, 'attached_workpiece', None) is not None or
                any(face in ('front', 'back') for face in getattr(self, 'workpiece_faces', {}).values())):
            self.report('rejected', reason='Scene is busy; start requires idle state')
            return
        if message.data == 'start':
            self.auto_cycle_active = True
            self.car_place_requested = False
            self.car_grasp_entry_pending = True
            self.grasp_entry_arrived = False
            self.grasp_photo_ready = False
            self.car_position_target = None
            self.car_navigation.start('S6')
            self.state = 'car_wait'
            self.report('start_navigation_started', station='S6',
                        request_id=self.car_navigation.request_id, arm_safe=True)
            return
        if (message.data == 'grasp' and not station_verified
                and getattr(self, 'grasp_require_s6_ready', True)):
            self.grasp_photo_ready = False
            self.grasp_station_future = self.car_navigation.executor.submit(
                self.car_navigation.client.call, '/ready', None)
            self.state = 'grasp_station_check'
            self.report('grasp_station_check_started', station='S6')
            return
        if any(self.gripper_publishers[side].get_subscription_count() == 0
               for side in ('left', 'right')):
            self.report('rejected', reason='Both gripper command subscribers are required')
            return
        if message.data == 'end':
            self.auto_cycle_active = False
            body_home_id = VisionTargets.arm_position_id(self.arm_positions, 'body_home')
            home_id = VisionTargets.arm_position_id(self.arm_positions, 'home')
            if (body_home_id is None or
                    ('body_home', 'body_joints') not in self.arm_positions or
                    home_id is None or
                    any(('home', side) not in self.arm_positions
                        for side in ('left', 'right')) or
                    self.body_joint_publisher.get_subscription_count() == 0 or
                    self.dual_joint_publisher.get_subscription_count() == 0):
                self.report('rejected', reason='End requires body_home, both home arms and control subscribers')
                return
            self.start_sequence_stage = 'end_body'
            self.report('end_started')
            VisionTargets.on_arm_position(self, SimpleNamespace(data=body_home_id))
            if self.state != 'waiting' or self.preset_name != 'body_home':
                self.start_sequence_stage = None
            return
        self.car_position_target = None
        self.grasp_entry_arrived = False
        # Placement releases attachments, but the previous round's grasp history
        # must also be cleared before counting the next pair of workpieces.
        self.front_grasp_arms = []
        self.second_grasp_skipped = False
        self.back_first_arm = None
        self.back_empty_place_pending = False
        self.back_second_payload = None
        self.back_second_skip = False
        self.back_second_y = None
        self.grasp_flow = 'A1'
        self.a2_gripper_opened = False
        self.a2_wait_state = 'idle'
        self.start_sequence_stage = 'start_grippers'
        self.grasp_photo_ready = False
        self.report('start_started')
        self.send_parallel_grippers('start')

    def poll_grasp_station(self):
        future = self.grasp_station_future
        if not future.done():
            return
        self.grasp_station_future = None
        self.state = 'idle'
        try:
            value = future.result()
            station = value.get('currentStation')
            if value.get('ready') is not True or not isinstance(station, str) or station.casefold() != 's6':
                self.report('rejected', reason='Grasp requires car ready at S6',
                            current_station=station, car_reason=value.get('reason', ''))
                return
        except (OSError, ValueError, TypeError, AttributeError) as exc:
            self.report('rejected', reason=f'Could not verify car at S6: {exc}')
            return
        self.report('grasp_station_verified', station=station)
        VisionTargets.handle_start(self, SimpleNamespace(data='grasp'), station_verified=True)

    def request_grasp_photo(self):
        result = self.mqtt.publish(self.place_photo_request_topic, 'grasp', qos=0, retain=False)
        if result.rc != 0:
            self.grasp_photo_ready = False
            self.state = 'fault'
            self.report('rejected', reason=f'Could not publish grasp photo request: MQTT error {result.rc}')
            return False
        self.grasp_photo_ready = True
        return True

    def notify_ignored_target(self):
        result = self.mqtt.publish(self.place_photo_request_topic, 'no', qos=0, retain=False)
        if result.rc != 0:
            self.grasp_photo_ready = False
            self.state = 'fault'
            self.report('rejected', reason=f'Could not publish ignored-target no: MQTT error {result.rc}')
            return False
        return True

    def update_car_position(self):
        faces = self.workpiece_faces
        side = next((arm for arm in ('left', 'right') if faces[arm] == 'front'), None)
        if side is None:
            source = next((arm for arm in ('left', 'right') if faces[arm] == 'back'), None)
            if source is not None:
                receiver = 'right' if source == 'left' else 'left'
                if faces[receiver] is None:
                    side = receiver
        self.car_position_target = (car_position(self.place_slot, side)
                                    if side is not None and self.place_slot <= 8 else None)
        if self.car_position_target is not None:
            station = f'S{self.car_position_target}'
            self.car_navigation.start(station)
            self.state = 'parking_wait' if getattr(self, 'place_active', False) else 'car_wait'
            self.report('car_navigation_started', station=station,
                        request_id=self.car_navigation.request_id, arm_safe=True)

    def retry_car_navigation(self, _request, response):
        if (self.state != 'car_failed' or self.dry_run or
                self.control_state in ('running', 'recovering', 'resuming')):
            response.success, response.message = False, 'Car retry requires failed navigation and stationary control'
            return response
        self.car_navigation.retry()
        self.state = 'parking_wait' if getattr(self, 'place_active', False) else 'car_wait'
        self.workflow_state = ('running' if (getattr(self, 'place_active', False) or
                                              getattr(self, 'car_grasp_entry_pending', False)) else 'scrap_success')
        self.status_reason = None
        self.report('car_navigation_retry', request_id=self.car_navigation.request_id)
        response.success, response.message = True, 'Car navigation retry scheduled; arms remain waiting for arrived'
        return response

    def poll_car_navigation(self):
        self.car_navigation.tick()
        for event, request_id, detail in self.car_navigation.events:
            self.report('car_http_' + event, request_id=request_id, detail=detail)
        self.car_navigation.events.clear()
        if self.car_navigation.state == 'failed':
            self.state = 'car_failed'
            self.report('rejected', reason='Car navigation failed: ' + self.car_navigation.reason)
        elif self.car_navigation.state == 'arrived':
            self.report('car_arrived', station=self.car_navigation.station,
                        request_id=self.car_navigation.request_id, error=self.car_navigation.error)
            if self.state == 'parking_wait':
                self.place_actions.pop(0)
                self.state = 'next'
                self.next_at = time.monotonic() + .2
            else:
                self.state = 'idle'
                if getattr(self, 'car_grasp_entry_pending', False):
                    self.car_grasp_entry_pending = False
                    self.grasp_entry_arrived = True
                    self.report('auto_grasp_requested', station='S6')
                    VisionTargets.handle_start(self, SimpleNamespace(data='grasp'))
                    return
                if (getattr(self, 'car_place_requested', False) or
                        getattr(self, 'auto_cycle_active', False)):
                    self.car_place_requested = False
                    VisionTargets.start_place(self)

    def start_place(self):
        if self.state == 'car_wait':
            if getattr(self, 'car_grasp_entry_pending', False):
                self.report('rejected', reason='Traveling to S6; grasp starts automatically after arrival')
                return
            self.car_place_requested = True
            self.report('place_waiting_for_car_arrival')
            return
        if (self.dry_run or self.state != 'idle' or self.queue is not None or
                self.preset_name is not None or self.restore_mode or
                self.control_state in ('running', 'recovering') or
                self.place_step is not None):
            self.report('rejected', reason='Place requires idle scene and control')
            return
        required = (('body_place_photo', 'body_pose_ptp'),
                    ('body_home', 'body_joints'),
                    ('workpiece_place_left', 'left'),
                    ('workpiece_place_right', 'right'),
                    ('row1_body_place_left', 'body_pose_ptp'),
                    ('row1_body_place_right', 'body_pose_ptp'),
                    ('row2_body_place_left', 'body_pose_ptp'),
                    ('row2_body_place_right', 'body_pose_ptp'),
                    ('home', 'left'), ('home', 'right'),
                    ('pre', 'left'), ('pre', 'right'))
        if any(key not in self.arm_positions for key in required):
            self.report('rejected', reason='Place presets are incomplete')
            return
        if not any(face in ('front', 'back') for face in self.workpiece_faces.values()):
            self.report('rejected', reason='No tracked workpiece to place')
            return
        if any(face in ('front', 'back') and side not in self.workpiece_attachments
               for side, face in self.workpiece_faces.items()):
            self.report('rejected', reason='Tracked workpiece pose is missing for placement')
            return
        self.place_actions = []
        self.place_target = None
        self.place_payload = None
        self.place_active = True
        self.place_items_completed = 0
        self.place_after_handover = False
        self.report('place_started')
        try:
            VisionTargets.plan_next_place(self)
        except ValueError as exc:
            self.place_actions.clear()
            self.place_active = False
            self.state = 'fault'
            self.report('rejected', reason=str(exc))

    def plan_next_place(self):
        if self.place_slot > 8:
            if any(face in ('front', 'back') for face in self.workpiece_faces.values()):
                raise ValueError('All eight place slots used while a workpiece remains')
            VisionTargets.update_car_position(self)
            self.place_mode = 'final'
            self.place_actions = [('body_joints', 'body_home'), ('dual_home', 'home')]
        else:
            faces = self.workpiece_faces
            side = next((side for side in ('left', 'right') if faces[side] == 'front'), None)
            if side is not None:
                self.place_mode = 'placement'
                self.place_side = side
                self.place_target = None
                if getattr(self, 'place_after_handover', False):
                    self.place_actions = [('parking', side), ('body_pose', 'body_place_photo')]
                elif getattr(self, 'place_items_completed', 0) > 0:
                    self.place_actions = [('body_pose', 'body_place_photo'), ('parking', side)]
                else:
                    self.place_actions = [('parking', side), ('body_pose', 'body_place_photo')]
                self.place_after_handover = False
            else:
                source = next((arm for arm in ('left', 'right') if faces[arm] == 'back'), None)
                if source is None:
                    VisionTargets.update_car_position(self)
                    self.place_mode = 'final'
                    self.place_actions = [('body_joints', 'body_home'), ('dual_home', 'home')]
                else:
                    receiving = 'right' if source == 'left' else 'left'
                    if faces[receiving] is not None:
                        raise ValueError('Cannot hand over a back workpiece: receiving arm is occupied')
                    self.place_mode = 'handover'
                    self.place_side = source
                    self.place_actions = [
                        ('body_joints', 'body_home'),
                        ('handover_source', source), ('handover_receiver', receiving),
                        ('handover_approach', receiving), ('handover_grasp', receiving),
                        ('handover_release', source), ('handover_retreat', receiving),
                        ('dual_pre', 'pre')]
        VisionTargets.send_place_next(self)

    def send_place_next(self):
        if not self.place_actions:
            if self.place_mode == 'placement' and self.place_target is None:
                self.state = 'place_mqtt_wait'
                result = self.mqtt.publish(self.place_photo_request_topic, 'place', qos=0, retain=False)
                if result.rc != mqtt.MQTT_ERR_SUCCESS:
                    raise ValueError(f'Could not publish place photo request: MQTT error {result.rc}')
                self.report('place_waiting_for_mqtt')
            elif self.place_mode == 'placement':
                self.place_items_completed = getattr(self, 'place_items_completed', 0) + 1
                self.place_slot += 1
                self.place_target = None
                VisionTargets.plan_next_place(self)
            elif self.place_mode == 'handover':
                self.place_after_handover = True
                VisionTargets.plan_next_place(self)
            else:
                self.place_step = None
                self.place_active = False
                self.state = 'idle'
                self.report('place_completed')
                if getattr(self, 'auto_cycle_active', False):
                    if self.place_slot > 8:
                        self.auto_cycle_active = False
                        self.report('auto_cycle_capacity_reached', next_slot=self.place_slot)
                    else:
                        self.report('auto_cycle_return_to_grasp')
                        VisionTargets.handle_start(self, SimpleNamespace(data='start'))
            return
        kind, detail = self.place_actions[0]
        if kind == 'parking':
            self.place_payload = None
            self.state = 'parking_wait'
            VisionTargets.update_car_position(self)
            self.report('place_car_station_sent', slot=self.place_slot, arm=detail,
                        station=f'S{self.car_position_target}')
            self.report('place_waiting_for_parking', slot=self.place_slot, arm=detail)
            return
        if kind in ('release', 'handover_release', 'handover_grasp'):
            target = getattr(self, 'a1_grasp_opening_m', .027) if kind == 'handover_grasp' else 0.
            if self.gripper_publishers[detail].get_subscription_count() == 0:
                raise ValueError(f'No {detail} gripper subscriber for {kind}')
            self.send_gripper(detail, target, f'place_{kind}_{detail}')
            self.place_step = (kind, detail)
            return
        if kind == 'body_pose':
            publisher = self.body_pose_ptp_publisher
            xyz, q = self.arm_positions[detail, 'body_pose_ptp']
        elif kind == 'body_joints':
            publisher = self.body_joint_publisher
        elif kind in ('dual_home', 'dual_pre'):
            publisher = self.dual_joint_publisher
        elif kind in ('arm_preset', 'pre', 'handover_source',
                      'handover_receiver', 'handover_retreat'):
            publisher = self.joint_publishers[detail]
        elif kind == 'orientation':
            publisher = self.ptp_publishers[detail]
            flange = self.current_arm_pose(detail)
            if flange is None:
                raise ValueError(f'Fresh {detail} flange pose required for placement rotation')
            flange_q = tuple(getattr(flange.pose.orientation, axis) for axis in 'xyzw')
            yaw, relative = self.workpiece_attachments[detail]
            if relative is None:
                current_q = workpiece_pose_from_flange(
                    tuple(getattr(flange.pose.position, axis) for axis in 'xyz'),
                    flange_q, self.tool_tip_offset_z_m, yaw)[1]
                inverse_flange = tuple(-v for v in flange_q[:3]) + (flange_q[3],)
                relative_q = quaternion_multiply(inverse_flange, current_q)
                offset = (0., 0., self.tool_tip_offset_z_m)
            else:
                offset, relative_q = relative
            inverse_relative = tuple(-v for v in relative_q[:3]) + (relative_q[3],)
            q = quaternion_multiply(self.place_target[1], inverse_relative)
            # Keep the workpiece origin fixed at the rotation endpoint.
            current_offset = rotate_vector(flange_q, offset)
            target_offset = rotate_vector(q, offset)
            xyz = tuple(getattr(flange.pose.position, axis) + old - new
                        for axis, old, new in zip('xyz', current_offset, target_offset))
        elif kind in ('approach', 'lower', 'retreat', 'handover_approach'):
            publisher = self.target_publishers[detail]
            flange = self.current_arm_pose(detail)
            if flange is None:
                raise ValueError(f'Fresh {detail} flange pose required for placement')
            q = tuple(getattr(flange.pose.orientation, axis) for axis in 'xyzw')
            if kind == 'handover_approach':
                distance = (self.handover_y_offset_m if detail == 'right'
                            else -self.left_handover_y_offset_m)
                xyz = (flange.pose.position.x, flange.pose.position.y + distance,
                       flange.pose.position.z)
            elif kind == 'retreat':
                xyz, q = self.place_approach_pose
            else:
                relative = self.workpiece_attachments[detail][1]
                xyz = flange_place_target(self.place_target[0], q,
                                          self.tool_tip_offset_z_m,
                                          .05 if kind == 'approach' else 0.,
                                          relative_offset=relative[0] if relative is not None else None)
                if kind == 'approach':
                    self.place_approach_pose = (xyz, q)
        else:
            raise ValueError(f'Unknown place step: {kind}')
        if publisher.get_subscription_count() == 0:
            raise ValueError(f'No control subscriber for place {kind}: {detail}')
        if kind in ('body_pose', 'orientation', 'approach', 'lower', 'retreat', 'handover_approach'):
            command = PoseStamped()
            command.header.stamp = self.get_clock().now().to_msg()
            command.header.frame_id = 'body_base'
            command.pose.position.x, command.pose.position.y, command.pose.position.z = xyz
            (command.pose.orientation.x, command.pose.orientation.y,
             command.pose.orientation.z, command.pose.orientation.w) = q
        else:
            command = JointState()
            command.header.stamp = self.get_clock().now().to_msg()
            if kind == 'body_joints':
                command.name = [f'body_joint_{i}' for i in range(1, 7)]
                command.position = list(self.arm_positions['body_home', 'body_joints'])
            elif kind in ('dual_home', 'dual_pre'):
                command.name = [f'{side}_joint_{i}' for side in ('left', 'right') for i in range(1, 8)]
                preset = 'pre' if kind == 'dual_pre' else 'home'
                command.position = [*self.arm_positions[preset, 'left'],
                                    *self.arm_positions[preset, 'right']]
            elif kind == 'arm_preset':
                command.name = [f'{detail}_joint_{i}' for i in range(1, 8)]
                command.position = list(self.arm_positions[f'workpiece_place_{detail}', detail])
            elif kind == 'pre':
                command.name = [f'{detail}_joint_{i}' for i in range(1, 8)]
                command.position = list(self.arm_positions['pre', detail])
            elif kind in ('handover_source', 'handover_receiver', 'handover_retreat'):
                command.name = [f'{detail}_joint_{i}' for i in range(1, 8)]
                joints = (self.left_post_grasp_joints if detail == 'left' else self.right_post_grasp_joints) if kind == 'handover_source' else (
                    self.left_handover_joints if detail == 'left' else self.right_handover_joints)
                if joints is None:
                    raise ValueError(f'No {detail} handover joints configured')
                command.position = list(joints)
        self.place_step = (kind, detail)
        self.waiting_task_id = None
        self.saw_motion = False
        self.sent_at = time.monotonic()
        self.state = 'waiting'
        publisher.publish(command)
        if kind in ('orientation', 'approach', 'lower'):
            offset = self.workpiece_attachments[detail][1]
            local_offset = offset[0] if offset is not None else (0., 0., self.tool_tip_offset_z_m)
            rotated_offset = rotate_vector(q, local_offset)
            estimated_workpiece = tuple(a + b for a, b in zip(xyz, rotated_offset))
            self.report('place_geometry', slot=getattr(self, 'place_slot', None),
                        step=kind, arm=detail, frame_id='body_base',
                        visual_workpiece_position=self.place_target[0],
                        visual_workpiece_orientation=self.place_target[1],
                        local_attachment_offset=local_offset,
                        rotated_attachment_offset=rotated_offset,
                        flange_target_position=xyz, flange_target_orientation=q,
                        estimated_workpiece_target_position=estimated_workpiece)
        self.report('place_step_sent', step=kind, arm=detail)

    def prepare_place_targets(self, payload):
        target = parse_place_target(payload)
        side = self.place_side
        offset = tuple(getattr(self, f'place_{side}_offset_{axis}_m', 0.) for axis in 'xyz')
        adjusted = tuple(value + delta for value, delta in zip(target[0], offset))
        self.place_target = (adjusted, target[1])
        row = f"{'row1' if self.place_slot <= 4 else 'row2'}_body_place_{side}"
        self.place_actions = [('body_pose', row), ('arm_preset', side),
                              ('orientation', side), ('approach', side), ('lower', side),
                              ('release', side), ('retreat', side), ('pre', side)]
        self.report('place_target_received', slot=self.place_slot, arm=side, row=row,
                    frame_id='body_base', workpiece_position=adjusted,
                    raw_workpiece_position=target[0], position_offset_m=offset,
                    workpiece_orientation=target[1])

    def send_parallel_grippers(self, sequence):
        if any(self.gripper_publishers[side].get_subscription_count() == 0
               for side in ('left', 'right')):
            self.start_sequence_stage = None
            self.state = 'fault'
            self.report('rejected', reason=f'Both gripper command subscribers are required at {sequence}')
            return
        sent_at = time.monotonic()
        self.parallel_gripper_pending = {side: sent_at for side in ('left', 'right')}
        self.state = 'parallel_gripper_waiting'
        for side in ('left', 'right'):
            command = GripperCommand()
            command.action = GripperCommand.MOVE
            command.position_m = 0.
            self.gripper_publishers[side].publish(command)
            self.report('gripper_sent', arm=side, step=f'{sequence}_{side}_close', position_m=0.)

    def send_body_pose_preset(self):
        position = self.preset_name
        pose_kind = next(kind for kind in ('body_pose', 'body_pose_ptp')
                         if (position, kind) in self.arm_positions)
        publisher = (self.body_pose_publisher if (position == 'body_photo' or pose_kind == 'body_pose')
                     else self.body_pose_ptp_publisher)
        xyz, xyzw = self.arm_positions[position, pose_kind]
        target = PoseStamped()
        target.header.stamp = self.get_clock().now().to_msg()
        target.header.frame_id = 'body_base'
        target.pose.position.x, target.pose.position.y, target.pose.position.z = xyz
        (target.pose.orientation.x, target.pose.orientation.y,
         target.pose.orientation.z, target.pose.orientation.w) = xyzw
        self.waiting_task_id = None
        self.saw_motion = False
        self.sent_at = time.monotonic()
        self.state = 'waiting'
        publisher.publish(target)
        self.report('arm_position_sent', arm='body', position=position,
                    position_m=list(xyz), orientation_xyzw=list(xyzw))

    def send_preset_next(self):
        if self.preset_targets == ['left', 'right']:
            message = JointState()
            message.header.stamp = self.get_clock().now().to_msg()
            message.name = [f'{side}_joint_{index}'
                            for side in ('left', 'right') for index in range(1, 8)]
            message.position = list(self.arm_positions[self.preset_name, 'left']) + list(
                self.arm_positions[self.preset_name, 'right'])
            self.waiting_task_id = None
            self.saw_motion = False
            self.sent_at = time.monotonic()
            self.state = 'waiting'
            self.dual_joint_publisher.publish(message)
            self.report('arm_position_sent', arm='both', position=self.preset_name,
                        joints_rad=list(message.position))
            return
        side = self.preset_targets[0]
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = [f'{side}_joint_{index}' for index in range(1, 8)]
        message.position = list(self.arm_positions[self.preset_name, side])
        self.waiting_task_id = None
        self.saw_motion = False
        self.sent_at = time.monotonic()
        self.state = 'waiting'
        self.joint_publishers[side].publish(message)
        self.report('arm_position_sent', arm=side, position=self.preset_name,
                    joints_rad=list(message.position))

    def restore_tool_z(self, _request, response):
        """Attempt to undo the last successful local Z turn at the measured flange position."""
        try:
            if self.dry_run:
                raise ValueError('dry_run is enabled')
            with self.queue_lock:
                if self.state != 'idle' or self.queue is not None:
                    raise ValueError('Scene has an active or queued target')
                if self.control_state in ('running', 'recovering'):
                    raise ValueError('Arm control is busy')
                angle_path = (self.tool_z_angle_file if self.tool_z_angle_file.exists()
                              else self.last_rotation_file)
                record = json.loads(angle_path.read_text(encoding='utf-8'))
                if record.get('restored_tool_z'):
                    raise ValueError('The saved tool Z turn was already undone')
                if record.get('restore_uncertain'):
                    raise ValueError('Previous restore stopped during motion; verify joints before retrying')
                side = record['arm']
                if side not in self.target_publishers or record['frame_id'] != 'body_base':
                    raise ValueError('Invalid saved arm or frame')
                angle = float(record['tool_z_rotation_deg'])
                if not math.isfinite(angle) or abs(angle) < 1e-6:
                    raise ValueError('Last completed target has no tool Z turn to undo')
                feedback = self.current_arm_pose(side)
                if feedback is None:
                    raise ValueError(f'No fresh {side} arm pose feedback')
                position = tuple(getattr(feedback.pose.position, axis) for axis in 'xyz')
                orientation = tuple(getattr(feedback.pose.orientation, axis) for axis in 'xyzw')
                if not all(math.isfinite(v) for v in position):
                    raise ValueError('Current flange position is invalid')
                if record.get('rotation_matrix_type') == 'tool_z_delta':
                    saved_matrix = record['rotation_matrix']
                    target_orientation = undo_tool_z_matrix(orientation, saved_matrix)
                    expected_matrix = tool_z_rotation_matrix(angle)
                    if any(abs(float(saved_matrix[i][j]) - expected_matrix[i][j]) > 1e-5
                           for i in range(3) for j in range(3)):
                        raise ValueError('Saved tool Z angle and matrix disagree')
                else:
                    # Records created before this field held the absolute flange matrix.
                    target_orientation = undo_tool_z_rotation(orientation, angle)
                offset = rotate_vector(orientation, (0., 0., self.tool_tip_offset_z_m))
                tip_position = tuple(a+b for a, b in zip(position, offset))
                if self.target_publishers[side].get_subscription_count() == 0:
                    raise ValueError(f'No {side} arm control subscriber')
                joints = self.current_arm_joints(side)
                if joints is None:
                    raise ValueError(f'No fresh {side} arm joint feedback')
                use_joint5 = (abs(joints[5]) <= math.radians(.5)
                              and abs(joints[6]) <= math.radians(.5))
                if use_joint5:
                    if self.joint_publishers[side].get_subscription_count() == 0:
                        raise ValueError(f'No {side} arm joint control subscriber')
                    steps = joint5_restore_waypoints(joints[4], angle)
                self.targets = [(side, position, target_orientation, tip_position)]
                self.yaw_candidates = [(-angle, target_orientation)]
                self.yaw_index = 0
                self.restore_mode = True
                if use_joint5:
                    self.joint_restore_steps = steps
                    self.joint_restore_index = 0
                    self.joint_restore_reference = joints
                    self.restore_source_record = record
                    self.send_joint_restore_step()
                    mode = 'joint5'
                else:
                    self.joint_restore_steps = None
                    self.send_next()
                    mode = 'cartesian'
            response.success = True
            response.message = f'{mode} return target sent; check /scene/status for completion or rejection'
        except (OSError, KeyError, TypeError, ValueError, json.JSONDecodeError) as exc:
            if self.state != 'waiting':
                self.targets.clear()
                self.yaw_candidates = None
                self.joint_restore_steps = None
                self.restore_mode = False
            response.success = False
            response.message = str(exc)
        return response

    def send_joint_restore_step(self):
        side = self.targets[0][0]
        joints = self.current_arm_joints(side)
        if joints is None:
            raise ValueError('No fresh joint feedback for joint-5 restore')
        expected_joint5 = (self.joint_restore_reference[4] if self.joint_restore_index == 0
                           else self.joint_restore_steps[self.joint_restore_index - 1])
        if abs(joints[4] - expected_joint5) > math.radians(1.):
            raise ValueError('Joint-5 feedback differs from the preceding restore target')
        if any(abs(joints[i] - self.joint_restore_reference[i]) > math.radians(.5)
               for i in (0, 1, 2, 3, 5, 6)):
            raise ValueError('Other arm joints changed during joint-5 restore')
        if self.joint_publishers[side].get_subscription_count() == 0:
            raise ValueError(f'No {side} arm joint control subscriber')
        target = self.joint_restore_steps[self.joint_restore_index]
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = [f'{side}_joint_{index}' for index in range(1, 8)]
        message.position = list(joints)
        message.position[4] = target
        self.waiting_task_id = None
        self.saw_motion = False
        self.sent_at = time.monotonic()
        self.state = 'waiting'
        self.joint_publishers[side].publish(message)
        self.report('restore_joint5_sent', arm=side, step=self.joint_restore_index + 1,
                    total=len(self.joint_restore_steps), joint5_target_rad=target)

    @staticmethod
    def retryable_ik_rejection(reason):
        if not isinstance(reason, str):
            return False
        return (bool(re.search(r'arm[01] .*IK', reason)) or
                bool(re.search(r'joint\d+ exceeds limits(?:/max_delta)?', reason)))

    def on_control_status(self, message):
        try:
            status = json.loads(message.data)
            state = status['state']
            task_id = status.get('task_id')
        except (ValueError, TypeError, KeyError):
            return
        self.control_state = state
        if self.state == 'reconnect_waiting':
            if state == 'resuming' and status.get('retry_of') == self.waiting_task_id:
                self.waiting_task_id = task_id
                self.saw_motion = False
                self.sent_at = time.monotonic()
                self.state = 'waiting'
                self.workflow_state = 'running'
                self.status_reason = None
                self.report('task_resumed', task_id=task_id)
            return
        if (self.state == 'waiting' and state in ('rejected', 'fault', 'stopped')
                and (status.get('reconnect_required') or
                     'disconnected' in status.get('reason', '').lower())
                and (self.waiting_task_id is None or task_id == self.waiting_task_id)
                and task_id != self.last_task_id):
            self.waiting_task_id = task_id
            self.state = 'reconnect_waiting'
            self.report('rejected', reason=f'Connection lost; current step retained: {status.get("reason", "")}')
            return
        if self.state != 'waiting':
            self.last_task_id = task_id
            return
        if task_id == self.last_task_id:
            return
        if self.waiting_task_id is None:
            self.waiting_task_id = task_id
        if task_id != self.waiting_task_id:
            return
        if getattr(self, 'a1_ranking_pending', False):
            if state in ('running', 'completed'):
                try:
                    choice = status['a1_choice']
                    angle = choice['yaw_deg']
                    if isinstance(angle, bool) or not math.isfinite(angle):
                        raise ValueError('Invalid selected A1 angle')
                    index = next(i for i, (yaw, q) in enumerate(self.yaw_candidates)
                                 if abs(yaw-angle) < 1e-8 and len(choice['orientation']) == 4
                                 and max(abs(a-b) for a,b in zip(q,choice['orientation'])) < 1e-8)
                    self.yaw_index = index
                    side, position, _, tip = self.targets[0]
                    self.targets[0] = (side, position, self.yaw_candidates[index][1], tip)
                    self.report('a2_candidate_selected' if getattr(self, 'grasp_flow', 'A1') in ('A2', 'A3')
                                else 'a1_candidate_selected', arm=side, tool_z_rotation_deg=angle,
                                score=choice.get('score'))
                except (KeyError, ValueError, TypeError, StopIteration):
                    self.a1_ranking_pending = False
                    self.state = 'fault'
                    self.report('rejected', reason='Missing or invalid ranked A1 selection; do not continue')
                    return
            if state in ('completed', 'rejected', 'fault', 'stopped'):
                self.a1_ranking_pending = False
                if state == 'rejected' and status.get('reason', '').startswith(('No feasible A1 orientation', 'No feasible A2 orientation')):
                    self.yaw_index = len(self.yaw_candidates)-1
        if getattr(self, 'body_move_pending', False):
            if state in ('running', 'recovering'):
                self.saw_motion = True
            elif state == 'completed':
                self.last_task_id = task_id
                self.body_move_pending = False
                self.state = 'idle'
                self.report('body_move_completed')
            elif state in ('rejected', 'fault', 'stopped'):
                self.last_task_id = task_id
                self.body_move_pending = False
                self.state = 'idle'
                self.report('rejected', reason=f'Body move control {state}: {status.get("reason", "")}')
            return
        if getattr(self, 'place_step', None) is not None:
            if state in ('running', 'recovering'):
                self.saw_motion = True
            elif state == 'completed':
                self.last_task_id = task_id
                step = self.place_step
                self.place_actions.pop(0)
                self.place_step = None
                self.state = 'next'
                self.next_at = time.monotonic() + (
                    self.interval if step[0] == 'approach' else .2)
                self.report('place_step_completed', step=step[0], arm=step[1])
            elif state in ('rejected', 'fault', 'stopped'):
                self.last_task_id = task_id
                self.place_actions.clear()
                self.place_step = None
                self.place_active = False
                self.state = 'fault'
                self.report('rejected', reason=f'Place control {state}: {status.get("reason", "")}')
            return
        if getattr(self, 'a3_motion_pending', False):
            if state in ('running', 'recovering'):
                self.saw_motion = True
            elif state == 'completed':
                self.last_task_id = task_id
                self.a3_motion_pending = False
                side = self.targets[0][0]
                if self.a3_stage in ('translate', 'descend'):
                    completed_stage = self.a3_stage
                    self.a3_stage = 'descend' if completed_stage == 'translate' else 'zero_j7'
                    self.state = 'next'
                    self.next_at = time.monotonic() + .2
                    self.report('outside_a3_translation_completed' if completed_stage == 'translate'
                                else 'outside_a3_descent_completed', arm=side)
                else:
                    self.targets.clear()
                    self.a3_stage = 'done'
                    VisionTargets.finish_a2_push(self, side, None, None)
                    self.report('outside_a3_j7_completed', arm=side)
            elif state in ('rejected', 'fault', 'stopped'):
                self.last_task_id = task_id
                self.a3_motion_pending = False
                side = self.targets[0][0] if self.targets else None
                reason = f'Outside A3 {self.a3_stage} {state}: {status.get("reason", "")}'
                recover_ik = (state == 'rejected' and not getattr(self, 'saw_motion', False)
                              and self.a3_stage in ('translate', 'descend')
                              and side is not None
                              and VisionTargets.retryable_ik_rejection(status.get('reason', '')))
                self.targets.clear()
                if recover_ik:
                    self.grasp_target = None
                    self.yaw_candidates = None
                    self.restore_mode = False
                    self.joint_restore_steps = None
                    self.ik_recovery_wait_state = self.a2_wait_state
                    xyz, xyzw = VisionTargets.body_photo_pose(self.arm_positions)
                    self.grasp_photo_ready = False
                    self.post_grasp_targets = [
                        (f'{side}_ik_recovery_pre', 'joints', self.arm_positions['pre', side], None),
                        ('ik_recovery_body_photo', 'body_pose', xyz, xyzw),
                    ]
                    self.a3_stage = 'ik_recovery'
                    self.state = 'next'
                    self.next_at = time.monotonic() + .2
                    self.report('ik_recovery_started', arm=side, reason=reason)
                else:
                    self.state = 'fault'
                    self.report('rejected', reason=reason)
            return
        if getattr(self, 'outside_grasp_pending', False):
            if state in ('running', 'recovering'):
                self.saw_motion = True
            elif state == 'completed':
                self.last_task_id = task_id
                self.outside_grasp_pending = False
                self.outside_grasp_done = True
                self.state = 'next'
                self.next_at = time.monotonic() + .2
                self.report('outside_grasp_completed', arm=self.targets[0][0])
            elif state in ('rejected', 'fault', 'stopped'):
                self.last_task_id = task_id
                self.outside_grasp_pending = False
                self.targets.clear()
                self.state = 'fault'
                self.report('rejected', reason=f'Outside grasp preset control {state}: {status.get("reason", "")}')
            return
        if getattr(self, 'body_pre_grasp_pending', False):
            if state in ('running', 'recovering'):
                self.saw_motion = True
            elif state == 'completed':
                self.last_task_id = task_id
                self.body_pre_grasp_pending = False
                self.state = 'next'
                self.next_at = time.monotonic() + .2
                self.report('body_pre_grasp_completed', arm=self.targets[0][0])
            elif state in ('rejected', 'fault', 'stopped'):
                self.last_task_id = task_id
                self.body_pre_grasp_pending = False
                self.targets.clear()
                self.state = 'idle'
                self.report('rejected', reason=f'Body pre-grasp control {state}: {status.get("reason", "")}')
            return
        if getattr(self, 'body_shift_pending', False):
            if state in ('running', 'recovering'):
                self.saw_motion = True
            elif state == 'completed':
                self.last_task_id = task_id
                self.body_shift_pending = False
                self.state = 'next'
                self.next_at = time.monotonic() + .2
                self.report('body_shift_completed', shift_x_m=self.body_shift_m)
                self.body_shift_m = 0.
            elif state in ('rejected', 'fault', 'stopped'):
                self.last_task_id = task_id
                self.body_shift_pending = False
                self.targets.clear()
                self.state = 'idle'
                self.report('rejected', reason=f'Body shift control {state}: {status.get("reason", "")}')
            return
        if getattr(self, 'body_lower_pending', False):
            if state in ('running', 'recovering'):
                self.saw_motion = True
            elif state == 'completed':
                self.last_task_id = task_id
                self.body_lower_pending = False
                self.state = 'next'
                self.next_at = time.monotonic() + .2
                self.report('body_lower_completed', shift_z_m=self.body_lower_m)
                self.body_lower_m = 0.
            elif state in ('rejected', 'fault', 'stopped'):
                self.last_task_id = task_id
                self.body_lower_pending = False
                self.targets.clear()
                self.state = 'idle'
                self.report('rejected', reason=f'Body lower control {state}: {status.get("reason", "")}')
            return
        if (getattr(self, 'preset_name', None) is not None and
                any((self.preset_name, kind) in getattr(self, 'arm_positions', {})
                    for kind in ('body_pose', 'body_pose_ptp', 'body_joints'))):
            if state in ('running', 'recovering'):
                self.saw_motion = True
            elif state == 'completed':
                self.last_task_id = task_id
                if getattr(self, 'preset_body_j4_pending', False):
                    self.preset_body_j4_pending = False
                    self.state = 'next'
                    self.next_at = time.monotonic() + .2
                    self.report('arm_position_j4_completed', position=self.preset_name)
                else:
                    self.state = 'idle'
                    self.report('arm_position_completed', position=self.preset_name)
                    self.preset_name = None
                    if getattr(self, 'start_sequence_stage', None) == 'body_photo':
                        self.start_sequence_stage = None
                        self.report('start_completed')
                        VisionTargets.request_grasp_photo(self)
                    elif getattr(self, 'start_sequence_stage', None) == 'end_body':
                        self.start_sequence_stage = 'end_home'
                        self.state = 'next'
                        self.next_at = time.monotonic() + .2
            elif state in ('rejected', 'fault', 'stopped'):
                self.last_task_id = task_id
                self.preset_body_j4_pending = False
                self.preset_name = None
                self.start_sequence_stage = None
                self.state = 'idle'
                self.report('rejected', reason=f'Body position control {state}: {status.get("reason", "")}')
            return
        if getattr(self, 'preset_targets', None):
            if state in ('running', 'recovering'):
                self.saw_motion = True
            elif state == 'completed':
                if self.preset_targets == ['left', 'right']:
                    self.preset_targets.clear()
                    self.last_task_id = task_id
                    self.report('arm_position_completed', position=self.preset_name)
                    self.preset_name = None
                    if getattr(self, 'start_sequence_stage', None) == 'pre':
                        self.start_sequence_stage = 'body_photo'
                        self.state = 'next'
                        self.next_at = time.monotonic() + .2
                    elif getattr(self, 'start_sequence_stage', None) == 'end_home':
                        self.start_sequence_stage = 'end_grippers'
                        self.state = 'next'
                        self.next_at = time.monotonic() + .2
                    else:
                        self.state = 'idle'
                    return
                side = self.preset_targets.pop(0)
                self.last_task_id = task_id
                self.report('arm_position_step_completed', arm=side, position=self.preset_name)
                if self.preset_targets:
                    self.state = 'next'
                    self.next_at = time.monotonic() + .2
                else:
                    self.state = 'idle'
                    self.report('arm_position_completed', position=self.preset_name)
                    self.preset_name = None
            elif state in ('rejected', 'fault', 'stopped'):
                self.last_task_id = task_id
                self.preset_targets.clear()
                self.preset_name = None
                self.start_sequence_stage = None
                self.state = 'idle'
                self.report('rejected', reason=f'Arm position control {state}: {status.get("reason", "")}')
            return
        if getattr(self, 'post_grasp_targets', None):
            if state in ('running', 'recovering'):
                self.saw_motion = True
            elif state == 'completed':
                step = self.post_grasp_targets.pop(0)[0]
                if getattr(self, 'post_grasp_dual_pending', False):
                    other_step = self.post_grasp_targets.pop(0)[0]
                    self.post_grasp_dual_pending = False
                    self.report('post_grasp_step_completed', step=other_step)
                self.last_task_id = task_id
                self.report('post_grasp_step_completed', step=step)
                if step == 'right_pre':
                    self.post_grasp_targets = [('right_approach', 'cartesian', None, None),
                                               ('right_grasp', 'gripper', getattr(self, 'a1_grasp_opening_m', .027), None)]
                elif step == 'left_pre':
                    self.post_grasp_targets = [('left_approach', 'cartesian', None, None),
                                               ('left_handover_grasp', 'gripper', getattr(self, 'a1_grasp_opening_m', .027), None)]
                if getattr(self, 'post_grasp_targets', None):
                    self.state = 'next'
                    self.next_at = time.monotonic() + (
                        self.interval if step in ('right_pre', 'left_pre') else .2)
                    if step in ('right_pre', 'left_pre'):
                        self.report('handover_waiting', wait_s=self.interval)
                else:
                    self.state = 'idle'
                    if step == 'transfer':
                        self.post_grasp_targets = [('right_pre', 'joints', self.right_handover_joints, None)]
                        self.state = 'next'
                        self.next_at = time.monotonic() + .2
                        self.report('handover_started', step='right_pre')
                    elif step == 'right_transfer':
                        self.post_grasp_targets = [('left_pre', 'joints', self.left_handover_joints, None)]
                        self.state = 'next'
                        self.next_at = time.monotonic() + .2
                        self.report('handover_started', step='left_pre')
                    elif step in ('left_handover_retreat', 'right_handover_retreat'):
                        if getattr(self, 'back_empty_place_pending', False):
                            self.back_empty_place_pending = False
                            self.front_grasp_arms = [self.attached_workpiece[0]]
                            self.post_grasp_targets = [
                                ('left_return_pre', 'joints', self.arm_positions['pre', 'left'], None),
                                ('right_return_pre', 'joints', self.arm_positions['pre', 'right'], None),
                                ('empty_body_home', 'body_joints', self.arm_positions['body_home', 'body_joints'], None),
                                ('left_empty_home', 'joints', self.arm_positions['home', 'left'], None),
                                ('right_empty_home', 'joints', self.arm_positions['home', 'right'], None),
                            ]
                            self.report('empty_back_handover_completed')
                        elif getattr(self, 'back_second_skip', False):
                            self.second_grasp_skipped = True
                            self.front_grasp_arms = [self.attached_workpiece[0]]
                            self.post_grasp_targets = [
                                ('left_return_pre', 'joints', self.arm_positions['pre', 'left'], None),
                                ('right_return_pre', 'joints', self.arm_positions['pre', 'right'], None),
                                *VisionTargets.final_cleanup_targets(self),
                            ]
                            self.report('second_target_skipped', arm=self.back_first_arm,
                                        position1_y_m=self.back_second_y,
                                        reason='Second target Y requires a large body J6 turn')
                            self.back_second_payload = None
                            self.back_second_skip = False
                            self.back_second_y = None
                        elif getattr(self, 'back_second_payload', None) is not None:
                            self.post_grasp_targets = [
                                ('left_return_pre', 'joints', self.arm_positions['pre', 'left'], None),
                                ('right_return_pre', 'joints', self.arm_positions['pre', 'right'], None),
                            ]
                            xyz, xyzw = VisionTargets.body_photo_pose(self.arm_positions)
                            self.post_grasp_targets.append(
                                ('body_photo_restore', 'body_pose', xyz, xyzw))
                        else:
                            self.post_grasp_targets = [
                                ('left_return_pre', 'joints', self.arm_positions['pre', 'left'], None),
                                ('right_return_pre', 'joints', self.arm_positions['pre', 'right'], None),
                                ('left_home', 'joints', self.arm_positions['home', 'left'], None),
                                ('right_home', 'joints', self.arm_positions['home', 'right'], None),
                            ]
                        self.state = 'next'
                        self.next_at = time.monotonic() + .2
                        self.report('handover_return_started')
                    elif step == 'ik_recovery_body_photo':
                        self.state = self.ik_recovery_wait_state
                        self.a2_gripper_opened = False
                        if not VisionTargets.notify_ignored_target(self):
                            return
                        self.grasp_photo_ready = True
                        self.report('ik_recovery_completed', next_state=self.state)
                    elif step in ('a2_body_photo_restore', 'occluded_body_photo_restore'):
                        self.state = self.a2_wait_state
                        self.a2_gripper_opened = False
                        self.report('occluded_completed' if step == 'occluded_body_photo_restore' else ('a3_completed' if self.grasp_flow == 'A3' else 'a2_completed'),
                                    flow='A1' if step == 'occluded_body_photo_restore' else self.grasp_flow, next_state=self.state)
                        VisionTargets.request_grasp_photo(self)
                    else:
                        if step in ('left_empty_home', 'right_empty_home'):
                            self.state = 'idle'
                            self.report('empty_place_home_completed')
                            VisionTargets.start_place(self)
                        elif step in ('left_home', 'right_home'):
                            VisionTargets.finish_post_grasp(self)
                        elif getattr(self, 'back_second_payload', None) is not None:
                            self.front_grasp_arms = [self.attached_workpiece[0]]
                            with self.queue_lock:
                                self.queue = self.back_second_payload
                            self.back_second_payload = None
                            self.state = 'awaiting_second_target'
                            self.report('back_handover_completed', required_arm=self.back_first_arm)
                        elif (getattr(self, 'back_first_arm', None) is not None and
                              not getattr(self, 'front_grasp_arms', [])):
                            self.state = 'awaiting_second_target'
                            self.report('awaiting_second_target', required_arm=self.back_first_arm)
                            VisionTargets.request_grasp_photo(self)
                        elif (getattr(self, 'vision_label', None) == '无遮挡正面' and
                              len(self.front_grasp_arms) == 1):
                            self.state = 'awaiting_second_target'
                            self.report('awaiting_second_target', required_arm=(
                                'right' if self.front_grasp_arms[0] == 'left' else 'left'))
                            VisionTargets.request_grasp_photo(self)
                        else:
                            self.report('rejected', reason='Post-grasp steps ended before final home motions')
            elif state in ('rejected', 'fault', 'stopped'):
                step = self.post_grasp_targets[0][0]
                self.last_task_id = task_id
                self.post_grasp_targets.clear()
                self.post_grasp_dual_pending = False
                self.state = 'idle'
                self.report('rejected', reason=f'Post-grasp {step} {state}: {status.get("reason", "")}')
            return
        if state in ('running', 'recovering'):
            self.saw_motion = True
        if (state == 'completed' and self.joint_restore_steps is not None and
                self.joint_restore_index + 1 < len(self.joint_restore_steps)):
            self.last_task_id = task_id
            completed_joint5 = self.joint_restore_steps[self.joint_restore_index]
            remaining = (float(self.restore_source_record['tool_z_rotation_deg']) +
                         math.degrees(completed_joint5 - self.joint_restore_reference[4]))
            residual_record = {**self.restore_source_record,
                               'tool_z_rotation_deg': remaining,
                               'rotation_matrix': tool_z_rotation_matrix(remaining),
                               'rotation_matrix_type': 'tool_z_delta'}
            try:
                self.save_record(self.tool_z_angle_file, residual_record)
            except OSError as exc:
                self.state = 'fault'
                self.report('rejected', reason=f'Could not save remaining tool Z rotation: {exc}; restart scene after checking robot')
                return
            self.joint_restore_index += 1
            self.state = 'next'
            self.next_at = time.monotonic() + .2
            self.report('restore_joint5_step_completed', step=self.joint_restore_index,
                        total=len(self.joint_restore_steps))
            return
        if state == 'completed':
            restoring = self.restore_mode
            side, position, _, tip_position = self.targets[0]
            yaw_deg, orientation = self.yaw_candidates[self.yaw_index]
            matrix = tool_z_rotation_matrix(yaw_deg)
            record = {'arm': side, 'frame_id': 'body_base', 'task_id': task_id,
                      'flange_position': position, 'tip_position': tip_position,
                      'flange_orientation': orientation, 'rotation_matrix': matrix,
                      'rotation_matrix_type': 'tool_z_delta',
                      'flange_rotation_matrix': rotation_matrix(orientation),
                      'tool_z_rotation_deg': yaw_deg, 'restored_tool_z': restoring}
            try:
                self.save_last_rotation(record)
            except OSError as exc:
                self.get_logger().warning(f'Could not save final rotation matrix: {exc}')
            try:
                if restoring:
                    # A surviving file must say restored, so a failed unlink
                    # cannot turn the same rotation into a second command.
                    self.save_record(self.tool_z_angle_file, record)
                    self.tool_z_angle_file.unlink(missing_ok=True)
                elif abs(yaw_deg) >= 1e-6 and getattr(self, 'grasp_flow', 'A1') not in ('A2', 'A3'):
                    self.save_record(self.tool_z_angle_file, record)
            except OSError as exc:
                self.get_logger().warning(f'Could not update pending tool Z rotation: {exc}')
            self.last_task_id = task_id
            self.targets.pop(0)
            if not restoring:
                self.target_index = getattr(self, 'target_index', 0) + 1
                if self.target_index == 1 and self.targets:
                    self.position1_solution = (yaw_deg, orientation)
                    self.position1_goal = (side, position, orientation)
                    self.position1_tip = tip_position
                elif self.target_index == 2:
                    self.grasp_target = (side, yaw_deg)
            self.yaw_candidates = None
            self.yaw_index = 0
            self.state = 'next' if self.targets else 'idle'
            self.restore_mode = False
            self.joint_restore_steps = None
            self.next_at = time.monotonic() + (self.interval if self.targets and not restoring else .2)
            self.report('restore_completed' if restoring else 'step_completed',
                        remaining=len(self.targets), **record)
            if (not restoring and ((getattr(self, 'grasp_flow', 'A1') in ('A2', 'A3') and not self.targets)
                    or (getattr(self, 'grasp_flow', 'A1') not in ('A2', 'A3') and self.target_index == 2))):
                if getattr(self, 'grasp_flow', 'A1') in ('A2', 'A3'):
                    VisionTargets.finish_a2_push(self, side, position, orientation)
                elif getattr(self, 'occluded_grasp', False):
                    self.send_gripper(side, getattr(self, 'a1_grasp_opening_m', .027), f'{side}_occluded_grasp')
                elif side == 'left':
                    self.send_gripper('left', getattr(self, 'a1_grasp_opening_m', .027), 'left_grasp')
                elif getattr(self, 'vision_label', None) in ('无遮挡正面', '无遮挡背面'):
                    self.send_gripper('right', getattr(self, 'a1_grasp_opening_m', .027), 'right_direct_grasp')
        elif (state == 'rejected' and not self.saw_motion and not self.restore_mode
              and getattr(self, 'grasp_flow', 'A1') not in ('A2', 'A3')
              and getattr(self, 'target_index', None) == 1
              and getattr(self, 'position1_goal', None) is not None
              and getattr(self, 'descent_retry_count', 0) < getattr(self, 'a1_descent_max_retries', 4) and self.allow_tool_z_rotation
              and self.retryable_ik_rejection(status.get('reason', ''))
              and VisionTargets.retry_descent_orientation(self, task_id, status.get('reason', ''))):
            return
        elif (state == 'rejected' and not self.saw_motion and not self.restore_mode
              and (self.allow_tool_z_rotation or getattr(self, 'grasp_flow', 'A1') in ('A2', 'A3'))
              and self.retryable_ik_rejection(status.get('reason', '')) and
              self.yaw_candidates is not None and self.yaw_index + 1 < len(self.yaw_candidates)):
            self.last_task_id = task_id
            self.yaw_index += 1
            self.state = 'next'
            self.next_at = time.monotonic() + .3
            self.report('retrying_orientation', arm=self.targets[0][0],
                        attempted=self.yaw_index, total=len(self.yaw_candidates),
                        reason=status.get('reason', ''))
        elif state in ('rejected', 'fault', 'stopped'):
            self.last_task_id = task_id
            if self.restore_mode and self.joint_restore_steps is not None and self.saw_motion:
                try:
                    current = json.loads(self.tool_z_angle_file.read_text(encoding='utf-8'))
                    self.save_record(self.tool_z_angle_file, {**current, 'restore_uncertain': True})
                except (OSError, ValueError) as exc:
                    self.get_logger().warning(f'Could not mark interrupted joint restore: {exc}')
            exhausted = (state == 'rejected' and not self.restore_mode and
                         self.yaw_candidates is not None and
                         self.yaw_index + 1 == len(self.yaw_candidates) and
                         (self.allow_tool_z_rotation or getattr(self, 'grasp_flow', 'A1') in ('A2', 'A3')) and
                         self.retryable_ik_rejection(status.get('reason', '')))
            count = len(self.yaw_candidates) if exhausted else None
            recover_ik = (state == 'rejected' and not self.saw_motion and not self.restore_mode
                          and getattr(self, 'grasp_flow', 'A1') in ('A1', 'A2', 'A3')
                          and self.retryable_ik_rejection(status.get('reason', '')))
            recovery_side = self.targets[0][0] if recover_ik and self.targets else None
            self.targets.clear()
            self.grasp_target = None
            self.yaw_candidates = None
            self.state = 'idle'
            self.restore_mode = False
            self.joint_restore_steps = None
            reason = f'Arm control {state}: {status.get("reason", "")}'
            if exhausted:
                reason += f'; all {count} tool Z orientations rejected'
            if recovery_side is not None:
                self.ik_recovery_wait_state = ('awaiting_second_target'
                    if getattr(self, 'front_grasp_arms', []) else 'idle')
                xyz, xyzw = VisionTargets.body_photo_pose(self.arm_positions)
                self.grasp_photo_ready = False
                self.post_grasp_targets = [
                    (f'{recovery_side}_ik_recovery_pre', 'joints', self.arm_positions['pre', recovery_side], None),
                    ('ik_recovery_body_photo', 'body_pose', xyz, xyzw),
                ]
                self.state = 'next'
                self.next_at = time.monotonic() + .2
                self.report('ik_recovery_started', arm=recovery_side, reason=reason)
            else:
                self.report('rejected', reason=reason)

    def save_last_rotation(self, record):
        self.save_record(self.last_rotation_file, record)

    def retry_descent_orientation(self, task_id, reason):
        """After a planning-only descent failure, rotate at the approach point and replan."""
        side, position, chosen_orientation = self.position1_goal
        if not self.targets or self.targets[0][0] != side:
            return False
        old_angle, _ = self.position1_solution
        base_orientation = undo_tool_z_rotation(chosen_orientation, old_angle)
        candidates = list(tool_z_rotations(base_orientation))
        next_index = next((index + 1 for index, (angle, _) in enumerate(candidates[:-1])
                           if abs(angle - old_angle) < 1e-6), None)
        if next_index is None:
            return False
        self.last_task_id = task_id
        self.descent_retry_count += 1
        self.targets.insert(0, (side, position, base_orientation, self.position1_tip))
        self.target_index = 0
        self.yaw_candidates = candidates
        self.yaw_index = next_index
        self.state = 'next'
        self.next_at = time.monotonic() + .3
        self.report('retrying_descent_orientation', arm=side, attempted=next_index,
                    total=len(candidates), reason=reason)
        return True

    @staticmethod
    def save_record(path, record):
        path.parent.mkdir(parents=True, exist_ok=True)
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8',
                                             dir=path.parent, prefix=path.name + '.',
                                             delete=False) as output:
                temporary = output.name
                json.dump(record, output, ensure_ascii=False, indent=2)
                output.write('\n')
            os.replace(temporary, path)
        finally:
            if temporary is not None and os.path.exists(temporary):
                os.unlink(temporary)

    def tick(self):
        if self.state == 'grasp_station_check':
            VisionTargets.poll_grasp_station(self)
            return
        if self.state in ('car_wait', 'parking_wait'):
            VisionTargets.poll_car_navigation(self)
            return
        if self.state == 'place_mqtt_wait':
            with self.queue_lock:
                payload, self.place_payload = self.place_payload, None
            if payload is not None:
                try:
                    VisionTargets.prepare_place_targets(self, payload)
                except (ValueError, UnicodeError) as exc:
                    self.get_logger().warning(f'Invalid place MQTT target ignored: {exc}')
                else:
                    self.state = 'next'
                    self.next_at = time.monotonic() + .2
            return
        if self.state == 'parallel_gripper_waiting':
            if time.monotonic() - min(self.parallel_gripper_pending.values()) > 15.:
                sequence = self.start_sequence_stage
                self.parallel_gripper_pending.clear()
                self.start_sequence_stage = None
                self.state = 'fault'
                self.report('rejected', reason=f'{sequence} grippers did not both reach 0 mm within 15 s')
            return
        if self.state == 'gripper_waiting':
            sent_at = self.gripper_pending[3]
            if time.monotonic() - sent_at > 15.:
                self.gripper_pending = None
                if getattr(self, 'place_active', False):
                    self.place_active = False
                    self.place_actions.clear()
                    self.place_step = None
                self.state = 'fault'
                self.start_sequence_stage = None
                self.report('rejected', reason='Gripper did not reach target within 15 s')
            return
        if self.state == 'waiting':
            if time.monotonic() - self.sent_at > 120.:
                # Do not accept a new target while execution may still be in progress.
                self.state = 'fault'
                self.place_actions.clear()
                self.place_step = None
                self.place_active = False
                self.report('rejected', reason='No terminal arm control status within 120 s; restart scene after checking robot')
            return
        if self.state == 'next':
            if time.monotonic() >= self.next_at:
                if getattr(self, 'place_active', False):
                    try:
                        VisionTargets.send_place_next(self)
                    except ValueError as exc:
                        self.place_actions.clear()
                        self.place_step = None
                        self.place_active = False
                        self.state = 'fault'
                        self.report('rejected', reason=str(exc))
                elif getattr(self, 'start_sequence_stage', None) == 'end_home':
                    self.state = 'idle'
                    home_id = VisionTargets.arm_position_id(self.arm_positions, 'home')
                    if home_id is None:
                        self.start_sequence_stage = None
                        self.state = 'fault'
                        self.report('rejected', reason='End requires home arm position')
                    else:
                        VisionTargets.on_arm_position(self, SimpleNamespace(data=home_id))
                        if self.state != 'waiting' or self.preset_name != 'home':
                            self.start_sequence_stage = None
                elif getattr(self, 'start_sequence_stage', None) == 'end_grippers':
                    self.send_parallel_grippers('end')
                elif (getattr(self, 'start_sequence_stage', None) == 'body_photo'
                        and self.preset_name is None):
                    self.state = 'idle'
                    VisionTargets.on_arm_position(self, SimpleNamespace(data=2))
                    if self.state != 'waiting' or self.preset_name != 'body_photo':
                        self.start_sequence_stage = None
                elif getattr(self, 'post_grasp_targets', None):
                    self.send_post_grasp_next()
                elif (getattr(self, 'preset_name', None) == 'body_photo'
                      and not getattr(self, 'preset_targets', None)
                      and any((self.preset_name, kind) in self.arm_positions
                              for kind in ('body_pose', 'body_pose_ptp'))):
                    VisionTargets.send_body_pose_preset(self)
                elif self.preset_targets:
                    self.send_preset_next()
                elif self.joint_restore_steps is not None:
                    try:
                        self.send_joint_restore_step()
                    except ValueError as exc:
                        self.targets.clear()
                        self.yaw_candidates = None
                        self.joint_restore_steps = None
                        self.restore_mode = False
                        self.state = 'idle'
                        self.report('rejected', reason=str(exc))
                else:
                    try:
                        if self.body_shift_m:
                            self.send_body_shift()
                        elif getattr(self, 'body_lower_m', 0.):
                            self.send_body_lower()
                        else:
                            self.send_next()
                    except ValueError as exc:
                        self.targets.clear()
                        self.state = 'idle'
                        self.report('rejected', reason=str(exc))
            return
        if self.state not in ('idle', 'awaiting_second_target'):
            return
        with self.queue_lock:
            payload, self.queue = self.queue, None
        if payload is None:
            return
        try:
            if not self.dry_run and self.control_state in ('running', 'recovering'):
                raise ValueError('Arm control is busy')
            value = _parse_payload(payload)
            if value == dict.fromkeys(('label', 'position1', 'position2', 'orientation'), 'no'):
                if (not getattr(self, 'grasp_photo_ready', False)
                        or getattr(self, 'restore_mode', False)
                        or getattr(self, 'preset_name', None) is not None):
                    self.report('rejected', reason='Empty vision result requires an active grasp photo request')
                    return
                held = (getattr(self, 'attached_workpiece', None) is not None or
                        any(face in ('front', 'back') for face in
                            getattr(self, 'workpiece_faces', {}).values()))
                if self.dry_run:
                    self.report('grasp_empty_previewed', next_action='place' if held else 'end')
                    return
                # A held item can hide remaining targets: place it, then return to S6
                # for a fresh photo. Only an empty-handed all-no result ends the cycle.
                self.auto_cycle_active = held
                self.grasp_photo_ready = False
                self.state = 'idle'
                self.report('grasp_empty_completed', next_action='place' if held else 'end')
                if held:
                    required = [('body_home', 'body_joints'), ('home', 'left'), ('home', 'right')]
                    if any(key not in self.arm_positions for key in required):
                        raise ValueError('Empty-result placement requires body_home and both home presets')
                    self.post_grasp_targets = [
                        ('empty_body_home', 'body_joints', self.arm_positions['body_home', 'body_joints'], None),
                        ('left_empty_home', 'joints', self.arm_positions['home', 'left'], None),
                        ('right_empty_home', 'joints', self.arm_positions['home', 'right'], None),
                    ]
                    source = next((side for side in ('left', 'right')
                                   if getattr(self, 'workpiece_faces', {}).get(side) == 'back'), None)
                    if source is not None:
                        receiving = 'right' if source == 'left' else 'left'
                        if self.workpiece_faces.get(receiving) is not None:
                            raise ValueError('Cannot hand over a back workpiece: receiving arm is occupied')
                        source_joints = (self.left_post_grasp_joints if source == 'left'
                                         else self.right_post_grasp_joints)
                        receiver_joints = (self.right_handover_joints if source == 'left'
                                           else self.left_handover_joints)
                        if source_joints is None or receiver_joints is None:
                            raise ValueError('Empty-result back handover presets are incomplete')
                        self.back_empty_place_pending = True
                        self.post_grasp_targets = [
                            ('left_return_pre', 'joints', self.arm_positions['pre', 'left'], None),
                            ('right_return_pre', 'joints', self.arm_positions['pre', 'right'], None),
                            ('body_zero', 'body_joints', self.arm_positions['body_home', 'body_joints'], None),
                            ('transfer' if source == 'left' else 'right_transfer', 'joints', source_joints, None),
                        ]
                        self.report('empty_back_handover_queued', arm=source)
                    self.state = 'next'
                    self.next_at = time.monotonic() + .2
                    self.report('empty_place_home_started')
                else:
                    VisionTargets.handle_start(self, SimpleNamespace(data='end'))
                return
            label, parsed = parse_vision_message(payload)
            bounds = getattr(self, 'workpiece_range', None)
            range_position = parsed[1][0] if len(parsed) == 2 else None
            if bounds is not None and (range_position is None or all(v == 0. for v in range_position)):
                raise ValueError('Workpiece range routing requires valid nonzero position2')
            outside_range = (bounds is not None and
                             position2_in_range(dict(zip('xyz', range_position)), bounds) is False)
            occluded = label in ('有遮挡正面', '有遮挡背面')
            # Evaluate the new exception before the old outside/occluded rejection.
            _, candidate_tilt = classify_grasp(label.replace('有遮挡', '无遮挡'), parsed[0][1],
                                              getattr(self, 'grasp_tilt_threshold_deg', 30.))
            outside_tilt_threshold = getattr(self, 'outside_grasp_tilt_threshold_deg', 45.)
            elbow_a1 = (range_position is not None and
                        outside_y_a1(range_position, parsed[0][1], bounds, candidate_tilt,
                                     outside_tilt_threshold,
                                     positive_y_heading_min_deg=getattr(
                                         self, 'outside_a1_positive_y_heading_min_deg', 2.),
                                     positive_y_heading_max_deg=getattr(
                                         self, 'outside_a1_positive_y_heading_max_deg', 178.)))
            if occluded and outside_range and not elbow_a1:
                self.report('occluded_outside_range_ignored')
                if not self.dry_run:
                    VisionTargets.notify_ignored_target(self)
                return
            classification_label = label.replace('有遮挡', '无遮挡') if occluded else label
            flow, tilt_deg = classify_grasp(classification_label, parsed[0][1],
                                            getattr(self, 'grasp_tilt_threshold_deg', 30.))
            if occluded:
                flow = 'A1'
            is_a3 = (bounds is not None and label in ('无遮挡正面', '无遮挡背面') and
                          bounds['x_min'] <= range_position[0] <= bounds['x_max'] and
                          not bounds['y_min'] <= range_position[1] <= bounds['y_max'] and
                          tilt_deg > outside_tilt_threshold + 1e-9)
            outside_low = outside_range and not is_a3 and not elbow_a1 and tilt_deg <= 75. + 1e-9
            outside_high = outside_range and not is_a3 and not elbow_a1 and not outside_low
            if outside_low:
                self.report('outside_low_ignored', tilt_deg=tilt_deg)
                if not self.dry_run:
                    VisionTargets.notify_ignored_target(self)
                return
            if outside_high and label == '无遮挡背面':
                self.report('outside_high_back_ignored', tilt_deg=tilt_deg)
                if not self.dry_run:
                    VisionTargets.notify_ignored_target(self)
                return
            if outside_high:
                self.report('outside_high_front_ignored', tilt_deg=tilt_deg)
                if not self.dry_run:
                    VisionTargets.notify_ignored_target(self)
                return
            if flow in ('A2', 'A3') and len(parsed) != 2:
                raise ValueError('A2 or A3 requires valid position1 and position2')
            # Filter before consuming the photo gate or queuing a back handover.
            # Match the flow's existing Y source and actual first/second arm routing.
            central_y = parsed[1 if flow in ('A2', 'A3') or is_a3 else 0][0][1]
            central_arm = 'left' if central_y >= 0. else 'right'
            if self.state == 'awaiting_second_target':
                central_arm = (self.back_first_arm if getattr(self, 'back_first_arm', None) is not None
                               and not self.front_grasp_arms else
                               'right' if self.front_grasp_arms[0] == 'left' else 'left')
            nx, ny, _ = rotate_vector(parsed[0][1], (0., 0., 1.))
            if (getattr(self, 'central_grasp_y_min_m', -.05) < central_y <
                    getattr(self, 'central_grasp_y_max_m', .05) and math.hypot(nx, ny) > 1e-12):
                heading = math.degrees(math.atan2(ny, nx)) % 360.
                # Include the shared 180-degree boundary despite quaternion roundoff.
                if min(heading, 360. - heading) < 1e-10:
                    heading = 0.
                if abs(heading - 180.) < 1e-10:
                    heading = 180.
                low = getattr(self, f'central_grasp_{central_arm}_heading_min_deg',
                              180. if central_arm == 'right' else 0.)
                high = getattr(self, f'central_grasp_{central_arm}_heading_max_deg',
                               360. if central_arm == 'right' else 180.)
                if low <= heading <= high or (heading == 0. and high == 360.):
                    self.report('central_heading_ignored', arm=central_arm, flow='A3' if is_a3 else flow,
                                selection_y_m=central_y, heading_deg=heading)
                    if not self.dry_run:
                        VisionTargets.notify_ignored_target(self)
                    return
            # Reject the second target before consuming its photo gate or starting a handover.
            if self.state == 'awaiting_second_target' and not outside_low:
                if ((central_arm == 'right' and central_y >= .05) or
                        (central_arm == 'left' and central_y < -.05)):
                    self.report('second_target_out_of_range_ignored', arm=central_arm,
                                flow='A3' if is_a3 else flow, selection_y_m=central_y,
                                reason='Second target Y requires a large body J6 turn')
                    if not self.dry_run:
                        VisionTargets.notify_ignored_target(self)
                    return
            if elbow_a1:
                if len(parsed) < 2 or all(v == 0. for v in parsed[1][0]):
                    raise ValueError('Outside A1 elbow constraint requires valid nonzero position2')
                self.elbow_position2_y_m = parsed[1][0][1]
                flow = 'A1'
                nx, ny, _ = rotate_vector(parsed[0][1], (0., 0., 1.))
                self.report('outside_y_a1_routed', flow=flow, tilt_deg=tilt_deg,
                            tilt_threshold_deg=outside_tilt_threshold,
                            heading_deg=math.degrees(math.atan2(ny, nx)) % 360.,
                            position2_y_m=self.elbow_position2_y_m,
                            elbow_y_limit_m=self.elbow_position2_y_m + (-.03 if parsed[0][0][1] > 0 else .03))
            self.a3_grasp = is_a3
            self.a3_stage = 'translate'
            self.a3_orientation = None
            self.a3_motion_pending = False
            self.a2_y_constraint = None
            if is_a3:
                flow = 'A3'
                self.elbow_position2_y_m = range_position[1]
                target_diameter = (getattr(self, 'a3_back_diameter_m', .080)
                    if label == '无遮挡背面' else getattr(self, 'a3_front_diameter_m', .162))
                edge = high_side_edge(range_position, parsed[0][1], target_diameter)
                self.a2_y_constraint = {'mode': 'a3_high_side', 'high_side_y_m': edge[1]}
                self.report('outside_y_a3_routed', flow=flow, tilt_deg=tilt_deg,
                            tilt_threshold_deg=outside_tilt_threshold,
                            position2_y_m=range_position[1], high_side_y_m=edge[1],
                            label=label, diameter_m=target_diameter, edge_m=edge)
            self.outside_elbow_grasp = elbow_a1
            self.occluded_grasp = occluded
            self.outside_low_grasp = outside_low
            routed = route_targets(parsed, label=label)
            if not routed:
                raise ValueError('No target position to execute')
            if (flow in ('A2', 'A3') or occluded) and len(routed) != 2:
                raise ValueError('A2 or occluded adjustment requires valid position1 and nonzero position2')
            selection_y = parsed[1 if flow in ('A2', 'A3') else 0][0][1]
            if flow in ('A2', 'A3'):
                selected_arm = 'left' if selection_y >= 0. else 'right'
                routed = [(selected_arm, target) for _, target in routed]
            if outside_low:
                selected_arm = 'right' if selection_y >= 0. else 'left'
                routed = [(selected_arm, target) for _, target in routed]
            self.grasp_photo_ready = False
            if self.state == 'awaiting_second_target' and outside_low:
                if (getattr(self, 'workpiece_faces', {}).get(selected_arm) in ('front', 'back') or
                        (self.attached_workpiece is not None and self.attached_workpiece[0] == selected_arm)):
                    self.second_grasp_skipped = True
                    self.post_grasp_targets = VisionTargets.final_cleanup_targets(self)
                    self.state = 'next'
                    self.next_at = time.monotonic() + .2
                    self.report('second_target_skipped', arm=selected_arm,
                                reason='Outside low-tilt selected arm already holds a workpiece')
                    return
                # The explicit outside selection supersedes normal second-target routing.
                if not self.front_grasp_arms and self.attached_workpiece is not None:
                    self.front_grasp_arms = [self.attached_workpiece[0]]
                second_grasp, second_small_turn = True, False
                self.state = 'idle'
            elif self.state == 'awaiting_second_target':
                second_arm = (self.back_first_arm if getattr(self, 'back_first_arm', None) is not None
                              and not self.front_grasp_arms else
                              'right' if self.front_grasp_arms[0] == 'left' else 'left')
                y = selection_y
                if getattr(self, 'back_first_arm', None) is not None and not self.front_grasp_arms:
                    if (self.back_first_arm == 'right' and
                            (self.right_post_grasp_joints is None or self.left_handover_joints is None)):
                        raise ValueError('Back right-arm handover requires configured right_post_grasp_joints and left_handover_joints')
                    self.back_second_payload = payload
                    self.back_second_skip = False
                    self.back_second_y = y
                    transfer = ('transfer', 'joints', self.left_post_grasp_joints, None) if self.back_first_arm == 'left' else (
                        'right_transfer', 'joints', self.right_post_grasp_joints, None)
                    self.post_grasp_targets = [('body_zero', 'body_joints', self.arm_positions['body_home', 'body_joints'], None), transfer]
                    self.state = 'next'
                    self.next_at = time.monotonic() + .2
                    self.report('back_handover_queued', arm=self.back_first_arm)
                    return
                routed = [(second_arm, target) for _, target in routed]
                second_grasp = True
                second_small_turn = ((second_arm == 'left' and -.05 <= y <=
                                      getattr(self, 'body_j6_y_max_m', .10)) or
                                     (second_arm == 'right' and
                                      getattr(self, 'body_j6_y_min_m', -.10) <= y < .05))
                self.state = 'idle'
            else:
                second_grasp = False
                second_small_turn = False
            if elbow_a1 or is_a3:
                side = routed[0][0]
                preset = f'outside_grasp_{side}' + ('_high_inclination' if getattr(self, 'a3_grasp', False) else '')
                if (preset, side) not in self.arm_positions:
                    raise ValueError(f'Missing {side} arm preset: {preset}')
                if not self.dry_run and self.joint_publishers[side].get_subscription_count() == 0:
                    raise ValueError(f'No {side} arm joint subscriber for {preset}')
            self.outside_grasp_pending = False
            self.outside_grasp_done = False
            self.a1_ranking_pending = False
            if not self.dry_run:
                self.report('grasp_started', grasp=2 if second_grasp else 1,
                            arm=routed[0][0], label=label, flow=flow, tilt_deg=tilt_deg)
            self.grasp_flow = flow
            self.a2_gripper_opened = False
            self.a2_wait_state = 'awaiting_second_target' if second_grasp else 'idle'
            self.targets = []
            self.target_index = 0
            self.position1_solution = None
            self.position1_goal = None
            self.position1_tip = None
            self.descent_retry_count = 0
            self.grasp_target = None
            self.vision_label = label
            self.grasp_workpiece_pose = (parsed[1] if flow == 'A1' and len(parsed) == 2
                                         and any(v != 0. for v in parsed[1][0]) else None)
            self.body_pre_grasp_pending = False
            self.body_pre_grasp_used = False
            self.body_shift_pending = False
            self.body_shift_used = False
            self.body_lower_pending = False
            self.body_lower_used = False
            x = parsed[1 if flow in ('A2', 'A3') else 0][0][0]
            self.body_shift_m = (-getattr(self, 'body_x_backward_m', .20)
                                 if x <= getattr(self, 'body_x_backward_threshold_m', .53) else
                                 getattr(self, 'body_x_forward_m', .25)
                                 if x >= getattr(self, 'body_x_forward_threshold_m', .75) else
                                 getattr(self, 'body_x_mid_forward_m', .10)
                                 if x >= getattr(self, 'body_x_mid_forward_threshold_m', .70)
                                 else 0.)
            if is_a3:
                self.body_shift_m = (-getattr(self, 'body_x_backward_m', .20)
                    if x <= getattr(self, 'body_x_backward_threshold_m', .53) else
                    getattr(self, 'body_x_forward_m', .25)
                    if x > getattr(self, 'a3_body_x_forward_threshold_m', .84) else
                    getattr(self, 'body_x_mid_forward_m', .10)
                    if x >= getattr(self, 'a3_body_x_mid_threshold_m', .70) else 0.)
            self.body_lower_m = (-getattr(self, 'body_z_lower_m', .00) if len(parsed) > 1 and
                                 parsed[1][0] != (0., 0., 0.) and
                                 parsed[1][0][2] <= .50 else 0.)
            self.yaw_candidates = None
            self.yaw_index = 0
            if flow in ('A2', 'A3'):
                side = routed[0][0]
                position2, _ = routed[1][1]
                fixed_orientation = vertical_tool_orientation(parsed[0][1])
                if is_a3:
                    start = (edge if label == '无遮挡背面' else
                        high_side_inset(position2, parsed[0][1],
                            getattr(self, 'a3_front_diameter_m', .162),
                            getattr(self, 'a3_high_side_inset_m', .010)))
                    routed = [(side, (start, fixed_orientation))]
                    self.report('outside_a3_start_planned', tip_target_m=start,
                                label=label, diameter_m=target_diameter,
                                approach_tip_target_m=(start[0], start[1], start[2]+getattr(self, 'a3_approach_height_m', .030)),
                                note='Flange orientation is taken from fresh feedback after high-inclination preset')
                else:
                    start, end = high_to_low_push(position2, parsed[0][1],
                        getattr(self, 'a2_workpiece_diameter_m', .162),
                        getattr(self, 'a2_push_outside_m', .010),
                        getattr(self, 'a2_push_distance_m', .080),
                        high_side_drop=getattr(self, 'a3_high_side_drop_m', .015))
                    direction = tuple((b-a) / getattr(self, 'a2_push_distance_m', .080)
                                      for a, b in zip(start, end))
                    lifted = (end[0], end[1], end[2] + getattr(self, 'a2_lift_height_m', .100))
                    forward = (lifted[0] + direction[0] * getattr(self, 'a2_forward_distance_m', .040),
                               lifted[1] + direction[1] * getattr(self, 'a2_forward_distance_m', .040), lifted[2])
                    lowered = (forward[0], forward[1], forward[2] - getattr(self, 'a2_lower_distance_m', .080))
                    returned = (lowered[0] - direction[0] * getattr(self, 'a2_return_distance_m', .060),
                                lowered[1] - direction[1] * getattr(self, 'a2_return_distance_m', .060), lowered[2])
                    hover = (start[0], start[1], start[2] + getattr(self, 'a2_hover_height_m', .100))
                    exit_point = (returned[0], returned[1], returned[2] + getattr(self, 'a2_exit_lift_m', .100))
                    path = [hover, start, end, lifted, forward, lowered, returned, exit_point]
                    routed = [(side, (point, fixed_orientation)) for point in path]
                    self.report('a2_push_planned', start_m=start, end_m=exit_point, path_m=path,
                                initial_orientation_xyzw=fixed_orientation,
                                workpiece_orientation_xyzw=parsed[0][1])
            for side, target in routed:
                tip_position, tip_orientation = target
                flange_position, flange_orientation = flange_target_from_tip(
                    tip_position, tip_orientation, self.tool_tip_offset_z_m)
                self.targets.append((side, flange_position, flange_orientation, tip_position))
            if self.dry_run:
                if elbow_a1 or is_a3:
                    side = routed[0][0]
                    preset = f'outside_grasp_{side}' + ('_high_inclination' if is_a3 else '')
                    self.report('outside_grasp_previewed', arm=side, preset=preset,
                                joints_rad=self.arm_positions[preset, side])
                if (flow in ('A2', 'A3') and
                        getattr(self, 'body_j6_y_min_m', -.10) <= selection_y <=
                        getattr(self, 'body_j6_y_max_m', .10)):
                    self.report('body_a2_turn_previewed', arm=routed[0][0],
                                j6_target_rad=VisionTargets.j6_target(self, routed[0][0]),
                                j4_increment_rad=0.)
                elif outside_low:
                    self.report('body_outside_turn_previewed', arm=routed[0][0],
                                j6_target_rad=VisionTargets.j6_target(self, routed[0][0]))
                elif second_small_turn:
                    self.report('body_second_turn_previewed', arm=routed[0][0],
                                j6_target_rad=VisionTargets.j6_target(self, routed[0][0]))
                elif (not second_grasp and
                      getattr(self, 'body_j6_y_min_m', -.10) <= selection_y <=
                      getattr(self, 'body_j6_y_max_m', .10)):
                    self.report('body_pre_grasp_previewed', arm=routed[0][0],
                                j6_target_rad=VisionTargets.j6_target(self, routed[0][0]))
                if is_a3:
                    self.report('outside_a3_previewed', tip_target_m=self.targets[0][3],
                                orientation_source='fresh_feedback_after_high_inclination_preset',
                                motion_mode='line', approach_tip_target_m=(self.targets[0][3][0],
                                    self.targets[0][3][1], self.targets[0][3][2]+getattr(self, 'a3_approach_height_m', .030)),
                                j7_target_rad=getattr(self, 'a3_j7_target_rad', 0.), rephoto=True)
                else:
                    for _, position, orientation, _ in self.targets:
                        self.report('previewed', flange_position=position,
                                    flange_orientation=orientation, flow=flow, tilt_deg=tilt_deg)
                if occluded:
                    self.report('occluded_previewed', gripper_positions_m=[getattr(self, 'a1_grasp_opening_m', .027), 0.],
                                attach=False, count=False, rephoto=True)
                if flow in ('A2', 'A3'):
                    self.report('a3_previewed' if flow == 'A3' else 'a2_previewed', gripper_positions_m=[
                        getattr(self, 'a3_opening_m', 0.) if is_a3 else getattr(self, 'a2_push_opening_m', 0.),
                        getattr(self, 'a3_reset_opening_m', 0.) if is_a3 else getattr(self, 'a2_reset_opening_m', 0.)],
                                rephoto=True)
                if self.body_shift_m:
                    self.report('body_shift_previewed', shift_x_m=self.body_shift_m)
                if self.body_lower_m:
                    self.report('body_lower_previewed', shift_z_m=self.body_lower_m)
                self.targets.clear()
                return
            if outside_low or (flow in ('A2', 'A3') and
                    getattr(self, 'body_j6_y_min_m', -.10) <= selection_y <=
                    getattr(self, 'body_j6_y_max_m', .10)):
                self.send_body_pre_grasp(routed[0][0])
            elif second_small_turn:
                self.send_second_body_turn(routed[0][0],
                                           target_j6_rad=VisionTargets.j6_target(self, routed[0][0]))
            elif (not second_grasp and
                  getattr(self, 'body_j6_y_min_m', -.10) <= selection_y <=
                  getattr(self, 'body_j6_y_max_m', .10)):
                self.send_body_pre_grasp(routed[0][0])
            elif self.body_shift_m:
                self.send_body_shift()
            elif self.body_lower_m:
                self.send_body_lower()
            else:
                self.send_next()
        except (ValueError, UnicodeError, json.JSONDecodeError) as exc:
            self.report('rejected', reason=str(exc))

    def j6_target(self, side):
        magnitude = (getattr(self, 'a3_body_j6_turn_rad', .5) if getattr(self, 'grasp_flow', 'A1') == 'A3' else
                     getattr(self, 'a2_body_j6_turn_rad', .5) if getattr(self, 'grasp_flow', 'A1') == 'A2' else
                     .785 if getattr(self, 'outside_low_grasp', False) else
                     getattr(self, 'body_j6_small_turn_rad', .5))
        return -magnitude if side == 'left' else magnitude

    def body_pre_grasp_joints(self, side):
        joints = self.current_body_joints()
        if joints is None:
            raise ValueError('No fresh body joint feedback for first grasp J6 turn')
        target = list(joints)
        target[5] = VisionTargets.j6_target(self, side)
        return target

    def send_body_pre_grasp(self, side):
        if self.body_joint_publisher.get_subscription_count() == 0:
            self.targets.clear()
            self.report('rejected', reason='No body joint control subscriber for pre-grasp')
            return
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = [f'body_joint_{index}' for index in range(1, 7)]
        message.position = list(self.body_pre_grasp_joints(side))
        self.waiting_task_id = None
        self.saw_motion = False
        self.sent_at = time.monotonic()
        self.body_pre_grasp_pending = True
        self.body_pre_grasp_used = True
        self.state = 'waiting'
        self.body_joint_publisher.publish(message)
        self.report('body_pre_grasp_sent', arm=side, joints_rad=list(message.position))

    def send_second_body_turn(self, side, target_j6_rad=None):
        joints = self.current_body_joints()
        if joints is None:
            raise ValueError('No fresh body joint feedback for second grasp J6 turn')
        if self.body_joint_publisher.get_subscription_count() == 0:
            raise ValueError('No body joint control subscriber for second grasp turn')
        target = list(joints)
        target[5] = VisionTargets.j6_target(self, side) if target_j6_rad is None else target_j6_rad
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = [f'body_joint_{index}' for index in range(1, 7)]
        message.position = target
        self.waiting_task_id = None
        self.saw_motion = False
        self.sent_at = time.monotonic()
        self.body_pre_grasp_pending = True
        self.body_pre_grasp_used = True
        self.state = 'waiting'
        self.body_joint_publisher.publish(message)
        self.report('body_second_turn_sent', arm=side, joints_rad=target,
                    j6_target_rad=target[5])

    def on_body_pose(self, message):
        if message.header.frame_id == 'body_base':
            self.body_pose_feedback = (message, time.monotonic())

    def send_body_shift(self):
        if self.body_pose_publisher.get_subscription_count() == 0:
            raise ValueError('No body pose control subscriber for X shift')
        feedback = self.body_pose_feedback
        if feedback is None or time.monotonic() - feedback[1] > .5:
            raise ValueError('No fresh body pose feedback for X shift')
        current = feedback[0]
        target = PoseStamped()
        target.header.stamp = self.get_clock().now().to_msg()
        target.header.frame_id = 'body_base'
        target.pose.position.x = current.pose.position.x + self.body_shift_m
        target.pose.position.y = current.pose.position.y
        target.pose.position.z = current.pose.position.z
        target.pose.orientation = current.pose.orientation
        self.waiting_task_id = None
        self.saw_motion = False
        self.sent_at = time.monotonic()
        self.body_shift_pending = True
        self.body_shift_used = True
        self.state = 'waiting'
        self.body_pose_publisher.publish(target)
        self.report('body_shift_sent', shift_x_m=self.body_shift_m,
                    position_m=[target.pose.position.x, target.pose.position.y,
                                target.pose.position.z])

    def send_body_lower(self):
        if self.body_pose_publisher.get_subscription_count() == 0:
            raise ValueError('No body pose control subscriber for Z lower')
        feedback = self.body_pose_feedback
        if feedback is None or time.monotonic() - feedback[1] > .5:
            raise ValueError('No fresh body pose feedback for Z lower')
        current = feedback[0]
        target = PoseStamped()
        target.header.stamp = self.get_clock().now().to_msg()
        target.header.frame_id = 'body_base'
        target.pose.position.x = current.pose.position.x
        target.pose.position.y = current.pose.position.y
        target.pose.position.z = current.pose.position.z + self.body_lower_m
        target.pose.orientation = current.pose.orientation
        self.waiting_task_id = None
        self.saw_motion = False
        self.sent_at = time.monotonic()
        self.body_lower_pending = True
        self.body_lower_used = True
        self.state = 'waiting'
        self.body_pose_publisher.publish(target)
        self.report('body_lower_sent', shift_z_m=self.body_lower_m,
                    position_m=[target.pose.position.x, target.pose.position.y,
                                target.pose.position.z])

    def elbow_message(self, pose):
        """Retain original MQTT position2.y through approach, retries and retreat."""
        y = self.elbow_position2_y_m
        if not math.isfinite(y):
            raise ValueError('Invalid MQTT position2.y for elbow constraint')
        message = String()
        data = {
            'frame_id': pose.header.frame_id,
            'stamp': {'sec': pose.header.stamp.sec, 'nanosec': pose.header.stamp.nanosec},
            'position': [getattr(pose.pose.position, axis) for axis in 'xyz'],
            'orientation': [getattr(pose.pose.orientation, axis) for axis in 'xyzw'],
            'position2_y_m': y, 'tool_tip_offset_z_m': self.tool_tip_offset_z_m}
        if getattr(self, 'a3_grasp', False):
            data['y_constraint'] = self.a2_y_constraint
        message.data = json.dumps(data, allow_nan=False)
        return message

    def send_a3_next(self):
        side, _, _, tip_target = self.targets[0]
        stage = self.a3_stage
        stamp = self.get_clock().now().to_msg()
        if stage in ('translate', 'descend'):
            if stage == 'translate':
                tip_target = (tip_target[0], tip_target[1], tip_target[2] + getattr(self, 'a3_approach_height_m', .030))
            feedback = self.current_arm_pose(side)
            if feedback is None:
                raise ValueError(f'No fresh {side} flange feedback after high-inclination preset')
            actual_orientation = tuple(getattr(feedback.pose.orientation, axis) for axis in 'xyzw')
            orientation = actual_orientation if stage == 'translate' else self.a3_orientation
            if orientation is None:
                raise ValueError('Missing locked outside A2 orientation for descent')
            flange, orientation = flange_target_from_tip(tip_target, orientation, self.tool_tip_offset_z_m)
            if stage == 'translate':
                self.a3_orientation = orientation
            current_tip, _ = workpiece_pose_from_flange(
                tuple(getattr(feedback.pose.position, axis) for axis in 'xyz'),
                actual_orientation, self.tool_tip_offset_z_m, 0.)
            pose = PoseStamped()
            pose.header.frame_id = 'body_base'
            pose.header.stamp = stamp
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = flange
            pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = orientation
            message = VisionTargets.elbow_message(self, pose)
            publisher = self.elbow_target_publishers[side]
            self.report('outside_a3_translation_planned', arm=side, stage=stage, tip_start_m=current_tip,
                        tip_target_m=tip_target, translation_m=[b-a for a,b in zip(current_tip,tip_target)],
                        flange_target_m=flange, orientation_xyzw=orientation)
        elif stage == 'zero_j7':
            joints = self.current_arm_joints(side)
            if joints is None:
                raise ValueError(f'No fresh {side} joint feedback for J7 zero')
            target = list(joints)
            target[6] = getattr(self, 'a3_j7_target_rad', 0.)
            message = String()
            message.data = json.dumps({
                'frame_id': 'body_base', 'stamp': {'sec': stamp.sec, 'nanosec': stamp.nanosec},
                'name': [f'{side}_joint_{i}' for i in range(1,8)], 'joints_rad': target,
                'position2_y_m': self.elbow_position2_y_m,
                'tool_tip_offset_z_m': self.tool_tip_offset_z_m,
                'y_constraint': self.a2_y_constraint}, allow_nan=False)
            publisher = self.elbow_joint_publishers[side]
        else:
            raise ValueError(f'Invalid outside A2 stage: {stage}')
        if publisher.get_subscription_count() == 0:
            raise ValueError(f'No {side} constrained {stage} control subscriber')
        self.waiting_task_id = None
        self.saw_motion = False
        self.sent_at = time.monotonic()
        self.a3_motion_pending = True
        self.state = 'waiting'
        publisher.publish(message)
        self.report('outside_a3_motion_sent', arm=side, stage=stage)

    def send_next(self):
        side, position, orientation, tip_position = self.targets[0]
        if (not self.restore_mode and (getattr(self, 'outside_elbow_grasp', False) or
                                      getattr(self, 'a3_grasp', False))
                and not getattr(self, 'outside_grasp_done', False)):
            if getattr(self, 'outside_grasp_pending', False):
                return
            preset = f'outside_grasp_{side}' + ('_high_inclination' if getattr(self, 'a3_grasp', False) else '')
            joints = self.arm_positions.get((preset, side))
            if joints is None:
                raise ValueError(f'Missing {side} arm preset: {preset}')
            publisher = self.joint_publishers[side]
            if publisher.get_subscription_count() == 0:
                raise ValueError(f'No {side} arm joint subscriber for {preset}')
            message = JointState()
            message.header.stamp = self.get_clock().now().to_msg()
            message.name = [f'{side}_joint_{index}' for index in range(1, 8)]
            message.position = list(joints)
            self.waiting_task_id = None
            self.saw_motion = False
            self.sent_at = time.monotonic()
            self.outside_grasp_pending = True
            self.state = 'waiting'
            publisher.publish(message)
            self.report('outside_grasp_sent', arm=side, preset=preset, joints_rad=list(joints))
            return
        if (not self.restore_mode and getattr(self, 'grasp_flow', 'A1') in ('A2', 'A3') and
                not getattr(self, 'a2_gripper_opened', False)):
            self.send_gripper(side, getattr(self, 'a3_opening_m', 0.) if getattr(self, 'a3_grasp', False)
                              else getattr(self, 'a2_push_opening_m', 0.), f'{side}_a2_open')
            return
        if not self.restore_mode and getattr(self, 'a3_grasp', False):
            VisionTargets.send_a3_next(self)
            return
        if self.yaw_candidates is None:
            if (not self.restore_mode and (self.target_index == 1 or
                    (getattr(self, 'grasp_flow', 'A1') in ('A2', 'A3') and self.target_index > 1))):
                self.yaw_candidates = [self.position1_solution]
            else:
                self.yaw_candidates = (list(tool_z_rotations(orientation))
                                       if self.allow_tool_z_rotation
                                       else [(0., orientation)])
            self.yaw_index = 0
        yaw_deg, orientation = self.yaw_candidates[self.yaw_index]
        ptp = (not self.restore_mode
               and (self.target_index == 0 or
                    (getattr(self, 'grasp_flow', 'A1') in ('A2', 'A3') and self.target_index > 1)))
        a2_ranked = (getattr(self, 'grasp_flow', 'A1') == 'A2'
                     and not getattr(self, 'a3_grasp', False)
                     and getattr(self, 'a2_rank_candidates', False))
        ranked = (not self.restore_mode and ptp and self.target_index == 0
                  and self.allow_tool_z_rotation
                  and (a2_ranked or (getattr(self, 'grasp_flow', 'A1') == 'A1'
                                    and getattr(self, 'a1_rank_candidates', False))))
        publisher = self.ptp_publishers[side] if ptp else self.target_publishers[side]
        if not ranked and not self.restore_mode and (getattr(self, 'outside_elbow_grasp', False) or
                                                     getattr(self, 'a3_grasp', False)):
            publisher = self.elbow_ptp_publishers[side] if ptp else self.elbow_target_publishers[side]
        if ranked:
            publisher = self.a1_rank_publishers[side]
        if publisher.get_subscription_count() == 0:
            self.targets.clear()
            self.state = 'idle'
            self.report('rejected', reason=f'No {side} arm {"PTP" if ptp else "Cartesian"} control subscriber')
            return
        message = PoseStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'body_base'
        message.pose.position.x, message.pose.position.y, message.pose.position.z = position
        message.pose.orientation.x, message.pose.orientation.y, message.pose.orientation.z, message.pose.orientation.w = orientation
        self.waiting_task_id = None
        self.saw_motion = False
        self.sent_at = time.monotonic()
        self.state = 'waiting'
        if ranked:
            base_orientation = undo_tool_z_rotation(orientation, yaw_deg)
            message.pose.orientation.x, message.pose.orientation.y, message.pose.orientation.z, message.pose.orientation.w = base_orientation
            data = {'frame_id': 'body_base',
                    'stamp': {'sec': message.header.stamp.sec, 'nanosec': message.header.stamp.nanosec},
                    'position': list(position), 'orientation': list(base_orientation),
                    'tool_tip_offset_z_m': self.tool_tip_offset_z_m,
                    'constrained': bool(getattr(self, 'outside_elbow_grasp', False)),
                    'candidates': [{'yaw_deg': yaw, 'orientation': list(q)}
                                   for yaw, q in self.yaw_candidates[self.yaw_index:]]}
            if a2_ranked:
                data['rank_flow'] = 'A2'
            if data['constrained']:
                data['position2_y_m'] = self.elbow_position2_y_m
            message = String()
            message.data = json.dumps(data, allow_nan=False)
            self.a1_ranking_pending = True
        elif not self.restore_mode and (getattr(self, 'outside_elbow_grasp', False) or
                                        getattr(self, 'a3_grasp', False)):
            message = VisionTargets.elbow_message(self, message)
        publisher.publish(message)
        self.report('sent', arm=side, frame_id='body_base', tip_position=tip_position,
                    flange_position=position, orientation=orientation,
                    motion_mode='ptp' if ptp else 'cartesian',
                    tool_z_rotation_deg=yaw_deg, attempt=self.yaw_index+1,
                    remaining=len(self.targets))

    def destroy_node(self):
        self.car_navigation.close()
        self.mqtt.loop_stop()
        self.mqtt.disconnect()
        return super().destroy_node()


def main():
    rclpy.init()
    node = VisionTargets()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
