# 校验躯干六轴正逆解（与 URDF 几何一致）以及 marvin_mesh_sim 的躯干位姿 ROS 2 话题接口。
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

from marvin_mesh_sim.body_kinematics import BODY_FRAME, LunaBodyKinematics, pose_error
from marvin_mesh_sim.frames import origin
from marvin_sim.kinematics import quaternion_matrix
from marvin_sim.node import make_pose


ROOT = Path(__file__).resolve().parents[4]
PACKAGE = ROOT / 'ros2_ws/src/marvin_mesh_sim'


def test_body_fk_matches_urdf_and_zero_pose():
    kine = LunaBodyKinematics.from_model(PACKAGE)
    zero = kine.fk_rad([0.0] * 6)
    assert zero[:3, 3] == pytest.approx([0.0, 0.0, 0.765], abs=1e-9)
    assert zero[:3, :3] == pytest.approx(np.eye(3), abs=1e-9)

    root = ET.parse(PACKAGE / 'urdf/marvin_mesh_hands.urdf').getroot()
    joints = {j.get('name'): j for j in root.findall('joint')}
    chain = []
    for idx in range(1, 7):
        fixed = origin(joints[f'Gento_Luna_Leg_J{idx}_Joint'].find('origin'))
        if idx == 1:
            fixed[:3, 3] = 0.0
        chain.append(fixed)

    rng = np.random.default_rng(2026)
    limits = np.asarray(kine.joint_limits_rad)
    for _ in range(25):
        q = rng.uniform(limits[:, 0], limits[:, 1])
        urdf_pose = np.eye(4)
        for fixed, angle in zip(chain, q):
            rot = np.eye(4)
            rot[:3, :3] = Rotation.from_euler('z', angle).as_matrix()
            urdf_pose = urdf_pose @ fixed @ rot
        cord_pose = kine.fk_rad(q)
        assert np.linalg.norm(cord_pose[:3, 3] - urdf_pose[:3, 3]) < 1e-5
        rot_err = np.linalg.norm(
            Rotation.from_matrix(urdf_pose[:3, :3].T @ cord_pose[:3, :3]).as_rotvec())
        assert np.degrees(rot_err) < 1e-3


def test_body_ik_presets_position_only_and_unreachable():
    kine = LunaBodyKinematics.from_model(PACKAGE)
    limits_deg = np.asarray(kine.joint_limits_deg)
    assert limits_deg[1].tolist() == pytest.approx([-50.0, 80.0])

    presets = json.loads((ROOT / 'ros2_ws/src/scene/config/arm_positions.json').read_text())
    for item in presets.values():
        if 'body_pose_ptp' not in item:
            continue
        spec = item['body_pose_ptp']
        target = np.eye(4)
        target[:3, 3] = spec['position']
        target[:3, :3] = Rotation.from_quat(spec['orientation']).as_matrix()
        solution, res = kine.ik_rad(target, [0.0] * 6)
        assert res.success
        assert res.position_error_mm < 0.1
        assert res.orientation_error_deg < 0.01
        actual = kine.fk_rad(solution)
        pos_mm, rot_deg = pose_error(actual * np.array([[1, 1, 1, 1000], [1, 1, 1, 1000], [1, 1, 1, 1000], [1, 1, 1, 1]]),
                                     target * np.array([[1, 1, 1, 1000], [1, 1, 1, 1000], [1, 1, 1, 1000], [1, 1, 1, 1]]))
        assert pos_mm < 0.1 and rot_deg < 0.01

    pos_solution, pos_res = kine.ik_rad([-0.05, 0.02, 0.65], [0.0] * 6, position_only=True)
    assert pos_res.success and pos_res.orientation_error_deg is None
    assert kine.fk_rad(pos_solution)[:3, 3] == pytest.approx([-0.05, 0.02, 0.65], abs=1e-4)

    bad = np.eye(4)
    bad[:3, 3] = [0.6, 0.6, 1.0]
    with pytest.raises(ValueError, match='躯干逆解无可行解'):
        kine.ik_rad(bad, [0.0] * 6)


def test_ros_body_ik_topics(tmp_path):
    context = Context()
    rclpy.init(context=context, domain_id=95)
    executor = SingleThreadedExecutor(context=context)
    node = None
    process = None
    log_path = tmp_path / 'launch.log'
    with log_path.open('w') as log:
        try:
            process = subprocess.Popen([
                'ros2', 'launch', 'marvin_mesh_sim', 'simulation.launch.py',
                f'sdk_root:={ROOT / "tianji-robot-SDK"}', 'rviz:=false', 'panel:=false'],
                env=dict(os.environ, ROS_DOMAIN_ID='95'),
                stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            node = Node('body_ik_probe', context=context)
            executor.add_node(node)

            body_poses = []
            model_poses = []
            body_states = []
            body_statuses = []
            preview_results = []

            node.create_subscription(PoseStamped, '/marvin_mesh_sim/body_pose', body_poses.append, 10)
            node.create_subscription(PoseStamped, '/marvin_mesh_sim/model_body_pose', model_poses.append, 10)
            node.create_subscription(JointState, '/marvin_mesh_sim/body_states',
                                     lambda m: body_states.append(dict(zip(m.name, m.position))), 10)
            node.create_subscription(String, '/marvin_mesh_sim/body_status',
                                     lambda m: body_statuses.append(json.loads(m.data)), 10)
            node.create_subscription(String, '/marvin_mesh_sim/body_ik_result',
                                     lambda m: preview_results.append(json.loads(m.data)), 10)

            pose_pub = node.create_publisher(PoseStamped, '/marvin_mesh_sim/body_target_pose', 10)
            rpy_pub = node.create_publisher(Float64MultiArray, '/marvin_mesh_sim/body_target_rpy', 10)
            preview_pub = node.create_publisher(PoseStamped, '/marvin_mesh_sim/body_preview_pose', 10)

            def wait_for(condition, timeout=12.0):
                end = time.monotonic() + timeout
                while time.monotonic() < end:
                    assert process.poll() is None, log_path.read_text()
                    executor.spin_once(timeout_sec=0.03)
                    if condition():
                        return
                raise AssertionError(log_path.read_text())

            def msg_matrix(msg):
                m = np.eye(4)
                p, q = msg.pose.position, msg.pose.orientation
                m[:3, 3] = [p.x, p.y, p.z]
                m[:3, :3] = quaternion_matrix([q.x, q.y, q.z, q.w])
                return m

            wait_for(lambda: body_poses and model_poses and body_states
                     and pose_pub.get_subscription_count()
                     and rpy_pub.get_subscription_count()
                     and preview_pub.get_subscription_count())
            assert body_poses[-1].header.frame_id == BODY_FRAME
            assert model_poses[-1].header.frame_id == BODY_FRAME
            assert body_poses[-1].pose.position.z == pytest.approx(0.765, abs=1e-5)

            # Preview pose must return valid 6-axis solution without moving torso.
            target = np.eye(4)
            target[:3, 3] = [-0.05, 0.0, 0.65]
            target[:3, :3] = Rotation.from_euler('xyz', [0.0, 0.25, 0.0]).as_matrix()
            preview_pub.publish(make_pose(target, BODY_FRAME, node.get_clock().now().to_msg()))
            wait_for(lambda: len(preview_results) >= 1)
            assert preview_results[-1]['ok'] is True
            assert len(preview_results[-1]['joints_rad']) == 6
            assert body_poses[-1].pose.position.z == pytest.approx(0.765, abs=1e-4)

            # Target pose moves torso and converges.
            pose_pub.publish(make_pose(target, BODY_FRAME, node.get_clock().now().to_msg()))
            wait_for(lambda: np.linalg.norm(msg_matrix(body_poses[-1])[:3, 3] - target[:3, 3]) < 1e-4
                     and np.linalg.norm(
                         Rotation.from_matrix(target[:3, :3].T @ msg_matrix(body_poses[-1])[:3, :3]).as_rotvec()) < 1e-3)
            assert body_statuses[-1]['ok'] is True
            assert body_statuses[-1]['command'] == 'body_ik'

            # RPY target moves torso to a new yaw/height pose.
            rpy_goal = [0.0, 0.0, 0.70, 0.0, 0.0, 0.30]
            rpy_pub.publish(Float64MultiArray(data=rpy_goal))
            desired_rpy = np.eye(4)
            desired_rpy[:3, 3] = rpy_goal[:3]
            desired_rpy[:3, :3] = Rotation.from_euler('xyz', rpy_goal[3:]).as_matrix()
            wait_for(lambda: np.linalg.norm(msg_matrix(body_poses[-1])[:3, 3] - desired_rpy[:3, 3]) < 1e-4
                     and np.linalg.norm(
                         Rotation.from_matrix(desired_rpy[:3, :3].T @ msg_matrix(body_poses[-1])[:3, :3]).as_rotvec()) < 1e-3)

            # Wrong frame must be rejected cleanly.
            before = len(body_statuses)
            pose_pub.publish(make_pose(target, 'base_link', node.get_clock().now().to_msg()))
            wait_for(lambda: len(body_statuses) > before)
            assert body_statuses[-1]['ok'] is False
            assert 'body_base' in body_statuses[-1]['error']
        finally:
            if node is not None:
                executor.remove_node(node)
                node.destroy_node()
            if process is not None and process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=5)
            rclpy.try_shutdown(context=context)
