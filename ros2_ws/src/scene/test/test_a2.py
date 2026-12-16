"""Exercise tilt classification and A2 callbacks without a robot or MQTT broker."""
import json
import math
import threading
from pathlib import Path
from types import SimpleNamespace

import pytest

from scene.geometry import classify_grasp, quaternion_multiply, parse_vision_message, route_targets
from test_dry_run import import_scene_node


@pytest.mark.parametrize('tilt,flow,expected', [
    (0., 'A1', 0.), (29.999, 'A1', 29.999), (30., 'A2', 30.),
    (30.001, 'A2', 30.001), (60., 'A2', 60.), (90., 'A2', 90.),
    (150., 'A2', 30.), (180., 'A1', 0.),
])
@pytest.mark.parametrize('label', ['无遮挡正面', '无遮挡背面'])
def test_tilt_uses_smaller_angle_for_up_and_down_z(tilt, flow, expected, label):
    half = math.radians(tilt) / 2
    q = (math.sin(half), 0., 0., math.cos(half))
    # Rotating around world Z changes the projection direction but not the tilt.
    q = quaternion_multiply((0., 0., math.sqrt(.5), math.sqrt(.5)), q)
    selected, angle = classify_grasp(label, q)
    assert selected == flow
    assert angle == pytest.approx(expected, abs=1e-8)


def test_vertical_label_forces_a2_and_threshold_is_configurable():
    with pytest.raises(ValueError, match='Unsupported'):
        classify_grasp('竖直', (0., 0., 0., 1.))
    q = (math.sin(math.radians(20)), 0., 0., math.cos(math.radians(20)))
    assert classify_grasp('无遮挡正面', q, 30.)[0] == 'A2'
    assert classify_grasp('无遮挡正面', q, 45.)[0] == 'A1'
    for threshold in (0., -1., 90.01, math.inf, math.nan):
        with pytest.raises(ValueError, match='threshold'):
            classify_grasp('无遮挡正面', q, threshold)
    with pytest.raises(ValueError, match='unit quaternion'):
        classify_grasp('无遮挡正面', (0., 0., 0., 0.))
    with pytest.raises(ValueError, match='Unsupported'):
        classify_grasp('有遮挡正面', q)


def payload(side='left', label='无遮挡正面', tilt=60.):
    half = math.radians(tilt) / 2
    return json.dumps({
        'label': label,
        'position1': {'x': .60, 'y': .15 if side == 'left' else -.15, 'z': .60},
        'position2': {'x': .60, 'y': .15 if side == 'left' else -.15, 'z': .50},
        'orientation': dict(zip('xyzw', (math.sin(half), 0., 0., math.cos(half)))),
    }).encode()


def make_scene(monkeypatch, side, second=False):
    VisionTargets = import_scene_node(monkeypatch)
    from scene.arm_positions import load_arm_positions
    sent, reports = [], []

    def publisher(name):
        return SimpleNamespace(get_subscription_count=lambda: 1,
                               publish=lambda message: sent.append((name, message)))

    other = 'right' if side == 'left' else 'left'
    scene = SimpleNamespace(
        state='awaiting_second_target' if second else 'idle', dry_run=False,
        queue=None, queue_lock=threading.Lock(), control_state='completed',
        grasp_photo_ready=True, restore_mode=False, interval=0., targets=[],
        preset_name=None, preset_targets=[], joint_restore_steps=None,
        body_pre_grasp_pending=False, body_shift_pending=False, body_lower_pending=False,
        place_active=False, place_step=None, start_sequence_stage=None,
        allow_tool_z_rotation=False, last_task_id=None, waiting_task_id=None,
        tool_tip_offset_z_m=.2, post_grasp_targets=[], gripper_pending=None,
        post_grasp_dual_pending=False, gripper_states={}, back_first_arm=None,
        front_grasp_arms=[other] if second else [],
        attached_workpiece=(other, 0.) if second else None, workpiece_relative=None,
        workpiece_faces={other: 'front', side: None} if second else {'left': None, 'right': None},
        workpiece_attachments={other: (0., None)} if second else {},
        arm_positions=load_arm_positions(Path(__file__).resolve().parents[1] /
                                         'config' / 'arm_positions.json'),
        target_publishers={arm: publisher(arm + '_pose') for arm in ('left', 'right')},
        ptp_publishers={arm: publisher(arm + '_ptp') for arm in ('left', 'right')},
        joint_publishers={arm: publisher(arm + '_joints') for arm in ('left', 'right')},
        gripper_publishers={arm: publisher(arm + '_gripper') for arm in ('left', 'right')},
        body_pose_publisher=publisher('body_pose'), body_joint_publisher=publisher('body_joints'),
        dual_joint_publisher=publisher('dual_joints'),
        mqtt=SimpleNamespace(publish=lambda *args, **kwargs: (
            sent.append(('mqtt', args, kwargs)) or SimpleNamespace(rc=0))),
        place_photo_request_topic='waitingforphoto',
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: None)),
        get_logger=lambda: SimpleNamespace(info=lambda _: None, warning=lambda _: None),
        report=lambda event, **details: reports.append((event, details)),
        save_last_rotation=lambda _: None,
        current_body_joints=lambda: (0.1, 0.2, 0.3, 0.4, 0.5, 0.6),
        current_arm_pose=lambda _: SimpleNamespace(pose=SimpleNamespace(
            position=SimpleNamespace(x=.6, y=.15, z=.4),
            orientation=SimpleNamespace(x=0., y=0., z=0., w=1.))),
        publish_workpiece_pose=lambda _: None,
    )
    for method in ('send_next', 'send_gripper', 'send_post_grasp_next', 'attach_workpiece'):
        setattr(scene, method, lambda *args, _method=method, **kwargs:
                getattr(VisionTargets, _method)(scene, *args, **kwargs))
    # Most adjustment tests start after mocked torso preparation.
    scene.send_body_pre_grasp = lambda side: scene.send_next()
    return VisionTargets, scene, sent, reports


def advance(VisionTargets, scene, task, current_hold=False):
    if scene.state == 'waiting':
        VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
            'state': 'completed', 'task_id': f'sim-a2-{task}'})))
    elif scene.state == 'gripper_waiting':
        side, target, step, stamp = scene.gripper_pending
        scene.gripper_pending = side, target, step, stamp - 1.
        hold = current_hold and step.endswith('_a2_pick_close')
        actual = .020 if hold else target
        VisionTargets.on_gripper_state(scene, side, SimpleNamespace(
            valid=True, error_code=0, enabled=True, at_target=not hold,
            position_m=actual, target_position_m=actual, target_active=hold,
            current_limit_reached=hold, holding_position=hold))
    elif scene.state == 'next':
        scene.next_at = 0.
        VisionTargets.tick(scene)
    else:
        pytest.fail(f'Unexpected state: {scene.state}')


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('second', [False, True])
@pytest.mark.parametrize('current_hold', [False, True])
def test_repeat_a2_then_a1_preserves_count_and_held_workpiece(monkeypatch, side, second, current_hold):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, side, second)
    scene.allow_tool_z_rotation = True
    faces = scene.workpiece_faces.copy()
    attachments = scene.workpiece_attachments.copy()
    previous = scene.attached_workpiece
    counts = scene.front_grasp_arms.copy()
    for cycle in range(2):
        message = payload(side, '无遮挡正面' if cycle == 0 else '无遮挡背面', 60.)
        label, targets = parse_vision_message(message)
        assert len(route_targets(targets, label=label)) == 2
        VisionTargets.on_message(scene, None, None, SimpleNamespace(retain=False, payload=message))
        VisionTargets.tick(scene)
        assert not scene.grasp_photo_ready and scene.grasp_flow == 'A2'
        # The initial command opens the gripper; no arm motion has been sent yet.
        assert scene.gripper_pending[:3] == (side, 0., side + '_a2_open')
        for task in range(30):
            advance(VisionTargets, scene, cycle * 100 + task, current_hold)
            if scene.grasp_photo_ready:
                break
        else:
            pytest.fail('A2 did not complete and request a new photo')
        assert scene.state == ('awaiting_second_target' if second else 'idle')
        assert scene.workpiece_faces == faces
        assert scene.workpiece_attachments == attachments
        assert scene.attached_workpiece == previous and scene.front_grasp_arms == counts
        assert scene.grasp_target is None and not scene.post_grasp_targets
    assert [message.position_m for name, message, *rest in sent if name == side + '_gripper'] == [
        0., 0.] * 2
    assert [name for name, *_ in sent if name != 'mqtt'] == [
        side + '_gripper', side + '_ptp', side + '_pose', *([side + '_ptp'] * 6),
        side + '_joints', side + '_gripper', 'body_pose',
    ] * 2
    assert len([entry for entry in sent if entry[0] == 'mqtt']) == 2
    body_moves = [message for name, message, *rest in sent if name == 'body_joints']
    assert not body_moves
    arm_motions = [message for name, message, *rest in sent
                   if name in (side + '_ptp', side + '_pose')]
    for offset in (0, 8):
        approach, descent = arm_motions[offset:offset + 2]
        for motion in (approach, descent):
            assert tuple(getattr(motion.pose.orientation, axis) for axis in 'xyzw') == pytest.approx(
                (1., 0., 0., 0.))
        assert approach.pose.position.z == pytest.approx(.82 + .081*math.sin(math.radians(60.)) - .035)
        assert descent.pose.position.z == pytest.approx(approach.pose.position.z - .10)
        assert math.dist((approach.pose.position.x, approach.pose.position.y),
                         (descent.pose.position.x, descent.pose.position.y)) == pytest.approx(0.)
    assert [data['step'] for event, data in reports if event == 'post_grasp_sent'] == [
        side + '_a2_pre', 'a2_body_photo_restore'] * 2
    assert not any(event in ('workpiece_attached', 'rejected', 'post_grasp_completed')
                   for event, _ in reports)
    assert sum(event == 'a2_completed' for event, _ in reports) == 2

    # A fresh flat target follows A1, closes at its normal 27 mm, and counts once.
    VisionTargets.on_message(scene, None, None,
                             SimpleNamespace(retain=False, payload=payload(side, '无遮挡正面', 0.)))
    VisionTargets.tick(scene)
    assert scene.grasp_flow == 'A1'
    for task in range(30):
        advance(VisionTargets, scene, 300 + task)
        if any(event == 'workpiece_attached' for event, _ in reports):
            break
    else:
        pytest.fail('A1 did not attach after A2')
    assert scene.front_grasp_arms == counts + [side]
    assert scene.workpiece_faces[side] == 'front'
    assert scene.workpiece_attachments[side][0] == 0.
    assert scene.workpiece_attachments[side][1] is not None
    assert scene.workpiece_grasp_records[side]['mqtt_workpiece_pose'] == scene.grasp_workpiece_pose


@pytest.mark.parametrize('step', ['open', 'close', 'release', 'reset'])
def test_a2_fault_feedback_stops_without_rephoto(monkeypatch, step):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left')
    scene.state = 'gripper_waiting'
    scene.grasp_photo_ready = False
    scene.gripper_pending = ('left', .060, 'left_a2_' + step, 0.)
    VisionTargets.on_gripper_state(scene, 'left', SimpleNamespace(valid=False))
    assert scene.state == 'fault' and scene.gripper_pending is None
    assert reports[-1][0] == 'rejected' and not sent


@pytest.mark.parametrize('step', ['open', 'release', 'reset'])
def test_a2_non_grasp_steps_require_actual_position(monkeypatch, step):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left')
    scene.gripper_pending = ('left', .070, 'left_a2_' + step, 0.)
    scene.state = 'gripper_waiting'
    VisionTargets.on_gripper_state(scene, 'left', SimpleNamespace(
        valid=True, error_code=0, enabled=True, at_target=False,
        position_m=.02, target_position_m=.02, target_active=True,
        current_limit_reached=True, holding_position=True))
    assert scene.state == 'gripper_waiting' and scene.gripper_pending is not None


@pytest.mark.parametrize('bad_position2', [None, {'x': 0., 'y': 0., 'z': 0.}])
def test_a2_requires_position2_before_any_motion(monkeypatch, bad_position2):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left')
    data = json.loads(payload())
    if bad_position2 is None:
        del data['position2']
    else:
        data['position2'] = bad_position2
    scene.queue = json.dumps(data).encode()
    VisionTargets.tick(scene)
    assert not sent and scene.grasp_photo_ready
    assert reports[-1][0] == 'rejected'


@pytest.mark.parametrize('tilt', [0., 30., 75., 75.001, 90.])
@pytest.mark.parametrize('label', ['无遮挡正面', '无遮挡背面'])
def test_outside_range_routes_by_75_degrees(monkeypatch, tilt, label):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left')
    scene.dry_run = True
    scene.workpiece_range = dict(x_min=.46, x_max=.98, y_min=-.25, y_max=.25)
    data = json.loads(payload(label=label, tilt=tilt))
    data['position2']['x'] = .99
    scene.queue = json.dumps(data).encode()
    VisionTargets.tick(scene)
    assert scene.grasp_photo_ready and not scene.targets and not sent
    assert reports[-1][0] == ('outside_low_ignored' if tilt <= 75. else
                              'outside_high_back_ignored' if label == '无遮挡背面' else
                              'outside_high_front_ignored')


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('second', [False, True])
def test_removed_a3_ignores_target_without_motion_or_rephoto(monkeypatch, side, second):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, side, second)
    scene.workpiece_range = dict(x_min=.46, x_max=.98, y_min=-.25, y_max=.25)
    data = json.loads(payload(side, tilt=80.))
    data['position2']['x'] = .99
    data['position2']['y'] = .3 if side == 'left' else -.3
    scene.queue = json.dumps(data).encode()
    faces, counts = scene.workpiece_faces.copy(), scene.front_grasp_arms.copy()
    state, attachment = scene.state, scene.attached_workpiece
    publications = []
    scene.mqtt.publish = lambda *args, **kwargs: (publications.append((args, kwargs)) or SimpleNamespace(rc=0))
    VisionTargets.tick(scene)
    assert not sent and not scene.targets and scene.gripper_pending is None
    assert scene.state == state and scene.attached_workpiece == attachment
    assert scene.workpiece_faces == faces and scene.front_grasp_arms == counts
    assert scene.grasp_photo_ready
    assert len(publications) == 1
    assert publications[0][0] == ('waitingforphoto', 'no')
    assert publications[0][1] == dict(qos=0, retain=False)
    assert any(event == 'outside_high_front_ignored' for event, _ in reports)


@pytest.mark.parametrize('x,y', [(.46, 0.), (.98, 0.), (.6, -.25), (.6, .25)])
def test_range_boundary_keeps_a1_for_flat_target(monkeypatch, x, y):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left')
    scene.workpiece_range = dict(x_min=.46, x_max=.98, y_min=-.25, y_max=.25)
    scene.dry_run = True
    data = json.loads(payload(tilt=0.))
    data['position2'].update(x=x, y=y)
    scene.queue = json.dumps(data).encode()
    VisionTargets.tick(scene)
    assert scene.grasp_flow == 'A1'


def test_a2_attach_service_cannot_create_a_workpiece(monkeypatch):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left')
    scene.grasp_flow = 'A2'
    result = VisionTargets.attach_workpiece(scene, None, SimpleNamespace())
    assert not result.success and scene.attached_workpiece is None


def test_a2_open_timeout_does_not_request_a_photo(monkeypatch):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left')
    scene.gripper_pending = ('left', 0., 'left_a2_open', 0.)
    scene.state = 'gripper_waiting'
    VisionTargets.tick(scene)
    assert scene.state == 'fault' and not sent
    assert reports[-1][0] == 'rejected'


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('label',['无遮挡正面','无遮挡背面'])
@pytest.mark.parametrize('outside',[False,True])
def test_back_first_handover_still_precedes_second_a2(monkeypatch, side, label, outside):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, side, second=True)
    scene.front_grasp_arms = []
    scene.back_first_arm = side
    scene.attached_workpiece = (side, 0.)
    scene.left_post_grasp_joints = (1.,) * 7
    scene.right_post_grasp_joints = (2.,) * 7
    scene.left_handover_joints = (3.,) * 7
    data=json.loads(payload(side,label=label))
    if outside:
        scene.workpiece_range=dict(x_min=.46,x_max=.98,y_min=-.25,y_max=.25)
        data['position2']['y']=.3 if side=='left' else -.3
    raw=json.dumps(data).encode()
    scene.queue = raw
    VisionTargets.tick(scene)
    assert scene.back_second_payload == raw
    assert [step[0] for step in scene.post_grasp_targets] == [
        'body_zero', 'transfer' if side == 'left' else 'right_transfer']
    assert not sent and scene.state == 'next'


def test_a2_rephoto_publish_failure_stops_after_body_restore(monkeypatch):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left')
    scene.queue = payload()
    scene.mqtt.publish = lambda *args, **kwargs: SimpleNamespace(rc=4)
    VisionTargets.tick(scene)
    for task in range(30):
        advance(VisionTargets, scene, task)
        if scene.state == 'fault':
            break
    assert scene.state == 'fault' and not scene.grasp_photo_ready
    assert reports[-1][0] == 'rejected'
    assert 'MQTT error 4' in reports[-1][1]['reason']


@pytest.mark.parametrize('side', ['left', 'right'])
def test_a2_uses_mqtt_heading_with_vertical_tool_z(monkeypatch, side):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, side)
    scene.allow_tool_z_rotation = True
    scene.queue = payload(side, tilt=60.)
    VisionTargets.tick(scene)
    for task in range(30):
        advance(VisionTargets, scene, task)
        if scene.grasp_photo_ready:
            break
    motions = [message for name, message, *rest in sent
               if name in (side + '_ptp', side + '_pose')]
    assert len(motions) == 8
    for motion in motions:
        assert tuple(getattr(motion.pose.orientation, axis) for axis in 'xyzw') == (1., 0., 0., 0.)
    assert motions[0].pose.position.z == pytest.approx(.82 + .081*math.sin(math.radians(60.)) - .035)
    assert motions[1].pose.position.z == pytest.approx(motions[0].pose.position.z - .10)
    p = [tuple(getattr(m.pose.position, a) for a in 'xyz') for m in motions]
    expected_deltas = [(0.,0.,-.10), (0.,-.08,0.), (0.,0.,.10), (0.,-.04,0.), (0.,0.,-.08), (0.,.06,0.), (0.,0.,.10)]
    for a,b,delta in zip(p,p[1:],expected_deltas):
        assert tuple(y-x for x,y in zip(a,b)) == pytest.approx(delta)


def test_a2_finish_does_not_increment_body_j4(monkeypatch):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left')
    scene.queue = payload()
    VisionTargets.tick(scene)
    for task in range(30):
        advance(VisionTargets, scene, task)
        if scene.grasp_photo_ready:
            break
    assert scene.grasp_photo_ready
    assert not any(name == 'body_joints' for name, *_ in sent)
    assert any(name == 'left_joints' for name, *_ in sent)


def test_vertical_mqtt_is_ignored(monkeypatch):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left')
    VisionTargets.on_message(scene, None, None, SimpleNamespace(
        retain=False, payload=payload(label='竖直')))
    assert scene.queue is None and not sent


@pytest.mark.parametrize('side', ['left', 'right'])
def test_a2_hover_and_arm_use_position2(monkeypatch, side):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, side)
    scene.body_x_mid_forward_threshold_m = .9
    scene.body_x_forward_threshold_m = 1.
    data = json.loads(payload(side))
    data['position2'] = {'x': .71, 'y': -.12 if side == 'left' else .12, 'z': .37}
    scene.queue = json.dumps(data).encode()
    VisionTargets.tick(scene)
    expected_side = 'right' if side == 'left' else 'left'
    assert [target[0] for target in scene.targets] == [expected_side] * 8
    start, end = scene.targets[1][3], scene.targets[2][3]
    assert start[2] == pytest.approx(.37 + .081*math.sin(math.radians(60.)) - .015)
    assert end[2] == pytest.approx(start[2])
    assert start[0] == end[0] == pytest.approx(.71)
    assert start[1] == pytest.approx(data['position2']['y'] + .081*.5 + .01)
    assert end[1] - start[1] == pytest.approx(-.080)





@pytest.mark.parametrize('label', ['有遮挡正面', '有遮挡背面'])
@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('second', [False, True])
@pytest.mark.parametrize('current_hold', [False, True])
def test_occluded_a1_drops_and_rephotos_without_attachment(monkeypatch, label, side, second, current_hold):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, side, second)
    scene.workpiece_range = dict(x_min=.46, x_max=.98, y_min=-.25, y_max=.25)
    counts, faces, attachments = scene.front_grasp_arms.copy(), scene.workpiece_faces.copy(), scene.workpiece_attachments.copy()
    scene.queue = payload(side, label, 60.)
    VisionTargets.tick(scene)
    assert scene.grasp_flow == 'A1' and scene.occluded_grasp
    for task in range(35):
        if scene.state == 'gripper_waiting' and current_hold and scene.gripper_pending[2].endswith('_occluded_grasp'):
            arm, target, step, stamp = scene.gripper_pending
            scene.gripper_pending = arm, target, step, stamp - 1.
            VisionTargets.on_gripper_state(scene, arm, SimpleNamespace(
                valid=True, error_code=0, enabled=True, at_target=False,
                position_m=.030, target_position_m=.030, target_active=True,
                current_limit_reached=True, holding_position=True))
        else:
            advance(VisionTargets, scene, task)
        if scene.grasp_photo_ready:
            break
    assert scene.grasp_photo_ready
    assert scene.state == ('awaiting_second_target' if second else 'idle')
    assert scene.front_grasp_arms == counts and scene.workpiece_faces == faces
    assert scene.workpiece_attachments == attachments
    assert [msg.position_m for name, msg, *rest in sent if name == side + '_gripper'] == [.027, 0.]
    assert [name for name, *_ in sent] == [side+'_ptp', side+'_pose', side+'_gripper',
        side+'_pose', side+'_gripper', side+'_joints', 'body_pose', 'mqtt']
    motions = [msg for name, msg, *rest in sent if name in (side+'_ptp', side+'_pose')]
    approach = tuple(getattr(motions[0].pose.position, axis) for axis in 'xyz')
    retreat = tuple(getattr(motions[2].pose.position, axis) for axis in 'xyz')
    assert retreat == pytest.approx((approach[0], approach[1], approach[2] + .060))
    assert motions[2].pose.orientation == motions[0].pose.orientation
    assert not any(event == 'workpiece_attached' for event, _ in reports)
    assert any(event == 'occluded_completed' for event, _ in reports)


@pytest.mark.parametrize('label', ['有遮挡正面', '有遮挡背面'])
def test_occluded_outside_is_ignored(monkeypatch, label):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left')
    scene.workpiece_range = dict(x_min=.46, x_max=.98, y_min=-.25, y_max=.25)
    data = json.loads(payload(label=label))
    data['position2']['x'] = .99
    scene.queue = json.dumps(data).encode()
    VisionTargets.tick(scene)
    assert [name for name, *_ in sent] == ['mqtt'] and scene.grasp_photo_ready and scene.state == 'idle'
    assert reports[-1][0] == 'occluded_outside_range_ignored'


def test_occluded_release_requires_actual_zero_and_rejects_attachment(monkeypatch):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left')
    scene.occluded_grasp = True
    result = VisionTargets.attach_workpiece(scene, None, SimpleNamespace())
    assert not result.success and scene.attached_workpiece is None
    scene.state = 'gripper_waiting'
    scene.gripper_pending = ('left', 0., 'left_occluded_release', 0.)
    scene.grasp_photo_ready = False
    VisionTargets.on_gripper_state(scene, 'left', SimpleNamespace(
        valid=True, error_code=0, enabled=True, at_target=False,
        position_m=.02, target_position_m=.02, target_active=True,
        current_limit_reached=True, holding_position=True))
    assert scene.gripper_pending is not None and scene.state == 'gripper_waiting'
    assert not sent and not scene.grasp_photo_ready


@pytest.mark.parametrize('side,j6', [('left', -.5), ('right', .5)])
@pytest.mark.parametrize('second', [False, True])
def test_normal_a2_turns_j6_before_gripper_and_arm(monkeypatch, side, j6, second):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, side, second)
    scene.body_pre_grasp_joints = lambda arm: VisionTargets.body_pre_grasp_joints(scene, arm)
    scene.send_body_pre_grasp = lambda arm: VisionTargets.send_body_pre_grasp(scene, arm)
    data = json.loads(payload(side, tilt=60.))
    data['position2']['y'] = .02 if side == 'left' else -.02
    # Keep this torso-order test outside the newly rejected heading sector.
    if side == 'right':
        from test_outside_elbow import orientation
        data['orientation'] = dict(zip('xyzw', orientation(90., 60.)))
    scene.queue = json.dumps(data).encode()
    VisionTargets.tick(scene)
    assert scene.grasp_flow == 'A2'
    assert scene.state == 'waiting' and scene.body_pre_grasp_pending
    assert len(sent) == 1 and sent[0][0] == 'body_joints'
    assert sent[0][1].position == pytest.approx((.1, .2, .3, .4, .5, j6))
    assert scene.gripper_pending is None
    advance(VisionTargets, scene, 1)
    assert scene.body_pre_grasp_used
    advance(VisionTargets, scene, 2)
    assert sent[-1][0] == side + '_gripper' and sent[-1][1].position_m == 0.


def test_normal_a2_no_fresh_joints_does_not_open_or_move_arm(monkeypatch):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left')
    scene.current_body_joints = lambda: None
    scene.body_pre_grasp_joints = lambda arm: VisionTargets.body_pre_grasp_joints(scene, arm)
    scene.send_body_pre_grasp = lambda arm: VisionTargets.send_body_pre_grasp(scene, arm)
    data = json.loads(payload())
    data['position2']['y'] = .02
    scene.queue = json.dumps(data).encode()
    VisionTargets.tick(scene)
    assert not sent
    assert reports[-1][0] == 'rejected'
    assert 'fresh body joint feedback' in reports[-1][1]['reason']


@pytest.mark.parametrize('reject_count', [0,1,2])
def test_a2_push_orientation_retry_locks_path(monkeypatch, reject_count):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left')
    scene.allow_tool_z_rotation = True
    scene.retryable_ik_rejection = VisionTargets.retryable_ik_rejection
    scene.queue = payload()
    VisionTargets.tick(scene)
    advance(VisionTargets, scene, 0)
    advance(VisionTargets, scene, 1)
    assert len(scene.yaw_candidates) == 24
    for attempt in range(reject_count):
        VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
            'state':'rejected','task_id':f'rej-{attempt}','reason':'arm0 IK failed'})))
        advance(VisionTargets, scene, attempt+2)
    approach=sent[-1][1]
    q=tuple(getattr(approach.pose.orientation,a) for a in 'xyzw')
    advance(VisionTargets,scene,20)
    advance(VisionTargets,scene,21)
    push=sent[-1][1]
    assert tuple(getattr(push.pose.orientation,a) for a in 'xyzw') == pytest.approx(q)
    assert push.pose.position.z == pytest.approx(approach.pose.position.z - .10)
    assert push.pose.position.y-approach.pose.position.y == pytest.approx(0.)
    assert push.pose.position.x == pytest.approx(approach.pose.position.x)


@pytest.mark.parametrize('x1,shift', [(.53,-.20),(.5301,0.),(.6999,0.),(.70,.10),(.8199,.10),(.82,.25),(.90,.25)])
@pytest.mark.parametrize('second', [False, True])
def test_a2_body_shift_uses_a1_position1_rules(monkeypatch, x1, shift, second):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left', second)
    scene.dry_run = True
    scene.body_x_forward_threshold_m = .82
    data = json.loads(payload())
    data['position2']['x'] = .99
    data['position2']['x'] = x1
    scene.queue = json.dumps(data).encode()
    VisionTargets.tick(scene)
    assert scene.body_shift_m == pytest.approx(shift)


def test_a2_body_shift_uses_shared_a1_parameters(monkeypatch):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left')
    scene.dry_run = True
    scene.body_x_backward_threshold_m = .4
    scene.body_x_mid_forward_threshold_m = .5
    scene.body_x_forward_threshold_m = .65
    scene.body_x_mid_forward_m = .08
    scene.body_x_forward_m = .18
    scene.queue = payload()
    VisionTargets.tick(scene)
    assert scene.body_shift_m == pytest.approx(.08)


@pytest.mark.parametrize('tilt', [20.,45.,75.])
@pytest.mark.parametrize('sign', [1.,-1.])
def test_high_to_low_geometry_uses_upward_normal(tilt,sign):
    from scene.geometry import high_to_low_push
    q=(sign*math.sin(math.radians(tilt)/2),0.,0.,sign*math.cos(math.radians(tilt)/2))
    start,end=high_to_low_push((.8,.1,.4),q)
    assert start == pytest.approx((.8,.1+.081*math.cos(math.radians(tilt))+.01,.4+.081*math.sin(math.radians(tilt))-.015))
    assert end == pytest.approx((start[0],start[1]-.15,start[2]))


@pytest.mark.parametrize('q', [(0.,0.,0.,1.),(math.sqrt(.5),0.,0.,math.sqrt(.5))])
def test_high_to_low_geometry_rejects_undefined_high_side(q):
    from scene.geometry import high_to_low_push
    with pytest.raises(ValueError,match='high side'):
        high_to_low_push((.8,.1,.4),q)


@pytest.mark.parametrize('yaw', [-150.,-45.,0.,30.,90.,180.])
@pytest.mark.parametrize('tilt', [0.,30.,60.])
def test_vertical_tool_orientation_keeps_mqtt_heading(yaw,tilt):
    from scene.geometry import vertical_tool_orientation, rotate_vector
    yaw_q=(0.,0.,math.sin(math.radians(yaw)/2),math.cos(math.radians(yaw)/2))
    tilt_q=(math.sin(math.radians(tilt)/2),0.,0.,math.cos(math.radians(tilt)/2))
    q=vertical_tool_orientation(quaternion_multiply(yaw_q,tilt_q))
    assert rotate_vector(q,(0.,0.,1.)) == pytest.approx((0.,0.,-1.))
    assert rotate_vector(q,(1.,0.,0.)) == pytest.approx((math.cos(math.radians(yaw)),math.sin(math.radians(yaw)),0.))


def test_vertical_tool_orientation_vertical_x_fallback():
    from scene.geometry import vertical_tool_orientation, rotate_vector
    q=vertical_tool_orientation((0.,math.sqrt(.5),0.,math.sqrt(.5)))
    assert rotate_vector(q,(0.,0.,1.)) == pytest.approx((0.,0.,-1.))

@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('flow', ['A1', 'A2'])
@pytest.mark.parametrize('second', [False, True])
def test_ik_rejection_returns_pre_then_photo(monkeypatch, side, flow, second):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, side)
    scene.allow_tool_z_rotation = False
    scene.retryable_ik_rejection = VisionTargets.retryable_ik_rejection
    scene.queue = payload(side)
    VisionTargets.tick(scene)
    for task in range(5):
        if scene.state == 'waiting':
            break
        advance(VisionTargets, scene, task)
    assert scene.state == 'waiting'
    scene.grasp_flow = flow
    scene.front_grasp_arms = ['right' if side == 'left' else 'left'] if second else []
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'rejected', 'task_id': 'ik-failure',
        'reason': 'arm0 IK failed: -1011; no legal endpoint IK found'})))
    assert [step[0] for step in scene.post_grasp_targets] == [
        side + '_ik_recovery_pre', 'ik_recovery_body_photo']
    assert scene.state == 'next'
    before = len(sent)
    for task in range(10):
        if scene.state not in ('next', 'waiting'):
            break
        if not scene.post_grasp_targets and scene.state == 'next':
            break
        advance(VisionTargets, scene, 100 + task)
    assert [name for name, *_ in sent[before:]] == [side + '_joints', 'body_pose', 'mqtt']
    assert sent[-1] == ('mqtt', ('waitingforphoto', 'no'), {'qos': 0, 'retain': False})
    assert scene.grasp_photo_ready
    assert any(event == 'ik_recovery_completed' for event, _ in reports)
    assert scene.state == ('awaiting_second_target' if second else 'idle')
    scene.queue = None
    VisionTargets.on_message(scene, None, None, SimpleNamespace(
        topic='vs/workpiece/6d_pose', retain=False, payload=payload(side)))
    assert scene.queue == payload(side)

@pytest.mark.parametrize('terminal', ['completed', 'fault'])
def test_empty_result_home_must_finish_before_place(monkeypatch, terminal):
    from unittest.mock import Mock
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left', True)
    place = Mock()
    monkeypatch.setattr(VisionTargets, 'start_place', place)
    scene.state = 'waiting'
    scene.post_grasp_targets = [
        ('empty_body_home','body_joints',[0.]*6,None),
        ('left_empty_home','joints',[1.]*7,None),
        ('right_empty_home','joints',[-1.]*7,None)]
    scene.post_grasp_dual_pending = False
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({'state':terminal,'task_id':'body-home'})))
    place.assert_not_called()
    if terminal == 'fault':
        assert not scene.post_grasp_targets
        return
    assert scene.post_grasp_targets[0][0] == 'left_empty_home'
    scene.state = 'waiting'
    scene.waiting_task_id = None
    scene.post_grasp_dual_pending = True
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({'state':'completed','task_id':'dual-home'})))
    place.assert_called_once_with(scene)
    assert not scene.post_grasp_targets
    assert not sent  # Completion handling sends no gripper commands.


@pytest.mark.parametrize('y,turn', [(-.1001,False),(-.1,True),(0.,True),(.1,True),(.1001,False)])
def test_a2_j6_only_in_position2_y_interval(monkeypatch,y,turn):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left')
    scene.dry_run = True
    data = json.loads(payload())
    data['position1']['y'] = -.2 if y >= 0 else .2
    data['position2']['y'] = y
    scene.queue = json.dumps(data).encode()
    VisionTargets.tick(scene)
    turns = [details for event,details in reports if event == 'body_a2_turn_previewed']
    assert bool(turns) == turn
    if turn:
        assert turns[0]['j6_target_rad'] == (-.5 if y >= 0 else .5)


@pytest.mark.parametrize('source', ['left', 'right'])
def test_empty_back_handover_precedes_home_and_place(monkeypatch, source):
    from unittest.mock import Mock
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, source)
    receiving = 'right' if source == 'left' else 'left'
    scene.state = 'awaiting_second_target'
    scene.attached_workpiece = (source, 0.)
    scene.workpiece_faces[source] = 'back'
    scene.workpiece_attachments[source] = (0., None)
    scene.left_post_grasp_joints = (2.,) * 7
    scene.right_post_grasp_joints = (-2.,) * 7
    scene.right_handover_joints = (-3.,) * 7
    scene.left_handover_joints = (3.,) * 7
    scene.queue = json.dumps(dict.fromkeys(('label','position1','position2','orientation'), 'no')).encode()
    place = Mock()
    monkeypatch.setattr(VisionTargets, 'start_place', place)
    VisionTargets.tick(scene)
    assert [item[0] for item in scene.post_grasp_targets] == [
        'left_return_pre', 'right_return_pre', 'body_zero',
        'transfer' if source == 'left' else 'right_transfer']
    assert scene.back_empty_place_pending
    place.assert_not_called()
    # The existing exchange callbacks update the attachment before retreat completes.
    scene.attached_workpiece = (receiving, 0.)
    scene.workpiece_faces = {source: None, receiving: 'front'}
    scene.post_grasp_targets = [(receiving + '_handover_retreat', 'joints', (0.,)*7, None)]
    scene.state = 'waiting'
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps(
        {'state':'completed','task_id':'exchange-retreat'})))
    assert not scene.back_empty_place_pending
    assert [item[0] for item in scene.post_grasp_targets] == [
        'left_return_pre', 'right_return_pre', 'empty_body_home', 'left_empty_home', 'right_empty_home']
    assert scene.front_grasp_arms == [receiving]
    place.assert_not_called()
    assert not scene.grasp_photo_ready


@pytest.mark.parametrize('second', [False, True])
@pytest.mark.parametrize('label,tilt', [('无遮挡正面',0.),('无遮挡背面',75.),
    ('无遮挡背面',80.),('有遮挡正面',0.),('有遮挡背面',80.)])
def test_ignored_outside_sends_no_without_motion(monkeypatch, second, label, tilt):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left', second)
    scene.workpiece_range = dict(x_min=.46,x_max=.98,y_min=-.25,y_max=.25)
    before = (scene.state, scene.attached_workpiece, scene.workpiece_faces.copy(), scene.front_grasp_arms.copy())
    data = json.loads(payload(label=label,tilt=tilt))
    data['position2']['x'] = .99
    scene.queue = json.dumps(data).encode()
    VisionTargets.tick(scene)
    assert sent == [('mqtt', ('waitingforphoto','no'), dict(qos=0,retain=False))]
    assert scene.grasp_photo_ready and not scene.targets and not scene.post_grasp_targets
    assert (scene.state, scene.attached_workpiece, scene.workpiece_faces, scene.front_grasp_arms) == before


def test_ignored_outside_photo_publish_failure_stops(monkeypatch):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch, 'left')
    scene.workpiece_range = dict(x_min=.46,x_max=.98,y_min=-.25,y_max=.25)
    scene.mqtt.publish = lambda *a, **kw: SimpleNamespace(rc=1)
    data = json.loads(payload(tilt=0.))
    data['position2']['x'] = .99
    scene.queue = json.dumps(data).encode()
    VisionTargets.tick(scene)
    assert scene.state == 'fault' and not scene.grasp_photo_ready and not sent

@pytest.mark.parametrize('drop', [0., .015, .035, .05])
def test_a3_high_side_drop_parameter_reaches_all_targets(monkeypatch, drop):
    node, scene, sent, reports = make_scene(monkeypatch, 'right')
    scene.a3_high_side_drop_m = drop
    scene.queue = payload('right', tilt=60.)
    node.tick(scene)
    data = json.loads(payload('right', tilt=60.))
    high_z = data['position2']['z'] + .081 * math.sin(math.radians(60.))
    heights = [target[3][2] for target in scene.targets]
    assert heights == pytest.approx([high_z-drop+dz for dz in [.1,0.,0.,.1,.1,.02,.02,.12]])

@pytest.mark.parametrize('drop', [-.01, float('nan'), float('inf')])
def test_a3_high_side_drop_rejects_invalid_geometry(drop):
    from scene.geometry import high_to_low_push
    with pytest.raises(ValueError, match='high-side drop'):
        high_to_low_push((.8,.1,.4), (.5,0.,0.,math.sqrt(.75)), high_side_drop=drop)

@pytest.mark.parametrize('side', ['left', 'right'])
def test_ik_recovery_no_publish_failure_keeps_gate_closed(monkeypatch, side):
    node, scene, sent, reports = make_scene(monkeypatch, side)
    scene.state = 'waiting'
    scene.grasp_photo_ready = False
    scene.ik_recovery_wait_state = 'idle'
    scene.post_grasp_targets = [('ik_recovery_body_photo', 'body_pose', (0., 0., .5), (0., 0., 0., 1.))]
    scene.mqtt = SimpleNamespace(publish=lambda *args, **kwargs: SimpleNamespace(rc=4))
    node.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'recovery-photo'})))
    assert scene.state == 'fault' and not scene.grasp_photo_ready
    assert not any(event == 'ik_recovery_completed' for event, _ in reports)
