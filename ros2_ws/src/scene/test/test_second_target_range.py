import json
from types import SimpleNamespace

import pytest
from test_a2 import make_scene, payload


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('flow', ['A1', 'A2'])
@pytest.mark.parametrize('back', [False, True])
def test_second_out_of_range_preserves_hold_and_accepts_next(monkeypatch, side, flow, back):
    node, scene, sent, reports = make_scene(monkeypatch, side, second=True)
    if back:
        scene.left_post_grasp_joints = (0.,) * 7
        scene.right_post_grasp_joints = (0.,) * 7
        scene.left_handover_joints = (0.,) * 7
        scene.front_grasp_arms = []
        scene.back_first_arm = side
        scene.attached_workpiece = (side, 0.)
        scene.workpiece_faces = {side: 'back', 'right' if side == 'left' else 'left': None}
    held = scene.attached_workpiece
    faces = dict(scene.workpiece_faces)
    attachments = dict(scene.workpiece_attachments)
    tilt = 0. if flow == 'A1' else 60.
    data = json.loads(payload(side, tilt=tilt))
    y = .05 if side == 'right' else -.050001
    for key in ('position1', 'position2'):
        data[key]['y'] = y
    scene.queue = json.dumps(data).encode()
    scene.auto_cycle_active = True
    node.tick(scene)
    assert sent == [('mqtt', ('waitingforphoto', 'no'), {'qos': 0, 'retain': False})]
    assert scene.state == 'awaiting_second_target' and scene.grasp_photo_ready
    assert not scene.targets and not scene.post_grasp_targets
    assert scene.attached_workpiece == held and scene.workpiece_faces == faces
    assert scene.workpiece_attachments == attachments and scene.auto_cycle_active
    assert not getattr(scene, 'second_grasp_skipped', False)
    assert getattr(scene, 'back_second_payload', None) is None
    assert reports[-1][0] == 'second_target_out_of_range_ignored'
    # A later target is accepted by the real MQTT callback and can start preparation.
    for key in ('position1', 'position2'):
        data[key]['y'] = -.15 if side == 'right' else .15
    valid = json.dumps(data).encode()
    node.on_message(scene, None, None, SimpleNamespace(
        topic='vs/workpiece/6d_pose', retain=False, payload=valid))
    assert scene.queue == valid
    node.tick(scene)
    assert scene.state != 'awaiting_second_target'


def test_second_out_of_range_no_publish_failure_stops(monkeypatch):
    node, scene, sent, reports = make_scene(monkeypatch, 'right', second=True)
    data = json.loads(payload('right', tilt=0.))
    for key in ('position1', 'position2'):
        data[key]['y'] = .06
    scene.queue = json.dumps(data).encode()
    scene.mqtt.publish = lambda *args, **kwargs: SimpleNamespace(rc=4)
    node.tick(scene)
    assert scene.state == 'fault' and not scene.grasp_photo_ready
    assert not scene.targets and not scene.post_grasp_targets
