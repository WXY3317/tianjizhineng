import json
import math
from types import SimpleNamespace
import pytest
from test_a2 import make_scene, payload, advance


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('second', [False, True])
@pytest.mark.parametrize('inset', [.010, .015])
@pytest.mark.parametrize('label,diameter',[('无遮挡正面',.162),('无遮挡背面',.080),('无遮挡背面',.100)])
def test_a3_high_inclination_line_j7_and_rephoto(monkeypatch, side, second, inset, label, diameter):
    node, scene, sent, reports = make_scene(monkeypatch, side, second)
    scene.workpiece_range = dict(x_min=.46, x_max=.98, y_min=-.25, y_max=.25)
    scene.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(
        to_msg=lambda: SimpleNamespace(sec=1, nanosec=0)))
    def publisher(name):
        return SimpleNamespace(get_subscription_count=lambda: 1,
                               publish=lambda msg: sent.append((name, msg)))
    scene.elbow_target_publishers = {s: publisher(s+'_constrained_line') for s in ('left','right')}
    scene.elbow_joint_publishers = {s: publisher(s+'_constrained_joints') for s in ('left','right')}
    scene.a3_high_side_inset_m = inset
    scene.a3_back_diameter_m = diameter
    scene.a2_push_outside_m = .25  # Ordinary A2 offset must not affect the real edge.
    actual_q = (0., math.sin(.3), 0., math.cos(.3))
    scene.current_arm_pose = lambda _: SimpleNamespace(pose=SimpleNamespace(
        position=SimpleNamespace(x=.65,y=-.24,z=.66),
        orientation=SimpleNamespace(**dict(zip('xyzw',
            (0.,0.,0.,1.) if getattr(scene,'a3_stage',None)=='descend' else actual_q)))))
    feedback_joints = (.21, .32, .43, -.54, .65, -.76, .87)
    scene.current_arm_joints = lambda _: feedback_joints
    data = json.loads(payload(side, label=label, tilt=60.))
    data['position2']['y'] = .3 if side == 'left' else -.3
    scene.queue = json.dumps(data).encode()
    faces = scene.workpiece_faces.copy()
    counts = scene.front_grasp_arms.copy()
    attachments = scene.workpiece_attachments.copy()
    node.tick(scene)
    assert scene.grasp_flow == 'A3' and scene.a3_grasp
    assert not scene.outside_elbow_grasp
    assert next(d for event,d in reports if event=='grasp_started')['flow']=='A3'
    assert next(d for event,d in reports if event=='outside_y_a3_routed')['flow']=='A3'
    assert len(sent)==1 and sent[0][0]==side+'_joints'
    assert not scene.a3_motion_pending
    for task in range(50):
        advance(node, scene, task)
        if scene.grasp_photo_ready:
            break
    commands = [(name, json.loads(msg.data)) for name,msg,*_ in sent if '_constrained_' in name]
    assert len(commands) == 3
    # Original quaternion tilts about +X: high-side horizontal direction is +Y.
    high_y = data['position2']['y'] + diameter/2. * math.cos(math.radians(60.))
    for name, command in commands:
        assert name.startswith(side)
        assert command['position2_y_m'] == data['position2']['y']
        assert command['y_constraint'] == {'mode':'a3_high_side','high_side_y_m':pytest.approx(high_y)}
    assert [name.endswith('_line') for name,_ in commands] == [True, True, False]
    line, descent, joint = [command for _,command in commands]
    assert line['orientation'] == pytest.approx(actual_q)
    from scene.geometry import rotate_vector
    offset = rotate_vector(actual_q, (0.,0.,.2))
    tip_target = (.6, high_y-(inset if label=='无遮挡正面' else 0.),
                  .5 + diameter/2.*math.sin(math.radians(60.)) + .03)
    assert line['position'] == pytest.approx([v-d for v,d in zip(tip_target,offset)])
    assert descent['orientation'] == pytest.approx(line['orientation'])
    assert descent['position'] == pytest.approx([line['position'][0],line['position'][1],line['position'][2]-.03])
    assert joint['joints_rad'] == list(feedback_joints[:6]) + [0.]
    assert joint['name'] == [f'{side}_joint_{i}' for i in range(1,8)]
    assert not any(event=='retrying_orientation' for event,_ in reports)
    assert not any(event=='a2_push_planned' for event,_ in reports)
    # Return/rephoto only after J7 completion, while preserving held pieces/counts.
    stages = [event for event,_ in reports]
    assert stages.index('outside_a3_translation_completed') < stages.index('outside_a3_descent_completed')
    assert stages.index('outside_a3_descent_completed') < stages.index('outside_a3_j7_completed')
    assert stages.index('outside_a3_j7_completed') < stages.index('a3_completed')
    assert [msg.position_m for name,msg,*_ in sent if name==side+'_gripper'] == [0.,0.]
    assert [args for name,args,*_ in sent if name=='mqtt'] == [('waitingforphoto','grasp')]

    assert scene.workpiece_faces == faces and scene.grasp_photo_ready
    assert scene.front_grasp_arms == counts and scene.workpiece_attachments == attachments
    preset = scene.arm_positions[f'outside_grasp_{side}_high_inclination', side]
    waypoints = [(i, msg) for i, (name, msg, *_) in enumerate(sent)
                 if name == side+'_joints' and tuple(msg.position) == tuple(preset)]
    assert len(waypoints) == 1
    first_motion = next(i for i, (name, *_) in enumerate(sent) if '_constrained_' in name)
    assert waypoints[0][0] < first_motion
    assert scene.outside_grasp_done



@pytest.mark.parametrize('x,y,tilt,label,expected', [
    (.6,.3,90.,'无遮挡背面',True), (.46,.3,45.001,'无遮挡背面',True),
    (.98,-.3,80.,'无遮挡背面',True), (.6,.3,45.,'无遮挡背面',False),
    (.99,.3,60.,'无遮挡背面',False), (.45,.3,60.,'无遮挡背面',False),
    (.6,.25,60.,'无遮挡背面',False), (.6,-.25,60.,'无遮挡背面',False),
    (.6,.3,90.,'无遮挡正面',True), (.46,.3,45.001,'无遮挡正面',True), (.98,-.3,80.,'无遮挡正面',True),
    (.6,.3,45.,'无遮挡正面',False), (.99,.3,60.,'无遮挡正面',False),
    (.45,.3,60.,'无遮挡正面',False), (.6,.25,60.,'无遮挡正面',False),
    (.6,-.25,60.,'无遮挡正面',False), (.6,.3,60.,'无遮挡背面',True),
    (.6,.3,60.,'有遮挡正面',False), (.6,-.3,60.,'有遮挡背面',False)])
def test_a3_routing_uses_original_position2_and_label(monkeypatch,x,y,tilt,label,expected):
    node,scene,sent,reports=make_scene(monkeypatch,'left')
    scene.dry_run=True
    scene.workpiece_range=dict(x_min=.46,x_max=.98,y_min=-.25,y_max=.25)
    data=json.loads(payload(tilt=tilt,label=label));data['position2'].update(x=x,y=y)
    data['position1'].update(x=1.5,y=-1.)
    scene.queue=json.dumps(data).encode();node.tick(scene)
    assert any(event=='outside_y_a3_routed' for event,_ in reports) == expected
    if expected:
        assert not any(event=='previewed' for event,_ in reports)
        assert any(event=='outside_a3_previewed' and details['motion_mode']=='line' for event,details in reports)
    assert not sent


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('failure', ['rejected', 'fault', 'stopped'])
@pytest.mark.parametrize('label',['无遮挡正面','无遮挡背面'])
def test_a3_preset_failure_prevents_push(monkeypatch, side, failure, label):
    node,scene,sent,reports=make_scene(monkeypatch,side)
    scene.workpiece_range=dict(x_min=.46,x_max=.98,y_min=-.25,y_max=.25)
    data=json.loads(payload(side,label=label,tilt=60.));data['position2']['y']=.3 if side=='left' else -.3
    scene.queue=json.dumps(data).encode();node.tick(scene)
    assert scene.outside_grasp_pending and scene.state=='waiting'
    assert len(sent)==1 and sent[0][0]==side+'_joints'
    node.on_control_status(scene,SimpleNamespace(data=json.dumps(
        {'state':failure,'task_id':'outside-a2-preset-failure','reason':'test rejection'})))
    assert not scene.targets and not scene.outside_grasp_pending
    assert not scene.outside_grasp_done and len(sent)==1


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('label',['无遮挡正面','无遮挡背面'])
def test_missing_a3_preset_rejects_before_motion(monkeypatch,side,label):
    node,scene,sent,reports=make_scene(monkeypatch,side)
    scene.workpiece_range=dict(x_min=.46,x_max=.98,y_min=-.25,y_max=.25)
    del scene.arm_positions[f'outside_grasp_{side}_high_inclination',side]
    data=json.loads(payload(side,label=label,tilt=60.));data['position2']['y']=.3 if side=='left' else -.3
    scene.queue=json.dumps(data).encode();node.tick(scene)
    assert not sent and reports[-1][0]=='rejected'
    assert 'preset' in reports[-1][1]['reason']


@pytest.mark.parametrize('side',['left','right'])
@pytest.mark.parametrize('stage',['translate','descend','zero_j7'])
@pytest.mark.parametrize('failure',['rejected','fault','stopped'])
def test_a3_failure_stops_without_j7_or_rephoto(monkeypatch,side,stage,failure):
    node,scene,sent,reports=make_scene(monkeypatch,side)
    scene.a3_motion_pending=True
    scene.a3_grasp=True
    scene.a3_stage=stage
    scene.targets=[(side,(0.,0.,0.),(0.,0.,0.,1.),(0.,0.,0.))]
    scene.state='waiting'
    node.on_control_status(scene,SimpleNamespace(data=json.dumps(
        {'state':failure,'task_id':'failed-fixed-motion','reason':'constraint rejected'})))
    assert scene.state=='fault' and not scene.targets
    assert not scene.a3_motion_pending and not sent
    assert not scene.post_grasp_targets


@pytest.mark.parametrize('stage',['translate','descend','zero_j7'])
def test_a3_requires_fresh_feedback_for_each_stage(monkeypatch,stage):
    node,scene,sent,reports=make_scene(monkeypatch,'right')
    scene.targets=[('right',(0.,0.,0.),(0.,0.,0.,1.),(.6,-.3,.5))]
    scene.a3_stage=stage
    scene.current_arm_pose=lambda _:None
    scene.current_arm_joints=lambda _:None
    with pytest.raises(ValueError,match='fresh'):
        node.send_a3_next(scene)
    assert not sent


@pytest.mark.parametrize('side',['left','right'])
@pytest.mark.parametrize('second',[False,True])
@pytest.mark.parametrize('x,shift',[(.53,-.20),(.699999,0.),(.70,.10),(.82,.10),
                                  (.84,.10),(.840001,.25),(.90,.25)])
def test_only_outside_high_inclination_uses_70_to_84_inclusive(monkeypatch,side,second,x,shift):
    node,scene,sent,reports=make_scene(monkeypatch,side,second)
    scene.dry_run=True
    scene.workpiece_range=dict(x_min=.46,x_max=.98,y_min=-.25,y_max=.25)
    scene.body_x_forward_threshold_m=.82
    data=json.loads(payload(side,tilt=60.))
    data['position2'].update(x=x,y=.3 if side=='left' else -.3)
    data['position1']['x']=.95  # The boundary must use original position2.X.
    scene.queue=json.dumps(data).encode();node.tick(scene)
    assert scene.a3_grasp and scene.body_shift_m==pytest.approx(shift)
    assert not sent


@pytest.mark.parametrize('tilt',[0.,60.])
def test_inside_a1_a2_keep_original_82cm_forward_boundary(monkeypatch,tilt):
    node,scene,sent,reports=make_scene(monkeypatch,'left')
    scene.dry_run=True
    scene.workpiece_range=dict(x_min=.46,x_max=.98,y_min=-.25,y_max=.25)
    scene.body_x_forward_threshold_m=.82
    data=json.loads(payload(tilt=tilt))
    data['position1']['x']=.83;data['position2']['x']=.83
    scene.queue=json.dumps(data).encode();node.tick(scene)
    assert not scene.a3_grasp and scene.body_shift_m==pytest.approx(.25)
    assert not sent


def test_outside_x_boundaries_can_be_configured_without_changing_shared_bounds(monkeypatch):
    node,scene,sent,reports=make_scene(monkeypatch,'right')
    scene.dry_run=True
    scene.workpiece_range=dict(x_min=.46,x_max=.98,y_min=-.25,y_max=.25)
    scene.body_x_forward_threshold_m=.82
    scene.a3_body_x_mid_threshold_m=.72
    scene.a3_body_x_forward_threshold_m=.87
    data=json.loads(payload('right',tilt=60.));data['position2'].update(x=.85,y=-.3)
    scene.queue=json.dumps(data).encode();node.tick(scene)
    assert scene.a3_grasp and scene.body_shift_m==pytest.approx(.1)


@pytest.mark.parametrize('x,shift',[(.83,.10),(.84,.10),(.840001,.25)])
def test_outside_back_reuses_high_inclination_body_x_rule(monkeypatch,x,shift):
    node,scene,sent,reports=make_scene(monkeypatch,'right')
    scene.dry_run=True
    scene.workpiece_range=dict(x_min=.46,x_max=.98,y_min=-.25,y_max=.25)
    data=json.loads(payload('right',label='无遮挡背面',tilt=60.))
    data['position2'].update(x=x,y=-.3)
    scene.queue=json.dumps(data).encode();node.tick(scene)
    assert scene.a3_grasp and scene.body_shift_m==pytest.approx(shift)
    routed=next(d for event,d in reports if event=='outside_y_a3_routed')
    assert routed['label']=='无遮挡背面' and routed['diameter_m']==.080
    assert not sent


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('stage', ['translate', 'descend', 'zero_j7'])
@pytest.mark.parametrize('second', [False, True])
@pytest.mark.parametrize('saw_motion', [False, True])
def test_a3_ik_recovery_only_before_execution(monkeypatch, side, stage, second, saw_motion):
    node, scene, sent, reports = make_scene(monkeypatch, side, second)
    scene.a3_motion_pending = True
    scene.a3_stage = stage
    scene.saw_motion = saw_motion
    scene.a2_wait_state = 'awaiting_second_target' if second else 'idle'
    scene.targets = [(side, None, None, None)]
    scene.state = 'waiting'
    attachments = dict(scene.workpiece_attachments)
    node.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'rejected', 'task_id': 'no-ik',
        'reason': 'Cartesian IK point 115/229, path=50.409%: arm0 no legal IK'})))
    assert not scene.targets and not scene.a3_motion_pending
    assert not sent and scene.workpiece_attachments == attachments
    if not saw_motion and stage != 'zero_j7':
        assert scene.state == 'next'
        assert [step[0] for step in scene.post_grasp_targets] == [
            side + '_ik_recovery_pre', 'ik_recovery_body_photo']
        assert scene.post_grasp_targets[0][2] == scene.arm_positions['pre', side]
        assert scene.ik_recovery_wait_state == scene.a2_wait_state
        assert not scene.grasp_photo_ready
        assert reports[-1][0] == 'ik_recovery_started'
        advance(node, scene, 'recovery-pre-send')
        assert sent[-1][0] == side + '_joints'
        assert not any(item[0] == 'body_pose' for item in sent)
        advance(node, scene, 'recovery-pre-complete')
        advance(node, scene, 'recovery-body-send')
        assert sent[-1][0] == 'body_pose'
        advance(node, scene, 'recovery-body-complete')
        assert scene.state == scene.a2_wait_state
        assert not scene.post_grasp_targets
        assert sent[-1] == ('mqtt', ('waitingforphoto', 'no'), {'qos': 0, 'retain': False})
        assert scene.grasp_photo_ready
        assert scene.workpiece_attachments == attachments
    else:
        assert scene.state == 'fault'
        assert not scene.post_grasp_targets


@pytest.mark.parametrize('side',['left','right'])
def test_a3_never_attaches_even_via_manual_attach_service(monkeypatch,side):
    node,scene,sent,reports=make_scene(monkeypatch,side)
    scene.grasp_flow='A3'
    response=SimpleNamespace(success=None,message=None)
    result=node.attach_workpiece(scene,None,response)
    assert result is response and not response.success
    assert 'does not attach' in response.message
    assert not sent and not scene.workpiece_attachments
