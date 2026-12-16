import json
import math
import time
from types import SimpleNamespace
import pytest
from scene.workpiece_range import outside_y_a1
from test_a2 import make_scene as base_scene, payload


def make_scene(*args, **kwargs):
    result = base_scene(*args, **kwargs)
    result[1].get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(
        to_msg=lambda: SimpleNamespace(sec=1, nanosec=0)))
    return result

BOUNDS = dict(x_min=.46, x_max=.98, y_min=-.25, y_max=.25)


def orientation(heading, tilt=45., down=False):
    h = math.radians(heading); half = math.radians(180.-tilt if down else tilt)/2
    return (-math.sin(h)*math.sin(half), math.cos(h)*math.sin(half), 0., math.cos(half))


@pytest.mark.parametrize('y,heading,expected', [
    (-.3,182.,True),(-.3,358.,True),(-.3,181.999,False),(-.3,358.001,False),
    (.3,2.,True),(.3,178.,True),(.3,1.999,False),(.3,178.001,False),
    (-.25,270.,False),(.25,90.,False),(-.3,90.,False),(.3,270.,False)])
@pytest.mark.parametrize('down', [False, True])
def test_y_and_heading_boundaries(y, heading, expected, down):
    assert outside_y_a1((.7,y,.4), orientation(heading,down=down), BOUNDS,45.) is expected


@pytest.mark.parametrize('x,tilt,expected', [(.46,45.,True),(.98,45.,True),
    (.45999,30.,False),(.98001,30.,False),(.7,45.001,False),(.7,0.,False)])
def test_x_tilt_and_flat_degeneracy(x,tilt,expected):
    assert outside_y_a1((x,-.3,.4),orientation(270.,tilt),BOUNDS,tilt) is expected


@pytest.mark.parametrize('side', ['left','right'])
@pytest.mark.parametrize('second', [False,True])
@pytest.mark.parametrize('label', ['无遮挡正面','无遮挡背面','有遮挡正面','有遮挡背面'])
def test_exception_routes_a1_with_same_side_and_constrained_publishers(monkeypatch,side,second,label):
    VisionTargets, scene, sent, reports = make_scene(monkeypatch,side,second)
    scene.workpiece_range = BOUNDS
    scene.elbow_ptp_publishers = {arm: SimpleNamespace(get_subscription_count=lambda:1,
        publish=lambda msg,a=arm:sent.append((a+'_elbow_ptp',msg))) for arm in ('left','right')}
    scene.elbow_target_publishers = {arm: SimpleNamespace(get_subscription_count=lambda:1,
        publish=lambda msg,a=arm:sent.append((a+'_elbow_line',msg))) for arm in ('left','right')}
    data = json.loads(payload(side,label=label,tilt=40.))
    y = .3 if side=='left' else -.3
    data['position1']['y']=y
    position2_y=.41 if side=='left' else -.42
    data['position2']['y']=position2_y
    data['orientation'] = dict(zip('xyzw',orientation(90. if side=='left' else 270.,40.)))
    scene.queue = json.dumps(data).encode()
    VisionTargets.tick(scene)
    assert scene.grasp_flow=='A1' and scene.outside_elbow_grasp
    assert scene.targets[0][0]==side
    assert not scene.outside_low_grasp
    # The configured same-side joint waypoint must complete before position1.
    VisionTargets.send_next(scene)
    assert sent[-1][0] == side+'_joints'
    assert list(sent[-1][1].position) == list(scene.arm_positions[f'outside_grasp_{side}', side])
    assert scene.outside_grasp_pending and not scene.outside_grasp_done
    count = len(sent)
    VisionTargets.send_next(scene)
    assert len(sent) == count
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state':'running','task_id':'outside-preset'})))
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state':'completed','task_id':'unrelated-task'})))
    assert scene.outside_grasp_pending and not scene.outside_grasp_done
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state':'completed','task_id':'outside-preset'})))
    assert scene.outside_grasp_done and not scene.outside_grasp_pending
    assert scene.target_index == 0 and scene.state == 'next'
    # send_next itself must select the constrained transport for both A1 stages.
    scene.target_index=0; scene.yaw_candidates=None;scene.restore_mode=False
    VisionTargets.send_next(scene)
    assert sent[-1][0]==side+'_elbow_ptp'
    assert json.loads(sent[-1][1].data)['position2_y_m'] == position2_y
    assert json.loads(sent[-1][1].data)['tool_tip_offset_z_m'] == scene.tool_tip_offset_z_m
    scene.target_index=1;scene.yaw_candidates=None;scene.position1_solution=(0.,scene.targets[0][2])
    VisionTargets.send_next(scene)
    assert sent[-1][0]==side+'_elbow_line'
    assert json.loads(sent[-1][1].data)['position2_y_m'] == position2_y
    assert json.loads(sent[-1][1].data)['tool_tip_offset_z_m'] == scene.tool_tip_offset_z_m
    scene.post_grasp_targets=[(side+'_occluded_retreat' if label.startswith('有遮挡') else side+'_retreat',
                              'cartesian',(.6,y,.5),(0.,0.,0.,1.))]
    VisionTargets.send_post_grasp_next(scene)
    assert sent[-1][0]==side+'_elbow_line'
    assert json.loads(sent[-1][1].data)['position2_y_m'] == position2_y
    assert json.loads(sent[-1][1].data)['tool_tip_offset_z_m'] == scene.tool_tip_offset_z_m


def test_user_example_is_exception():
    q=(.29550326819901157,.8868410164118067,-.32126861182218125,.15158268090789845)
    assert outside_y_a1((.883263158449324,-.31933381883240836,.3345509386033749),q,BOUNDS,41.6155098349)


def test_user_back_example_position2_now_enables_exception():
    q=(.9650491092098656,-.02390924279361273,.00905391242700637,.26081907827466266)
    assert outside_y_a1((.89966094059958,-.29213866946060807,.3526042252655667),q,BOUNDS,30.2559858115)


def test_later_normal_target_clears_constraint_scope(monkeypatch):
    VisionTargets,scene,_,_=make_scene(monkeypatch,'right')
    scene.workpiece_range=BOUNDS;scene.outside_elbow_grasp=True;scene.dry_run=True
    scene.queue=payload('right',tilt=10.)
    VisionTargets.tick(scene)
    assert not scene.outside_elbow_grasp


def queue_outside(scene,side):
    data=json.loads(payload(side,tilt=40.))
    y=.3 if side=='left' else -.3
    data['position1']['y']=y;data['position2']['y']=y
    data['orientation']=dict(zip('xyzw',orientation(90. if side=='left' else 270.,40.)))
    scene.queue=json.dumps(data).encode()
    scene.workpiece_range=BOUNDS


@pytest.mark.parametrize('side',['left','right'])
@pytest.mark.parametrize('state',['rejected','fault','stopped'])
def test_outside_preset_failure_never_sends_cartesian_goal(monkeypatch,side,state):
    VisionTargets,scene,sent,reports=make_scene(monkeypatch,side)
    queue_outside(scene,side);VisionTargets.tick(scene)
    VisionTargets.send_next(scene)
    assert sent[-1][0]==side+'_joints'
    count=len(sent)
    VisionTargets.on_control_status(scene,SimpleNamespace(data=json.dumps({
        'state':state,'task_id':'outside-fail','reason':'test failure'})))
    assert scene.state=='fault' and not scene.targets and not scene.outside_grasp_pending
    VisionTargets.tick(scene)
    assert len(sent)==count


@pytest.mark.parametrize('side',['left','right'])
def test_missing_outside_preset_rejects_before_body_or_arm_motion(monkeypatch,side):
    VisionTargets,scene,sent,reports=make_scene(monkeypatch,side)
    queue_outside(scene,side)
    del scene.arm_positions[f'outside_grasp_{side}',side]
    VisionTargets.tick(scene)
    assert not sent and scene.state=='idle'
    assert 'Missing' in reports[-1][1]['reason']


@pytest.mark.parametrize('side',['left','right'])
def test_outside_preset_dryrun_previews_without_motion(monkeypatch,side):
    VisionTargets,scene,sent,reports=make_scene(monkeypatch,side)
    queue_outside(scene,side);scene.dry_run=True
    VisionTargets.tick(scene)
    assert not sent and not scene.outside_grasp_pending
    preview=next(details for event,details in reports if event=='outside_grasp_previewed')
    assert preview['preset']==f'outside_grasp_{side}' and preview['arm']==side


@pytest.mark.parametrize('side',['left','right'])
def test_missing_joint_subscriber_never_starts_body_preparation(monkeypatch,side):
    VisionTargets,scene,sent,reports=make_scene(monkeypatch,side)
    queue_outside(scene,side)
    scene.joint_publishers[side].get_subscription_count=lambda:0
    VisionTargets.tick(scene)
    assert not sent and scene.state=='idle'
    assert 'joint subscriber' in reports[-1][1]['reason']


@pytest.mark.parametrize('side',['left','right'])
def test_body_shift_then_outside_preset_then_position1_order(monkeypatch,side):
    VisionTargets,scene,sent,reports=make_scene(monkeypatch,side)
    queue_outside(scene,side)
    data=json.loads(scene.queue)
    data['position1']['x']=.85
    scene.queue=json.dumps(data).encode()
    scene.elbow_ptp_publishers={a:SimpleNamespace(get_subscription_count=lambda:1,
        publish=lambda msg,a=a:sent.append((a+'_elbow_ptp',msg))) for a in ('left','right')}
    scene.send_body_shift=lambda:VisionTargets.send_body_shift(scene)
    scene.body_pose_feedback=(scene.current_arm_pose(side),time.monotonic())
    VisionTargets.tick(scene)
    assert sent[-1][0]=='body_pose'
    assert scene.body_shift_pending and not scene.outside_grasp_pending
    def complete(task):
        VisionTargets.on_control_status(scene,SimpleNamespace(data=json.dumps({'state':'completed','task_id':task})))
        scene.next_at=0.
        VisionTargets.tick(scene)
    complete('body-shift')
    assert sent[-1][0]==side+'_joints'
    assert scene.outside_grasp_pending and not scene.body_shift_pending
    complete('outside-joints')
    assert sent[-1][0]==side+'_elbow_ptp'
    assert scene.outside_grasp_done
    assert [name for name,*_ in sent]==['body_pose',side+'_joints',side+'_elbow_ptp']


@pytest.mark.parametrize('position2',[None,{'x':0.,'y':0.,'z':0.}])
def test_outside_a1_requires_real_position2_before_motion(monkeypatch,position2):
    VisionTargets,scene,sent,reports=make_scene(monkeypatch,'right')
    queue_outside(scene,'right');data=json.loads(scene.queue)
    if position2 is None:del data['position2']
    else:data['position2']=position2
    scene.queue=json.dumps(data).encode()
    VisionTargets.tick(scene)
    assert not sent and not scene.targets
    assert 'position2' in reports[-1][1]['reason']


@pytest.mark.parametrize('heading,expected', [
    (357.999, False), (358., True), (359., True), (0., True),
    (1.70, True), (182., True), (182.001, False),
])
@pytest.mark.parametrize('side', [1, -1])
def test_mirrored_y_heading_wrap(heading, expected, side):
    assert outside_y_a1(
        (.7, side * .3, .4), orientation(side * heading), BOUNDS, 40., threshold_deg=40.,
        positive_y_heading_min_deg=-2., positive_y_heading_max_deg=182.,
    ) is expected
