"""Central heading rejection must preserve the photo wait and held workpieces."""
import json
import pytest
from test_a2 import make_scene, payload
from test_outside_elbow import orientation, BOUNDS


def prepare_case(monkeypatch, side, y, heading, second=False, back=False, tilt=20.):
    cls, scene, sent, reports = make_scene(monkeypatch, side, second)
    scene.workpiece_range = BOUNDS
    if back:
        scene.back_first_arm = side
        scene.front_grasp_arms = []
        scene.attached_workpiece = (side, 0.)
        scene.workpiece_faces = {side: 'back', 'left' if side == 'right' else 'right': None}
    data = json.loads(payload(side, label='无遮挡背面' if back else '无遮挡正面', tilt=tilt))
    data['position1'] = dict(x=.75, y=y, z=.45)
    data['position2'] = dict(x=.75, y=y, z=.35)
    data['orientation'] = dict(zip('xyzw', orientation(heading, tilt)))
    scene.queue = json.dumps(data).encode()
    return cls, scene, sent, reports


@pytest.mark.parametrize('side,heading', [('right',270.),('left',90.),('right',180.),('left',180.),('right',0.),('left',0.)])
@pytest.mark.parametrize('stage', ['first','front_second','back_second'])
@pytest.mark.parametrize('tilt',[20.,40.])
def test_rejected_before_any_motion_or_handover(monkeypatch,side,heading,stage,tilt):
    y = -.01 if side == 'right' else .01
    cls,scene,sent,reports=prepare_case(monkeypatch,side,y,heading,stage!='first',stage=='back_second',tilt)
    old_state,old_held,old_faces=scene.state,scene.attached_workpiece,dict(scene.workpiece_faces)
    cls.tick(scene)
    assert reports[-1][0]=='central_heading_ignored'
    assert reports[-1][1]['arm']==side
    assert scene.state==old_state and scene.grasp_photo_ready
    assert scene.attached_workpiece==old_held and scene.workpiece_faces==old_faces
    assert not scene.targets and not scene.post_grasp_targets
    assert len(sent)==1 and sent[0][0]=='mqtt'
    assert sent[0][1]==('waitingforphoto','no') and sent[0][2]==dict(qos=0,retain=False)


@pytest.mark.parametrize('side,y,heading', [('right',-.05,270.),('left',.05,90.),('right',-.01,90.),('left',.01,270.)])
def test_open_y_boundaries_and_other_heading_pass(monkeypatch,side,y,heading):
    cls,scene,sent,reports=prepare_case(monkeypatch,side,y,heading)
    cls.tick(scene)
    assert not any(event=='central_heading_ignored' for event,_ in reports)
    assert any(event=='grasp_started' for event,_ in reports)


def test_logged_right_second_payload_filtered_before_handover(monkeypatch):
    cls,scene,sent,reports=prepare_case(monkeypatch,'right',.012092076343181685,268.15380797486455,True,True,21.92020380460751)
    cls.tick(scene)
    assert reports[-1][0]=='central_heading_ignored'
    assert scene.state=='awaiting_second_target' and not scene.post_grasp_targets
    # A subsequent allowed heading is still consumed normally, starting handover.
    data=json.loads(payload('right',label='无遮挡背面',tilt=20.))
    data['position1']['y']=.012
    data['orientation']=dict(zip('xyzw',orientation(90.,20.)))
    scene.queue=json.dumps(data).encode()
    scene.right_post_grasp_joints=[0.]*7
    scene.left_handover_joints=[0.]*7
    cls.tick(scene)
    assert reports[-1][0]=='back_handover_queued'


def test_configured_y_and_heading_bounds_are_used(monkeypatch):
    cls,scene,sent,reports=prepare_case(monkeypatch,'right',-.06,120.)
    scene.central_grasp_y_min_m=-.08
    scene.central_grasp_y_max_m=.08
    scene.central_grasp_right_heading_min_deg=100.
    scene.central_grasp_right_heading_max_deg=130.
    cls.tick(scene)
    assert reports[-1][0]=='central_heading_ignored'
    assert len(sent)==1 and sent[0][0]=='mqtt'


def test_zero_xy_projection_has_no_heading_filter(monkeypatch):
    cls,scene,sent,reports=prepare_case(monkeypatch,'left',.01,90.,tilt=0.)
    cls.tick(scene)
    assert not any(event=='central_heading_ignored' for event,_ in reports)
    assert any(event=='grasp_started' for event,_ in reports)
