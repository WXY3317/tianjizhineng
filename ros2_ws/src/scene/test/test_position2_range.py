import json
import pytest
from test_outside_elbow import make_scene,orientation,BOUNDS
from test_a2 import payload


def route(monkeypatch,position1,position2,tilt=0.,heading=270.,second=False):
    VisionTargets,scene,sent,reports=make_scene(monkeypatch,'left',second)
    scene.workpiece_range=BOUNDS;scene.dry_run=True
    data=json.loads(payload('left',tilt=tilt))
    data['position1']=dict(zip('xyz',position1))
    data['position2']=dict(zip('xyz',position2))
    data['orientation']=dict(zip('xyzw',orientation(heading,tilt)))
    scene.queue=json.dumps(data).encode()
    VisionTargets.tick(scene)
    return scene,sent,reports


@pytest.mark.parametrize('second',[False,True])
def test_position1_outside_does_not_make_position2_outside(monkeypatch,second):
    scene,sent,reports=route(monkeypatch,(.1,.6,.6),(.7,.15,.5),second=second)
    assert scene.grasp_flow=='A1' and not scene.outside_elbow_grasp and not sent
    assert not any('ignored' in event for event,_ in reports)


@pytest.mark.parametrize('second',[False,True])
def test_position2_outside_x_ignores_even_when_position1_inside(monkeypatch,second):
    scene,sent,reports=route(monkeypatch,(.6,.15,.6),(.99,.15,.5),second=second)
    assert reports[-1][0]=='outside_low_ignored' and not sent
    assert scene.grasp_photo_ready and not scene.targets


@pytest.mark.parametrize('second',[False,True])
def test_special_a1_x_and_y_use_position2_even_when_position1_x_outside(monkeypatch,second):
    scene,_,reports=route(monkeypatch,(.1,.15,.6),(.7,.3,.5),40.,90.,second)
    assert scene.grasp_flow=='A1' and scene.outside_elbow_grasp
    assert any(event=='outside_y_a1_routed' for event,_ in reports)
    # Range selection changes, but A1 torso X translation still uses position1.X.
    assert scene.body_shift_m==pytest.approx(-.20)


def test_position2_x_outside_prevents_special_a1_even_when_position1_qualifies(monkeypatch):
    scene,_,reports=route(monkeypatch,(.7,.3,.6),(.99,.3,.5),40.,90.)
    assert reports[-1][0]=='outside_low_ignored' and not scene.targets


def test_position2_inside_uses_a2_instead_of_position1_outside_exception(monkeypatch):
    scene,_,reports=route(monkeypatch,(.7,.3,.6),(.7,.15,.5),40.,90.)
    assert scene.grasp_flow=='A2' and not scene.outside_elbow_grasp


@pytest.mark.parametrize('x,y',[(.46,-.25),(.46,.25),(.98,-.25),(.98,.25)])
def test_position2_rectangle_includes_all_corners(monkeypatch,x,y):
    scene,_,_=route(monkeypatch,(.1,.6,.6),(x,y,.5))
    assert scene.grasp_flow=='A1' and not scene.outside_elbow_grasp


@pytest.mark.parametrize('position2',[None,{'x':0.,'y':0.,'z':0.}])
def test_missing_or_placeholder_position2_rejects_without_position1_fallback(monkeypatch,position2):
    VisionTargets,scene,sent,reports=make_scene(monkeypatch,'left')
    scene.workpiece_range=BOUNDS
    data=json.loads(payload('left',tilt=0.))
    if position2 is None:del data['position2']
    else:data['position2']=position2
    scene.queue=json.dumps(data).encode()
    VisionTargets.tick(scene)
    assert not sent and not scene.targets and scene.grasp_photo_ready
    assert 'position2' in reports[-1][1]['reason']
