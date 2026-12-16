"""Placement offsets apply once in body_base before attachment compensation."""
import json
from types import SimpleNamespace
import pytest
from test_a2 import make_scene
from scene.geometry import rotate_vector


@pytest.mark.parametrize('side',['left','right'])
@pytest.mark.parametrize('offset',[(0.,0.,0.),(.012,-.023,.034),(-.012,.023,-.034)])
def test_offsets_follow_actual_arm_and_all_cartesian_place_targets(monkeypatch,side,offset):
    cls,scene,sent,reports=make_scene(monkeypatch,side)
    scene.place_side=side
    scene.place_slot=5
    scene.place_target=None
    for arm in ('left','right'):
        values=offset if arm==side else (.7,.8,.9)
        for axis,value in zip('xyz',values):setattr(scene,f'place_{arm}_offset_{axis}_m',value)
    # A tilted flange and non-axial attachment make frame/order mistakes observable.
    q=(0.,.6,0.,.8)
    attachment=(.02,-.03,.20)
    scene.workpiece_attachments={side:(0.,(attachment,(0.,0.,0.,1.)))}
    scene.current_arm_pose=lambda arm:SimpleNamespace(pose=SimpleNamespace(
        position=SimpleNamespace(x=.5,y=.1,z=.8),
        orientation=SimpleNamespace(**dict(zip('xyzw',q)))))
    data={'position1':dict(x=.5,y=.1,z=.6),
          'orientation':dict(zip('xyzw',q))}
    raw=(.5,.1,.6)
    expected=tuple(a+b for a,b in zip(raw,offset))
    for _ in range(2):
        cls.prepare_place_targets(scene,json.dumps(data))
        assert scene.place_target[0]==pytest.approx(expected) # no cumulative offset
        assert scene.place_target[1]==pytest.approx(q)
    assert reports[-1][1]['raw_workpiece_position']==raw
    assert reports[-1][1]['position_offset_m']==offset
    assert scene.place_actions[0]==('body_pose',f'row2_body_place_{side}')
    for kind,height in [('approach',.05),('lower',0.),('retreat',.05)]:
        scene.place_actions=[(kind,side)]
        cls.send_place_next(scene)
        name,msg=sent[-1]
        assert name==side+'_pose'
        flange=(msg.pose.position.x,msg.pose.position.y,msg.pose.position.z)
        actual_q=tuple(getattr(msg.pose.orientation,a) for a in 'xyzw')
        workpiece=tuple(a+b for a,b in zip(flange,rotate_vector(actual_q,attachment)))
        assert workpiece==pytest.approx((expected[0],expected[1],expected[2]+height))
        assert actual_q==pytest.approx(q)
