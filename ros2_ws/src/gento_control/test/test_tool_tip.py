import pytest
from gento_control.elbow import (identity, tool_tip, tip_limit_y, tip_allowed,
                                  allowed, check_path, center)


def model(y=0.):
    base=identity();base[1][3]=y*1000.
    return dict(dimensions=[158.6,264.,264.,18.,87.],base=base,scale=.001)


@pytest.mark.parametrize('arm',[0,1])
def test_tool_offset_is_applied_along_rotated_local_z(arm):
    q=[0.]*7;q[6]=-90. if arm==0 else 90.
    sign=1. if arm==0 else -1.
    assert tool_tip(q,model(),0.)[1]==pytest.approx(sign*.087)
    assert tool_tip(q,model(),.20)[1]==pytest.approx(sign*.287)
    p2=sign*.1
    assert allowed(q,model(),arm,p2)  # Elbow is safe and does not move with J7.
    assert tip_allowed(q,model(),arm,p2,0.)  # Flange alone would appear safe.
    assert not tip_allowed(q,model(),arm,p2,.20)


@pytest.mark.parametrize('arm',[0,1])
def test_tool_tip_position2_boundary_is_inclusive(arm):
    sign=1. if arm==0 else -1.
    q=[0.]*7;q[6]=-sign*90.
    p2=sign*.287
    assert tip_limit_y(arm,p2)==pytest.approx(sign*.287)
    assert tip_allowed(q,model(),arm,p2,.20)
    assert not tip_allowed(q,model(sign*.00001),arm,p2,.20)
    # The actual workpiece position is inside the tip boundary.
    assert tip_allowed([0.]*7,model(p2),arm,p2,.20)


@pytest.mark.parametrize('arm',[0,1])
def test_safe_endpoints_do_not_hide_tool_tip_midpath_violation(arm):
    sign=1. if arm==0 else -1.;p2=sign*.1
    bad=[0.]*7;bad[6]=-sign*90.
    assert allowed(bad,model(),arm,p2)
    assert tip_allowed([0.]*7,model(),arm,p2,.20)
    with pytest.raises(ValueError,match='tool-tip Y constraint failed at point 1'):
        check_path([[0.]*7,bad,[0.]*7],model(),arm,p2,.20)
    with pytest.raises(ValueError,match='tool-tip Y constraint failed at point 0'):
        check_path([bad,[0.]*7],model(),arm,p2,.20)


def test_tip_uses_body_frame_rotation_and_reports_both_limits():
    m=model();m['base']=[[0.,0.,1.,0.],[1.,0.,0.,0.],[0.,1.,0.,0.],[0.,0.,0.,1.]]
    assert tool_tip([0.]*7,m,.20)==pytest.approx([.9736,0.,0.])
    info=check_path([[0.]*7],model(),0,.1,.20)
    assert info['limit_y_m']==pytest.approx(.07)
    assert info['tool_tip']['limit_y_m']==pytest.approx(.1)
    assert info['tool_tip']['endpoint_m']==pytest.approx([0.,0.,.9736])


@pytest.mark.parametrize('offset',[None,True,'0.2',float('nan'),float('inf'),1.001])
def test_missing_or_invalid_tool_offset_cannot_disable_tip_check(offset):
    with pytest.raises(ValueError,match='tool_tip_offset_z_m'):
        check_path([],model(),0,.3,offset)

@pytest.mark.parametrize('arm',[0,1])
def test_a1_removed_two_cm_allowance_but_a2_keeps_it(arm):
    sign=1. if arm==0 else -1.
    q=[0.]*7;q[6]=-sign*90.
    p2=sign*.277  # Actual tip is sign*0.287: 1cm beyond the A1 boundary.
    assert allowed(q,model(),arm,p2)
    assert tip_limit_y(arm,p2)==pytest.approx(p2)
    assert not tip_allowed(q,model(),arm,p2,.20)
    with pytest.raises(ValueError,match='tool-tip Y constraint failed at point 0'):
        check_path([q],model(),arm,p2,.20)
    profile={'mode':'a3_high_side','high_side_y_m':p2}
    assert tip_limit_y(arm,p2,profile)==pytest.approx(sign*.297)
    assert tip_allowed(q,model(),arm,p2,.20,profile)
    check_path([q],model(),arm,p2,.20,profile)
