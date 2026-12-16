import pytest
from gento_control import elbow
from test_tool_tip import model


@pytest.mark.parametrize('arm',[0,1])
def test_high_side_strict_elbow_and_inclusive_two_cm_tip(monkeypatch,arm):
    sign=1. if arm==0 else -1.
    profile={'mode':'a3_high_side','high_side_y_m':sign*.3}
    bound=sign*.27
    monkeypatch.setattr(elbow,'center',lambda *args:[0.,bound,0.])
    assert not elbow.allowed([],model(),arm,sign*.8,profile)
    monkeypatch.setattr(elbow,'center',lambda *args:[0.,bound-sign*.001,0.])
    assert elbow.allowed([],model(),arm,sign*.8,profile)
    monkeypatch.setattr(elbow,'tool_tip',lambda *args:[0.,sign*.32,0.])
    assert elbow.tip_allowed([],model(),arm,sign*.8,.2,profile)
    monkeypatch.setattr(elbow,'tool_tip',lambda *args:[0.,sign*.32001,0.])
    assert not elbow.tip_allowed([],model(),arm,sign*.8,.2,profile)


@pytest.mark.parametrize('arm',[0,1])
def test_unsafe_intermediate_tip_rejects_path(monkeypatch,arm):
    sign=1. if arm==0 else -1.
    profile={'mode':'a3_high_side','high_side_y_m':sign*.3}
    monkeypatch.setattr(elbow,'geometry_points',lambda q,*args:(
        [0.,sign*.26,0.],[0.,sign*(.33 if q[0]==1 else .30),0.]))
    with pytest.raises(ValueError,match='tool-tip Y constraint failed at point 1'):
        elbow.check_path([[0.],[1.],[0.]],model(),arm,sign*.8,.2,profile)


@pytest.mark.parametrize('profile',[{}, {'mode':'other','high_side_y_m':.3},
    {'mode':'a3_high_side','high_side_y_m':float('nan')},
    {'mode':'a3_high_side','high_side_y_m':True}])
def test_invalid_profile_fails_closed(profile):
    with pytest.raises(ValueError):elbow.constraint_reference(.5,profile)


def test_logged_right_hover_fits_two_cm_tip_boundary(monkeypatch):
    profile={'mode':'a3_high_side','high_side_y_m':-.34300180490243876}
    monkeypatch.setattr(elbow,'tool_tip',lambda *args:[.8164592976422167,-.36300080140145446,.47765085646134775])
    assert elbow.tip_limit_y(1,-.3185542940204122,profile)==pytest.approx(-.3630018049024388)
    assert elbow.tip_allowed([],model(),1,-.3185542940204122,.2,profile)
    # This does not establish elbow feasibility or joint-limit feasibility.
