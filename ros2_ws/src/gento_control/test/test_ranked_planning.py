import math
from types import SimpleNamespace
import pytest
from gento_control.a1_ranking import rank_candidates, score_path, validate_candidates
from gento_control.elbow import identity


def candidates():
    return [dict(yaw_deg=0.,orientation=[0.,0.,0.,1.],matrix=0),
            dict(yaw_deg=15.,orientation=[0.,0.,math.sin(math.pi/24),math.cos(math.pi/24)],matrix=1)]


def planner(paths, invalid=()):
    calls=[]
    def plan(arm,matrix):
        calls.append(matrix)
        if isinstance(paths[matrix],Exception):raise paths[matrix]
        return {arm:paths[matrix]},{}
    def check(plans, samples=None):
        if plans[0][-1][0] in invalid:raise ValueError('unsafe candidate trajectory')
    p=SimpleNamespace(check_cancel=lambda:None,pose_ptp=plan,validate_elbow=check,
        elbow_model=None,elbow_position2_y_m=None,tool_tip_offset_z_m=.2,
        snapshot={'joints':[[0.]*7]*2},limits=[[(-180.,180.)]*7]*2)
    return p,calls


def path(value):return [[0.]*7,[value]+[0.]*6]


def test_compares_all_feasible_candidates_instead_of_taking_first():
    p,calls=planner([path(100.),path(10.)])
    plans,_,info=rank_candidates(p,0,candidates())
    assert calls==[0,1] and plans[0][-1][0]==10.
    assert info['a1_choice']['yaw_deg']==15. and info['a1_search_complete']
    assert len(info['a1_candidates'])==2


def test_unsafe_short_path_cannot_win_on_score():
    p,calls=planner([path(1.),path(20.)],invalid=(1.,))
    plans,_,info=rank_candidates(p,0,candidates())
    assert calls==[0,1] and plans[0][-1][0]==20.
    assert 'rejected' in info['a1_candidates'][0]


def test_no_feasible_candidate_fails_without_returning_a_plan():
    p,_=planner([ValueError('arm0 IK failed'),ValueError('joint1 exceeds limits')])
    with pytest.raises(ValueError,match='No feasible A1 orientation'):rank_candidates(p,0,candidates())


def test_cancel_and_disconnect_are_not_treated_as_candidate_rejection():
    p,calls=planner([ValueError('Controller disconnected'),path(10.)])
    with pytest.raises(ValueError,match='disconnected'):rank_candidates(p,0,candidates())
    assert calls==[0]
    p,_=planner([path(10.),path(1.)]);n=[0]
    def cancel():
        n[0]+=1
        if n[0]>1:raise ValueError('Planning cancelled')
    p.check_cancel=cancel
    with pytest.raises(ValueError,match='cancelled'):rank_candidates(p,0,candidates())


def test_budget_exhaustion_returns_best_evaluated_with_partial_flag(monkeypatch):
    p,calls=planner([path(10.),path(1.)])
    ticks=iter([0.,2.]);monkeypatch.setattr('gento_control.a1_ranking.time.monotonic',lambda:next(ticks))
    _,_,info=rank_candidates(p,0,candidates(),max_seconds=1.)
    assert calls==[0] and not info['a1_search_complete']


def test_equal_motion_prefers_more_joint_limit_margin():
    start=[-170.]+[0.]*6;limits=[(-180.,180.)]*7
    a=score_path([start,[-175.]+[0.]*6],start,limits)
    b=score_path([start,[-165.]+[0.]*6],start,limits)
    assert a['joint_motion']==b['joint_motion'] and b['score']<a['score']


def test_equal_joint_motion_prefers_larger_boundary_clearance():
    start=[0.]*7;limits=[(-180.,180.)]*7
    m=dict(arm=0,dimensions=[158.6,264.,264.,18.,87.],base=identity(),scale=.001)
    near=[0.]*7;near[6]=-15.;far=[0.]*7;far[6]=15.
    a=score_path([start,near],start,limits,m,.1,.2)
    b=score_path([start,far],start,limits,m,.1,.2)
    assert a['joint_motion']==b['joint_motion'] and b['boundary_penalty']<a['boundary_penalty']
    assert b['score']<a['score']


def test_advertised_candidates_must_preserve_z_and_match_yaw():
    pose=SimpleNamespace(position=SimpleNamespace(x=.6,y=.1,z=.4),
        orientation=SimpleNamespace(x=0.,y=0.,z=0.,w=1.))
    validate_candidates(pose,candidates())
    damaged=candidates();damaged[1]['orientation']=[math.sqrt(.5),0.,0.,math.sqrt(.5)]
    with pytest.raises(ValueError,match='preserve'):validate_candidates(pose,damaged)
    damaged=candidates();damaged[1]['yaw_deg']=30.
    with pytest.raises(ValueError,match='does not match'):validate_candidates(pose,damaged)
    with pytest.raises(ValueError):validate_candidates(pose,candidates()*13)
