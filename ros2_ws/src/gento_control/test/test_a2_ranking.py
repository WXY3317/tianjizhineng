"""Ordinary A2 ranks only complete approaches, never its later seven stages."""
import copy
from types import SimpleNamespace
import pytest
from gento_control.a1_ranking import rank_a2_candidates


def make_planner(paths):
    calls=[]
    def ptp(arm,matrix):
        calls.append(matrix)
        if isinstance(paths[matrix],Exception): raise paths[matrix]
        return {arm:paths[matrix]}, {'planned_duration_s':1.}
    p=SimpleNamespace(snapshot={'joints':[[0.]*7,[0.]*7]}, limits=[[(-180.,180.)]*7]*2,
                      check_cancel=lambda:None,pose_ptp=ptp)
    candidates=[dict(yaw_deg=float(i*15),orientation=[0.,0.,0.,1.],matrix=i) for i in range(len(paths))]
    return p,candidates,calls


def path(*values): return [[v]+[0.]*6 for v in values]


@pytest.mark.parametrize('arm',[0,1])
def test_only_approach_is_compared_and_snapshot_unchanged(arm):
    p,candidates,calls=make_planner([path(0,1),path(0,10)])
    original=copy.deepcopy(p.snapshot)
    plans,target,info=rank_a2_candidates(p,arm,candidates)
    assert calls==[0,1] and target==0 and plans[arm][-1][0]==1.
    assert p.snapshot==original
    assert all(s['segments']==1 for s in info['a2_candidates'])
    assert info['a2_rank_scope']=='approach_only'


def test_cumulative_approach_motion_counts_reversals():
    p,candidates,_=make_planner([path(0,100,1),path(0,10)])
    _,target,_=rank_a2_candidates(p,0,candidates)
    assert target==1


def test_unsafe_shorter_candidate_is_rejected():
    p,candidates,_=make_planner([path(0,181),path(0,20)])
    _,target,info=rank_a2_candidates(p,0,candidates)
    assert target==1 and 'rejected' in info['a2_candidates'][0]


def test_all_failed_approaches_return_no_plan():
    p,candidates,_=make_planner([ValueError('arm0 IK failed')])
    with pytest.raises(ValueError,match='No feasible A2 orientation'):
        rank_a2_candidates(p,0,candidates)


@pytest.mark.parametrize('reason',['Planning cancelled','Controller disconnected'])
def test_cancel_disconnect_abort_comparison(reason):
    p,candidates,_=make_planner([ValueError(reason),path(0,10)])
    if 'cancelled' in reason:
        p.check_cancel=lambda: (_ for _ in ()).throw(ValueError(reason))
    with pytest.raises(ValueError,match=reason):rank_a2_candidates(p,0,candidates)


def test_budget_selects_only_completed_approach(monkeypatch):
    p,candidates,calls=make_planner([path(0,10),path(0,1)])
    ticks=iter([0.,2.])
    monkeypatch.setattr('gento_control.a1_ranking.time.monotonic',lambda:next(ticks))
    _,_,info=rank_a2_candidates(p,0,candidates,max_seconds=1.)
    assert calls==[0] and not info['a2_search_complete']
