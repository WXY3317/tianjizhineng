"""FK reuse changes computation count, never sampling or boundary decisions."""
import math
import random
import threading
from types import SimpleNamespace
import pytest
from gento_control import elbow
from gento_control.a1_ranking import rank_candidates,score_path
from gento_control.planning import Planner


def model():
    base=elbow.identity();base[0][:3]=[.6,-.8,0.];base[1][:3]=[.8,.6,0.]
    base[0][3]=120.;base[1][3]=-40.;base[2][3]=80.
    return dict(dimensions=[158.6,264.,264.,18.,87.],base=base,scale=.001)


@pytest.mark.parametrize('offset',[-.2,0.,.2])
def test_shared_fk_matches_independent_elbow_and_tip_for_random_joints(offset):
    rng=random.Random(571)
    m=model()
    for _ in range(30):
        q=[rng.uniform(-100.,100.) for _ in range(7)]
        center,tip=elbow.geometry_points(q,m,offset)
        assert center==pytest.approx(elbow.center(q,m),abs=1e-12)
        assert tip==pytest.approx(elbow.tool_tip(q,m,offset),abs=1e-12)


def test_validation_and_score_reuse_one_chain_per_sample(monkeypatch):
    m=dict(model(),arm=0);path=[[i*.01]+[0.]*6 for i in range(150)]
    limits=[(-180.,180.)]*7
    expected=score_path(path,path[0],limits,m,1.,.2)
    calls=[];original=elbow.chain
    def counted(*args):calls.append(1);return original(*args)
    monkeypatch.setattr(elbow,'chain',counted)
    samples=[]
    detail=elbow.check_path(path,m,0,1.,.2,samples=samples)
    assert len(calls)==len(path) and len(samples)==len(path)
    got=score_path(path,path[0],limits,m,1.,.2,geometry_samples=samples)
    assert got==expected and len(calls)==len(path)
    assert detail['endpoint_m']==samples[-1][0]
    assert detail['tool_tip']['endpoint_m']==samples[-1][1]
    with pytest.raises(ValueError,match='do not match'):
        score_path(path,path[0],limits,m,1.,.2,geometry_samples=samples[:-1])


@pytest.mark.parametrize('arm',[0,1])
@pytest.mark.parametrize('kind',['elbow','tip'])
@pytest.mark.parametrize('strict',[False,True])
def test_all_points_and_original_boundary_semantics_are_preserved(monkeypatch,arm,kind,strict):
    sign=1. if arm==0 else -1.
    reference=sign*.3
    profile={'mode':'a3_high_side','high_side_y_m':reference} if strict else None
    eb=elbow.limit_y(arm,reference);tb=elbow.tip_limit_y(arm,reference,profile)
    def points(q,*args):
        # Endpoints are safe; only the middle point violates its selected bound.
        ey=eb-sign*.005;ty=tb-sign*.005
        if q[0]==1:
            if kind=='elbow':ey=eb if strict else eb+sign*.001
            else:ty=tb+sign*.001
        return [0.,ey,0.],[0.,ty,0.]
    monkeypatch.setattr(elbow,'geometry_points',points)
    with pytest.raises(ValueError,match='point 1'):
        elbow.check_path([[0.],[1.],[0.]],model(),arm,reference,.2,profile,samples=[])


def test_checkpoint_interrupts_full_path_validation():
    calls=[]
    def checkpoint():
        calls.append(1)
        if len(calls)==2:raise ValueError('Planning cancelled')
    with pytest.raises(ValueError,match='cancelled'):
        elbow.check_path([[0.]*7]*100,model(),0,1.,.2,checkpoint=checkpoint)
    assert len(calls)==2


def test_ranking_keeps_all_candidates_and_final_path_is_revalidated(monkeypatch):
    p=Planner.__new__(Planner);p.cancel=threading.Event()
    p.elbow_model=model();p.elbow_arm=0;p.elbow_position2_y_m=1.
    p.tool_tip_offset_z_m=.2;p.y_constraint=None
    p.snapshot={'joints':[[0.]*7]*2};p.limits=[[(-180.,180.)]*7]*2
    candidates=[dict(yaw_deg=float(i),orientation=[0.,0.,0.,1.],matrix=i) for i in range(24)]
    calls=[]
    p.pose_ptp=lambda arm,i:(calls.append(i) or {arm:[[0.]*7,[float(i)]+[0.]*6]}, {})
    plans,_,info=rank_candidates(p,0,candidates)
    assert calls==list(range(24)) and info['a1_search_complete']
    assert info['a1_search_elapsed_s']>=0.
    # Final validation recomputes geometry, with no cache carried out of ranking.
    monkeypatch.setattr(elbow,'geometry_points',lambda *args:([0.,2.,0.],[0.,0.,0.]))
    with pytest.raises(ValueError,match='elbow Y constraint'):
        p.validate_elbow(plans)
