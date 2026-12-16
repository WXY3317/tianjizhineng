import threading
import pytest
from gento_control.elbow import identity, chain, center, allowed, check_path
from gento_control.planning import Planner
from test_control import snapshot


def model(y=0.):
    base=identity();base[1][3]=y
    return dict(dimensions=[158.6,264.,264.,18.,87.],base=base,scale=.001,body=[0.]*6)


def test_ccs_known_fk_and_joint4_center():
    q=[63.025,89.954,-89.954,-97.403,0.,0.,0.]
    fk,e=chain(q,model()['dimensions'])
    assert [fk[i][3] for i in range(3)]==pytest.approx([220.9807000647,-377.9843706515,159.0857453262],abs=1e-5)
    assert center([0.]*7,model())==pytest.approx([.018,0.,.4226])
    assert center([90.,0.,0.,0.,0.,0.,0.],model())==pytest.approx([0.,.018,.4226])
    # Rotation of joint4 and downstream joints cannot move its own pivot.
    q[3:]=[0.,30.,40.,50.]
    assert center(q,model())==pytest.approx([e[i][3]*.001 for i in range(3)])


@pytest.mark.parametrize('arm,y,ok',[(0,280.,True),(0,280.01,False),
                                    (1,-280.,True),(1,-280.01,False),(0,-1000.,True),(1,1000.,True)])
def test_elbow_signed_boundaries(arm,y,ok):
    assert allowed([0.]*7,model(y),arm,.31 if arm==0 else -.31) is ok


def test_full_path_checks_start_and_middle_even_when_endpoint_is_safe():
    m=model(280.)
    assert allowed([0.]*7,m,0,.31)
    # J1=90 places the +18mm elbow offset toward positive Y.
    bad=[90.,0.,0.,0.,0.,0.,0.]
    with pytest.raises(ValueError,match='point 1'):
        check_path([[0.]*7,bad,[0.]*7],m,0,.31,.20)
    with pytest.raises(ValueError,match='point 0'):
        check_path([bad,[0.]*7],m,0,.31,.20)


def test_planner_constraint_is_per_task_and_forwarded_to_ik():
    source=snapshot();source['body']=[0.]*6;calls=[]
    def rpc(op,args):
        calls.append((op,args))
        if op=='elbow_model':return model(280.)
        if op=='ik_endpoint':return [0.]*7
        return args['starts']
    p=Planner(source,rpc,threading.Event());p.configure_elbow(0,.31,.20)
    p.solve(source['matrices'],source['joints'],moving=[0]);assert calls[-1][1]['elbow_arm']==0
    assert calls[-1][1]['position2_y_m']==.31
    plans,_=p.pose_ptp(0,source['matrices'][0]);p.validate_elbow(plans)
    assert next(args for op,args in calls if op=='ik_endpoint')['elbow_arm']==0
    p2=Planner(source,rpc,threading.Event());p2.solve(source['matrices'],source['joints'],moving=[0])
    assert 'elbow_arm' not in calls[-1][1]


@pytest.mark.parametrize('arm,p2,bound',[(0,.23,.20),(0,.46,.43),(1,-.23,-.20),(1,-.46,-.43)])
def test_bound_tracks_mqtt_y_instead_of_fixed_28cm(arm,p2,bound):
    from gento_control.elbow import limit_y
    assert limit_y(arm,p2)==pytest.approx(bound)
    assert allowed([0.]*7,model(bound*1000.),arm,p2)
    outside=bound+(.00001 if arm==0 else -.00001)
    assert not allowed([0.]*7,model(outside*1000.),arm,p2)


@pytest.mark.parametrize('value',[None,True,'0.3',float('nan'),float('inf')])
def test_invalid_mqtt_y_never_uses_a_fallback(value):
    from gento_control.elbow import limit_y
    with pytest.raises(ValueError):limit_y(0,value)
    with pytest.raises(ValueError):check_path([],model(),0,value,.20)
