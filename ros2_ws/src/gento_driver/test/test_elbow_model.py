from types import SimpleNamespace
import pytest
from gento_driver.node import Bridge
from gento_driver import sdk_ops
from gento_control.elbow import chain, identity


def harness(damaged=False,kind=1017):
    q=[30.,45.,-20.,-90.,0.,10.,0.]
    dimensions=[158.6,264.,264.,18.,87.]
    matrix=chain(q,dimensions)[0]
    if damaged: matrix[0][3]+=1.
    names={'L0.DH.D':158.6,'L2.DH.D':264.,'L4.DH.D':264.,'L3.DH.A':18.,'FLANGE.D':87.}
    reads=[]
    def get(name):
        reads.append(name)
        return 0,names[name.split('.',2)[2]]
    robot=SimpleNamespace(param_get_int=lambda name:(0,kind),param_get_float=get)
    engine=SimpleNamespace(robot=robot,h=sdk_ops,check_cancel=lambda:None,
                           sample=lambda:([q,q],[matrix,matrix]),sample_body=lambda:[0.]*6)
    return SimpleNamespace(engine=engine,session='a',c=SimpleNamespace(sdk_length_to_m=.001),
        body_geometry=SimpleNamespace(arm_bases_in_body=lambda q:[identity(),identity()])),reads


def test_actual_dimensions_read_with_flange_namespace_and_cached_per_session():
    node,reads=harness()
    assert Bridge.elbow_model(node,0)['dimensions']==[158.6,264.,264.,18.,87.]
    assert len(reads)==5 and reads[-1]=='R.A0.FLANGE.D'
    Bridge.elbow_model(node,0);assert len(reads)==5
    node.session='b';Bridge.elbow_model(node,0);assert len(reads)==10


@pytest.mark.parametrize('damage,kind',[(True,1017),(False,0)])
def test_geometry_mismatch_or_wrong_robot_type_fails_closed(damage,kind):
    node,_=harness(damage,kind)
    with pytest.raises(ValueError):Bridge.elbow_model(node,0)


def test_parameter_read_failure_does_not_fall_back_to_fixed_dimensions():
    node,_=harness();node.engine.robot.param_get_float=lambda name:(-1,0.)
    with pytest.raises(RuntimeError):Bridge.elbow_model(node,1)


def test_constraint_cannot_be_accidentally_applied_to_two_arms():
    node,_=harness()
    with pytest.raises(ValueError):Bridge.elbow_guard(node,{'elbow_arm':0},[0,1])


@pytest.mark.parametrize('value',[None,True,float('nan')])
def test_driver_rejects_missing_or_invalid_dynamic_bound(value):
    node,_=harness()
    with pytest.raises(ValueError,match='position2.y'):
        Bridge.elbow_guard(node,{'elbow_arm':0,'position2_y_m':value},[0])
