import json
from types import SimpleNamespace
import pytest
from gento_control.node import Control


def command():
    return dict(frame_id='body_base',stamp=dict(sec=1,nanosec=0),position=[.6,.3,.4],
                orientation=[0.,0.,0.,1.],position2_y_m=.43,tool_tip_offset_z_m=.20)


def test_constrained_target_and_original_y_are_submitted_together():
    submitted=[];errors=[]
    node=SimpleNamespace(submit=lambda *args:submitted.append(args),
                         status=lambda *args,**kwargs:errors.append(kwargs))
    Control.submit_elbow(node,'pose_elbow',0,SimpleNamespace(data=json.dumps(command())))
    assert not errors and len(submitted)==1
    kind,arm,msg=submitted[0]
    assert (kind,arm)==('pose_elbow',0)
    assert msg.elbow_position2_y_m==.43
    assert msg.tool_tip_offset_z_m==.20
    assert msg.pose.position.y==.3  # Flange Y must not replace the original MQTT Y.


@pytest.mark.parametrize('value',[None,True,'0.43',float('nan'),float('inf')])
def test_invalid_original_y_is_rejected_without_submission(value):
    submitted=[];errors=[];data=command();data['position2_y_m']=value
    node=SimpleNamespace(submit=lambda *args:submitted.append(args),
                         status=lambda *args,**kwargs:errors.append(kwargs))
    Control.submit_elbow(node,'pose_elbow',0,SimpleNamespace(data=json.dumps(data)))
    assert not submitted and 'position2.y' in errors[-1]['reason']


def test_missing_original_y_is_not_replaced_by_flange_y():
    submitted=[];errors=[];data=command();del data['position2_y_m']
    node=SimpleNamespace(submit=lambda *args:submitted.append(args),
                         status=lambda *args,**kwargs:errors.append(kwargs))
    Control.submit_elbow(node,'pose_elbow',0,SimpleNamespace(data=json.dumps(data)))
    assert not submitted and errors


@pytest.mark.parametrize('value',[None,True,'0.2',float('nan'),1.001])
def test_invalid_tool_offset_rejects_without_submission(value):
    submitted=[];errors=[];data=command();data['tool_tip_offset_z_m']=value
    node=SimpleNamespace(submit=lambda *args:submitted.append(args),
                         status=lambda *args,**kwargs:errors.append(kwargs))
    Control.submit_elbow(node,'pose_elbow',0,SimpleNamespace(data=json.dumps(data)))
    assert not submitted and 'tool_tip_offset_z_m' in errors[-1]['reason']


def test_ranked_a1_decode_preserves_candidate_list_without_enabling_bounds_for_normal_a1():
    submitted=[];errors=[];data=command();del data['position2_y_m']
    data.update(constrained=False,candidates=[{'yaw_deg':0.,'orientation':[0.,0.,0.,1.]}])
    node=SimpleNamespace(submit=lambda *args:submitted.append(args),
                         status=lambda *args,**kwargs:errors.append(kwargs))
    Control.submit_elbow(node,'a1_ranked',0,SimpleNamespace(data=json.dumps(data)))
    assert not errors and len(submitted)==1
    assert submitted[0][2].rank_candidates==data['candidates']
    assert not submitted[0][2].constrained
    submitted.clear();data['constrained']=True
    Control.submit_elbow(node,'a1_ranked',0,SimpleNamespace(data=json.dumps(data)))
    assert not submitted and errors


def test_ranked_a1_decode_rejects_wrong_yaw_orientation_before_worker_submission():
    submitted=[];errors=[];data=command()
    data.update(constrained=False,candidates=[{'yaw_deg':90.,'orientation':[0.,0.,0.,1.]}])
    node=SimpleNamespace(submit=lambda *args:submitted.append(args),
                         status=lambda *args,**kwargs:errors.append(kwargs))
    Control.submit_elbow(node,'a1_ranked',0,SimpleNamespace(data=json.dumps(data)))
    assert not submitted and errors


@pytest.mark.parametrize('profile', [
    {'mode': 'a3_high_side', 'high_side_y_m': .31},
    {'mode': 'a3_high_side', 'high_side_y_m': None},
    {'mode': 'a3_high_side'}, {'mode': 'bad', 'high_side_y_m': .31}])
def test_high_side_profile_decoded_atomically_or_rejected(profile):
    submitted=[];errors=[];data=command();data['y_constraint']=profile
    node=SimpleNamespace(submit=lambda *args:submitted.append(args),
                         status=lambda *args,**kwargs:errors.append(kwargs))
    Control.submit_elbow(node,'pose_ptp_elbow',0,SimpleNamespace(data=json.dumps(data)))
    if profile == {'mode': 'a3_high_side', 'high_side_y_m': .31}:
        assert not errors and submitted[0][2].y_constraint == profile
        assert submitted[0][2].elbow_position2_y_m == .43
    else:
        assert errors and not submitted


@pytest.mark.parametrize('invalid',[False,True])
def test_constrained_joint_command_keeps_bounds_and_joint_targets(invalid):
    submitted=[];errors=[]
    data=command();data.pop('position');data.pop('orientation')
    data.update(name=[f'left_joint_{i}' for i in range(1,8)],
                joints_rad=[.1,.2,.3,.4,.5,.6,0.],
                y_constraint={'mode':'a3_high_side','high_side_y_m':.31})
    if invalid:data['joints_rad'][2]=float('nan')
    node=SimpleNamespace(submit=lambda *args:submitted.append(args),
                         status=lambda *args,**kwargs:errors.append(kwargs))
    Control.submit_elbow(node,'joints_elbow',0,SimpleNamespace(data=json.dumps(data)))
    if invalid:
        assert errors and not submitted
    else:
        assert not errors
        kind,arm,msg=submitted[0]
        assert kind=='joints_elbow' and arm==0
        assert list(msg.position)==data['joints_rad'] and msg.y_constraint==data['y_constraint']

@pytest.mark.parametrize('arm',[0,1])
def test_a2_ranked_decode_keeps_approach_flow(arm):
    submitted=[]; errors=[]; data=command()
    data.update(constrained=False,candidates=[{'yaw_deg':0.,'orientation':[0.,0.,0.,1.]}],
                rank_flow='A2')
    node=SimpleNamespace(submit=lambda *args:submitted.append(args),
                         status=lambda *args,**kwargs:errors.append(kwargs))
    Control.submit_elbow(node,'a1_ranked',arm,SimpleNamespace(data=json.dumps(data)))
    assert not errors and submitted[0][2].rank_flow=='A2'


@pytest.mark.parametrize('points', [[], [[.6,.3,.4]]*7, [[.6,.3,float('nan')]]*8,
                                    [[.7,.3,.4]]*8, [[.6,.3,True]]*8])
def test_bad_a2_ranked_waypoints_never_submit(points):
    submitted=[];errors=[];data=command()
    data.update(constrained=False,candidates=[{'yaw_deg':0.,'orientation':[0.,0.,0.,1.]}],a2_waypoints=points)
    node=SimpleNamespace(submit=lambda *args:submitted.append(args),
                         status=lambda *args,**kwargs:errors.append(kwargs))
    Control.submit_elbow(node,'a1_ranked',0,SimpleNamespace(data=json.dumps(data)))
    assert not submitted and errors
