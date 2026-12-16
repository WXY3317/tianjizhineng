"""Flow files are actual ROS parameters and action overrides alter motion targets."""
import ast
import json
from pathlib import Path
from types import SimpleNamespace
import pytest
import yaml
from scene.action_parameters import ACTION_PARAMETERS, validate_action_parameter, declare_actions
from test_a2 import make_scene, payload

ROOT=Path(__file__).resolve().parents[1]


def config(name):
    return yaml.safe_load((ROOT/'config'/name).read_text())['scene_vision_targets']['ros__parameters']


def test_flow_files_are_unique_declared_and_not_shadowed_by_launch():
    tree=ast.parse((ROOT/'scene'/'node.py').read_text())
    declared={n.args[0].value for n in ast.walk(tree) if isinstance(n,ast.Call)
              and isinstance(n.func,ast.Attribute) and n.func.attr=='declare_parameter'
              and n.args and isinstance(n.args[0],ast.Constant)} | set(ACTION_PARAMETERS)
    launch=(ROOT/'launch'/'scene.launch.py').read_text()
    combined={}
    for name in ['A1.yaml','A2.yaml','A3.yaml','place.yaml']:
        values=config(name)
        assert not set(values)&set(combined)
        assert set(values)<=declared
        combined.update(values)
    launch_tree=ast.parse(launch)
    explicit={key.value for node in ast.walk(launch_tree) if isinstance(node,ast.Dict)
              for key in node.keys if isinstance(key,ast.Constant)}
    assert not explicit & set(combined)
    assert combined['grasp_tilt_threshold_deg']==25.
    assert combined['outside_grasp_tilt_threshold_deg']==40.
    assert combined['body_x_forward_threshold_m']==.82
    assert combined['a3_body_x_mid_threshold_m']==.73
    assert combined['body_j6_y_min_m']==-.15
    for name,value in combined.items():
        if name in ACTION_PARAMETERS:validate_action_parameter(name,value)
    assert set(ACTION_PARAMETERS)<=combined.keys()


@pytest.mark.parametrize('name', list(ACTION_PARAMETERS))
@pytest.mark.parametrize('bad', [True, float('nan'),float('inf'),-999.,999.])
def test_invalid_action_parameters_fail_before_motion(name,bad):
    with pytest.raises(ValueError,match=name):validate_action_parameter(name,bad)


def test_action_parameter_declarations_consume_overrides():
    values={key:default for key,(default,_,_) in ACTION_PARAMETERS.items()}
    values['a2_lower_distance_m']=.037
    node=SimpleNamespace(declare_parameter=lambda *args:None,
                         get_parameter=lambda key:SimpleNamespace(value=values[key]))
    declare_actions(node)
    assert node.a2_lower_distance_m==.037
    values['a1_descent_max_retries']=2.5
    with pytest.raises(ValueError):declare_actions(node)


@pytest.mark.parametrize('side',['left','right'])
def test_nondefault_a2_actions_change_all_eight_points(monkeypatch,side):
    node,scene,sent,reports=make_scene(monkeypatch,side)
    for key,value in config('A2.yaml').items():setattr(scene,key,value)
    scene.a2_hover_height_m=.13
    scene.a2_lift_height_m=.12
    scene.a2_forward_distance_m=.03
    scene.a2_lower_distance_m=.07
    scene.a2_return_distance_m=.02
    scene.a2_exit_lift_m=.09
    scene.a2_rank_candidates=False
    scene.queue=payload(side,tilt=60.)
    node.tick(scene)
    points=[t[3] for t in scene.targets]
    start=points[1]
    assert [p[2]-start[2] for p in points]==pytest.approx([.13,0,0,.12,.12,.05,.05,.14])
    distance=lambda a,b:sum((x-y)**2 for x,y in zip(a[:2],b[:2]))**.5
    assert distance(points[3],points[4])==pytest.approx(.03)
    assert distance(points[5],points[6])==pytest.approx(.02)


@pytest.mark.parametrize('side',['left','right'])
def test_outside_approach_height_and_j7_are_configurable(monkeypatch,side):
    node,scene,sent,reports=make_scene(monkeypatch,side)
    scene.targets=[(side,None,None,(.7,.3,.4))]
    scene.a3_stage='translate'
    scene.a3_approach_height_m=.055
    scene.elbow_position2_y_m=.3
    scene.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(to_msg=lambda:SimpleNamespace(sec=1,nanosec=0)))
    scene.elbow_target_publishers={side:SimpleNamespace(get_subscription_count=lambda:1,publish=lambda msg:sent.append(msg))}
    node.send_a3_next(scene)
    assert reports[-2][1]['tip_target_m']==pytest.approx((.7,.3,.455))
    scene.a3_stage='zero_j7'
    scene.a3_j7_target_rad=.12
    scene.current_arm_joints=lambda side:[.1,.2,.3,.4,.5,.6,.7]
    scene.elbow_position2_y_m=.3
    scene.a2_y_constraint={'mode':'a3_high_side','high_side_y_m':.31}
    scene.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(to_msg=lambda:SimpleNamespace(sec=1,nanosec=0)))
    scene.elbow_joint_publishers={side:SimpleNamespace(get_subscription_count=lambda:1,publish=lambda msg:sent.append(msg))}
    node.send_a3_next(scene)
    data=json.loads(sent[-1].data)
    assert data['joints_rad']==[.1,.2,.3,.4,.5,.6,.12]

@pytest.mark.parametrize('side',['left','right'])
def test_a1_body_clearance_uses_configured_increment(monkeypatch,side):
    node,scene,sent,reports=make_scene(monkeypatch,side)
    scene.a1_body_j4_clearance_rad=.12
    scene.post_grasp_targets=[('body_j4_clearance','body_joints',None,None)]
    node.send_post_grasp_next(scene)
    assert sent[-1][0]=='body_joints'
    assert list(sent[-1][1].position)==pytest.approx([.1,.2,.3,.52,.5,.6])


@pytest.mark.parametrize('outside',[False,True])
def test_a2_reset_opening_is_independent_for_each_flow(monkeypatch,outside):
    node,scene,sent,reports=make_scene(monkeypatch,'left')
    scene.a3_grasp=outside
    scene.a2_reset_opening_m=.004
    scene.a3_reset_opening_m=.009
    node.finish_a2_push(scene,'left',None,None)
    assert scene.post_grasp_targets[1][2]==pytest.approx(.009 if outside else .004)

@pytest.mark.parametrize('side',['left','right'])
def test_a3_diameter_and_turn_do_not_follow_a2_parameters(monkeypatch,side):
    import math
    node,scene,sent,reports=make_scene(monkeypatch,side)
    scene.workpiece_range=dict(x_min=.46,x_max=.94,y_min=-.25,y_max=.25)
    scene.dry_run=True
    scene.a2_workpiece_diameter_m=.3
    scene.a2_body_j6_turn_rad=1.1
    scene.a3_front_diameter_m=.12
    scene.a3_body_j6_turn_rad=.23
    data=json.loads(payload(side,tilt=60.))
    data['position2']['y']=.35 if side=='left' else -.35
    scene.queue=json.dumps(data).encode()
    node.tick(scene)
    assert scene.grasp_flow=='A3' and not sent
    plan=next(d for event,d in reports if event=='outside_a3_start_planned')
    assert plan['tip_target_m'][2]==pytest.approx(data['position2']['z']+.06*math.sin(math.radians(60.)))
    assert node.j6_target(scene,side)==pytest.approx(-.23 if side=='left' else .23)
    scene.grasp_flow='A2'
    assert node.j6_target(scene,side)==pytest.approx(-1.1 if side=='left' else 1.1)
