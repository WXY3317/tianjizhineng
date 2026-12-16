"""Constrained ROS topics -> driver IK filtering -> execution, with fake hardware."""
import json
import math
import pytest
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from gento_control.elbow import identity, chain, multiply
from gento_control.node import as_pose
from test_architecture import graph, until


@pytest.mark.parametrize('profile',[False,True])
@pytest.mark.parametrize('magnitude',[.23,.46])
@pytest.mark.parametrize('mode',['ptp','line'])
@pytest.mark.parametrize('arm',[0,1])
@pytest.mark.parametrize('legal',[True,False])
def test_constrained_pose_pipeline_accepts_safe_and_never_uploads_unsafe(graph,monkeypatch,arm,legal,mode,magnitude,profile):
    g=graph; dims=[158.6,264.,264.,18.,87.]
    bases=[identity(),identity()]
    bases[0][1][3]=(magnitude-.03-(.0001 if profile else 0.))*1000.
    bases[1][1][3]=(-magnitude+.03+(.0001 if profile else 0.))*1000.
    monkeypatch.setattr(g.driver.body_geometry,'arm_bases_in_body',lambda body:bases)
    monkeypatch.setattr(g.driver,'elbow_model',lambda a:dict(
        dimensions=dims,base=bases[a],scale=.001,body=[0.]*6))
    g.robot.forward_kinematics=lambda a,q:chain(q,dims)[0]
    angle=(-1. if arm==0 else 1.)*(1. if legal else -1.)
    q=[angle,0.,0.,0.,0.,0.,0.]
    def ik(a,p):
        # For this one-joint motion, extract Rz(q1) from target * FK(0)^T.
        zero=chain([0.]*7,dims)[0]
        target=p.m_Input_IK_TargetTCP
        r00=sum(target[k]*zero[0][k] for k in range(3))
        r10=sum(target[4+k]*zero[0][k] for k in range(3))
        p.m_Output_RetJoint[0]=math.degrees(math.atan2(r10,r00))
        return p
    g.robot.inverse_kinematics=ik
    statuses=[]
    sub=g.client.create_subscription(String,'/gento_control/status',lambda m:statuses.append(json.loads(m.data)),10)
    suffix='target_pose_ptp_elbow' if mode=='ptp' else 'target_pose_elbow'
    pub=g.client.create_publisher(String,f'/gento_control/{"left" if arm==0 else "right"}/{suffix}',1)
    until(lambda:pub.get_subscription_count()>0 and g.client.count_publishers('/gento_control/status')>0)
    msg=PoseStamped();msg.header.frame_id='body_base';msg.header.stamp=g.client.get_clock().now().to_msg()
    msg.pose=as_pose(multiply(bases[arm],chain(q,dims)[0]),.001)
    pub.publish(String(data=json.dumps({
        'frame_id':'body_base','stamp':{'sec':msg.header.stamp.sec,'nanosec':msg.header.stamp.nanosec},
        'position':[getattr(msg.pose.position,a) for a in 'xyz'],
        'orientation':[getattr(msg.pose.orientation,a) for a in 'xyzw'],
        'position2_y_m':.8 if profile else magnitude if arm==0 else -magnitude,
        'y_constraint':{'mode':'a3_high_side','high_side_y_m':magnitude if arm==0 else -magnitude} if profile else None,
        'tool_tip_offset_z_m':.20})))
    until(lambda:any(s['state'] in ('completed','rejected','fault') for s in statuses),timeout=10.)
    if legal:
        assert any(s['state']=='completed' for s in statuses),statuses
        assert any(c[0]=='run' for c in g.robot.calls)
    else:
        assert any('elbow Y constraint' in s.get('reason','') for s in statuses),statuses
        assert not any(c[0] in ('run','upload') for c in g.robot.calls)


@pytest.mark.parametrize('profile',[False,True])
@pytest.mark.parametrize('arm',[0,1])
@pytest.mark.parametrize('case',['endpoint','midpath'])
def test_tool_tip_violation_never_uploads_even_with_safe_elbow(graph,monkeypatch,arm,case,profile):
    g=graph;dims=[158.6,264.,264.,18.,87.];bases=[identity(),identity()]
    monkeypatch.setattr(g.driver.body_geometry,'arm_bases_in_body',lambda body:bases)
    monkeypatch.setattr(g.driver,'elbow_model',lambda a:dict(
        dimensions=dims,base=bases[a],scale=.001,body=[0.]*6))
    monkeypatch.setattr(g.hardware,'read_cartesian_rate_limits',lambda moving:{
        a:{'speed':[180.]*7,'acceleration':[180.]*7} for a in moving})
    g.robot.forward_kinematics=lambda a,q:chain(q,dims)[0]
    q=[0.]*7;q[6]=(-1. if arm==0 else 1.)*(90. if case=='endpoint' else 180.)
    def ik(a,p):
        for i,v in enumerate(q):p.m_Output_RetJoint[i]=v
        return p
    g.robot.inverse_kinematics=ik
    statuses=[]
    g.client.create_subscription(String,'/gento_control/status',lambda m:statuses.append(json.loads(m.data)),10)
    pub=g.client.create_publisher(String,f'/gento_control/{"left" if arm==0 else "right"}/target_pose_ptp_elbow',1)
    until(lambda:pub.get_subscription_count()>0 and g.client.count_publishers('/gento_control/status')>0)
    msg=PoseStamped();msg.header.stamp=g.client.get_clock().now().to_msg()
    msg.pose=as_pose(chain(q,dims)[0],.001)
    pub.publish(String(data=json.dumps({'frame_id':'body_base',
        'stamp':{'sec':msg.header.stamp.sec,'nanosec':msg.header.stamp.nanosec},
        'position':[getattr(msg.pose.position,a) for a in 'xyz'],
        'orientation':[getattr(msg.pose.orientation,a) for a in 'xyzw'],
        'position2_y_m':.8 if profile else .1 if arm==0 else -.1,
        'y_constraint':{'mode':'a3_high_side','high_side_y_m':.1 if arm==0 else -.1} if profile else None,
        'tool_tip_offset_z_m':.20})))
    until(lambda:any(s['state'] in ('completed','rejected','fault') for s in statuses),timeout=10.)
    assert any('tool-tip Y constraint' in s.get('reason','') for s in statuses),statuses
    assert not any(c[0] in ('run','upload') for c in g.robot.calls)


@pytest.mark.parametrize('arm',[0,1])
@pytest.mark.parametrize('case',['safe','mid_tip','elbow'])
def test_constrained_j7_joint_path_checked_before_upload(graph,monkeypatch,arm,case):
    g=graph;dims=[158.6,264.,264.,18.,87.];bases=[identity(),identity()]
    sign=1. if arm==0 else -1.
    bases[arm][1][3]=sign*(280. if case=='elbow' else 200.)
    monkeypatch.setattr(g.driver.body_geometry,'arm_bases_in_body',lambda body:bases)
    monkeypatch.setattr(g.driver,'elbow_model',lambda a:dict(
        dimensions=dims,base=bases[a],scale=.001,body=[0.]*6))
    if case == 'mid_tip':
        original_rates = g.hardware.read_cartesian_rate_limits
        def fast_rates(moving):
            return {a:{**settings, 'speed':[180.]*7, 'acceleration':[180.]*7}
                    for a,settings in original_rates(moving).items()}
        monkeypatch.setattr(g.hardware,'read_cartesian_rate_limits',fast_rates)
    g.robot.forward_kinematics=lambda a,q:chain(q,dims)[0]
    start=-sign*(180. if case=='mid_tip' else 10.)
    g.robot.positions[arm][6]=start
    until(lambda:abs(g.control.rpc('snapshot')['joints'][arm][6]-start)<1e-6)
    statuses=[]
    g.client.create_subscription(String,'/gento_control/status',lambda m:statuses.append(json.loads(m.data)),10)
    side='left' if arm==0 else 'right'
    pub=g.client.create_publisher(String,f'/gento_control/{side}/target_joints_elbow',1)
    until(lambda:pub.get_subscription_count()>0 and g.client.count_publishers('/gento_control/status')>0)
    stamp=g.client.get_clock().now().to_msg()
    pub.publish(String(data=json.dumps({'frame_id':'body_base',
        'stamp':{'sec':stamp.sec,'nanosec':stamp.nanosec},
        'name':[f'{side}_joint_{i}' for i in range(1,8)], 'joints_rad':[0.]*7,
        'position2_y_m':sign*.8,'tool_tip_offset_z_m':.2,
        'y_constraint':{'mode':'a3_high_side','high_side_y_m':sign*.3}})))
    until(lambda:any(s['state'] in ('completed','rejected','fault') for s in statuses),timeout=10.)
    if case=='safe':
        assert any(s['state']=='completed' for s in statuses),statuses
        assert any(c[0]=='run' for c in g.robot.calls)
    else:
        text='tool-tip Y constraint' if case=='mid_tip' else 'elbow Y constraint'
        assert any(text in s.get('reason','') for s in statuses),statuses
        assert not any(c[0] in ('run','upload') for c in g.robot.calls)
