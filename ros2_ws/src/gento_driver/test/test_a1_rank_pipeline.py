import json
import math
import pytest
from std_msgs.msg import String
from gento_control.elbow import chain,identity
from test_architecture import graph,until


@pytest.mark.parametrize('feasible',[True,False])
def test_rank_before_execution_selects_better_later_pose_or_sends_nothing(graph,monkeypatch,feasible):
    g=graph;dims=[158.6,264.,264.,18.,87.]
    monkeypatch.setattr(g.driver.body_geometry,'arm_bases_in_body',lambda body:[identity(),identity()])
    g.robot.forward_kinematics=lambda arm,q:chain(q,dims)[0]
    ik_angles=[]
    def ik(arm,p):
        if not feasible:return -1011
        angle=math.degrees(math.atan2(p.m_Input_IK_TargetTCP[4],p.m_Input_IK_TargetTCP[0]))
        ik_angles.append(angle)
        p.m_Output_RetJoint[0]=angle
        return p
    g.robot.inverse_kinematics=ik
    statuses=[];plans=[]
    g.client.create_subscription(String,'/gento_control/status',lambda m:statuses.append(json.loads(m.data)),10)
    g.client.create_subscription(String,'/gento_control/plan',lambda m:plans.append(json.loads(m.data)),10)
    pub=g.client.create_publisher(String,'/gento_control/left/target_pose_a1_ranked',1)
    until(lambda:pub.get_subscription_count()>0 and g.client.count_publishers('/gento_control/status')>0)
    def q(angle):return [0.,0.,math.sin(math.radians(angle)/2),math.cos(math.radians(angle)/2)]
    stamp=g.client.get_clock().now().to_msg()
    pub.publish(String(data=json.dumps({'frame_id':'body_base','stamp':{'sec':stamp.sec,'nanosec':stamp.nanosec},
        'position':[0.,0.,.7736],'orientation':q(20.),'constrained':False,'tool_tip_offset_z_m':.2,
        'candidates':[{'yaw_deg':0.,'orientation':q(20.)},{'yaw_deg':-15.,'orientation':q(5.)}]})))
    until(lambda:any(s['state'] in ('completed','rejected','fault') for s in statuses),timeout=15.)
    if feasible:
        assert any(s['state']=='completed' and s['a1_choice']['yaw_deg']==-15. for s in statuses),statuses
        assert any(abs(a-20.)<1e-6 for a in ik_angles) and any(abs(a-5.)<1e-6 for a in ik_angles)
        assert sum(c[0]=='run' for c in g.robot.calls)==1
        assert plans[-1]['plan_info']['a1_search_complete']
        assert len(plans[-1]['plan_info']['a1_candidates'])==2
    else:
        assert any('No feasible A1 orientation' in s.get('reason','') for s in statuses),statuses
        assert not any(c[0] in ('run','upload') for c in g.robot.calls)
