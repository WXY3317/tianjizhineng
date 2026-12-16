"""Entry drift keeps the rate limit and replans only before any RunTraj."""
import json
import math
from types import SimpleNamespace
import pytest
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import String
from gento_interfaces.action import ExecuteTrajectory
from gento_driver.conversions import JOINT_NAMES, BODY_JOINT_NAMES
from gento_driver.safety import validate_goal, EntryStateChanged
from test_architecture import graph, until


def stationary_goal(arm):
    state={'session_id':'entry','joints':[[0.]*7,[0.]*7],'body':[0.]*6}
    rates={'vel_ratio':5.,'acc_ratio':5.,'speed':[20.]*7,'acceleration':[30.]*7}
    hardware=SimpleNamespace(c=SimpleNamespace(command_max_age=1.,timeout=60.),
        robot=SimpleNamespace(max_point=5000),limits=[[[-180.,180.]]*7]*2,
        read_cartesian_rate_limits=lambda moving:{arm:rates})
    goal=ExecuteTrajectory.Goal(session_id='entry',task_id='entry-task')
    goal.start_state=JointState(name=JOINT_NAMES+BODY_JOINT_NAMES,position=[0.]*20)
    goal.start_state.header.stamp.sec=2
    goal.controller_ratios=[5.,5.]
    goal.trajectories=[JointTrajectory(joint_names=JOINT_NAMES[arm*7:arm*7+7])]
    for i in range(5):
        point=JointTrajectoryPoint(positions=[0.]*7)
        point.time_from_start.nanosec=i*20_000_000
        goal.trajectories[0].points.append(point)
    return goal,state,hardware


@pytest.mark.parametrize('arm',[0,1])
def test_small_feedback_drift_gets_detailed_refusal_without_relaxing_limit(arm):
    goal,state,hardware=stationary_goal(arm)
    state['joints'][arm][6]=.02
    with pytest.raises(EntryStateChanged) as caught:
        validate_goal(goal,state,hardware,2_000_000_000)
    d=caught.value.details
    assert d['joint']==7 and d['object']==arm
    assert d['delta_deg']==pytest.approx(-.02)
    assert d['value']==pytest.approx(-50.) and d['limit']==30.
    assert 'joint7' in str(caught.value)
    # Identical path is legal when replanned from the new feedback.
    goal.start_state.position[arm*7+6]=math.radians(.02)
    for point in goal.trajectories[0].points:point.positions[6]=math.radians(.02)
    validate_goal(goal,state,hardware,2_000_000_000)


@pytest.mark.parametrize('case',['planned_entry','later_sample','large_drift'])
def test_other_unsafe_paths_are_not_retryable_entry_refusals(case):
    goal,state,hardware=stationary_goal(1)
    if case=='planned_entry':
        for point in goal.trajectories[0].points:point.positions[6]=math.radians(.02)
    elif case=='later_sample':
        goal.trajectories[0].points[2].positions[6]=math.radians(.02)
    else:state['joints'][1][6]=.21
    with pytest.raises(ValueError) as caught:validate_goal(goal,state,hardware,2_000_000_000)
    assert not isinstance(caught.value,EntryStateChanged)


def exercise(g,monkeypatch,arm,phase,persistent=False):
    original=g.driver.snapshot
    attempts=[]
    def snapshot(*args,**kwargs):
        active=g.driver.active
        if active is not None and not active.get('execution_requested'):
            active['test_snapshot_count']=active.get('test_snapshot_count',0)+1
            if active['test_snapshot_count']==phase and (persistent or not attempts):
                g.robot.positions[arm][6]+=.02
                attempts.append(1)
        return original(*args,**kwargs)
    monkeypatch.setattr(g.driver,'snapshot',snapshot)
    statuses=[]
    g.client.create_subscription(String,'/gento_control/status',lambda m:statuses.append(json.loads(m.data)),10)
    side='left' if arm==0 else 'right'
    pub=g.client.create_publisher(JointState,f'/gento_control/{side}/target_joints',1)
    until(lambda:pub.get_subscription_count()>0 and g.client.count_publishers('/gento_control/status')>0)
    message=JointState(name=JOINT_NAMES[arm*7:arm*7+7],position=[.02]+[0.]*6)
    message.header.stamp=g.client.get_clock().now().to_msg()
    pub.publish(message)
    until(lambda:any(s['state'] in ('completed','fault','rejected','stopped') for s in statuses),timeout=15.)
    return statuses,attempts


@pytest.mark.parametrize('arm',[0,1])
@pytest.mark.parametrize('phase',[1,2,3])
def test_entry_drift_before_or_after_upload_replans_then_runs_once(graph,monkeypatch,arm,phase):
    g=graph
    statuses,attempts=exercise(g,monkeypatch,arm,phase)
    assert any(s['state']=='completed' for s in statuses),statuses
    assert len(attempts)==1
    assert sum(s['state']=='entry_replanning' for s in statuses)==1
    assert sum(c[0]=='run' for c in g.robot.calls)==1
    assert not g.driver.failed and not g.driver.engine.faulted
    assert all(r==[5.,5.] for r in g.robot.ratios)


def test_persistent_entry_drift_stops_after_two_replans_without_run(graph,monkeypatch):
    statuses,attempts=exercise(graph,monkeypatch,1,1,persistent=True)
    assert len(attempts)==3
    assert sum(s['state']=='entry_replanning' for s in statuses)==2
    assert any(s['state']=='fault' and '2 replans' in s['reason'] for s in statuses)
    assert not any(c[0]=='run' for c in graph.robot.calls)


def test_ratio_restoration_failure_does_not_authorize_retry(graph,monkeypatch):
    original=graph.hardware.set_arm_ratios
    def set_ratios(values,*args,**kwargs):
        if kwargs.get('allow_cancel') is False:
            raise RuntimeError('test restore failure')
        return original(values,*args,**kwargs)
    monkeypatch.setattr(graph.hardware,'set_arm_ratios',set_ratios)
    statuses,_=exercise(graph,monkeypatch,1,3)
    assert not any(s['state']=='entry_replanning' for s in statuses)
    assert not any(c[0]=='run' for c in graph.robot.calls)
    assert graph.driver.failed


def test_no_retry_after_execution_was_requested(graph,monkeypatch):
    original=graph.robot.runtime_run_traj
    def run_then_fail(mask):
        original(mask)
        raise EntryStateChanged(1,6,0.,.02,-50.,30.,'acceleration')
    monkeypatch.setattr(graph.robot,'runtime_run_traj',run_then_fail)
    statuses,_=exercise(graph,monkeypatch,1,99)
    assert any(s['state'] in ('fault','stopped') for s in statuses)
    assert not any(s['state']=='entry_replanning' for s in statuses)
    assert sum(c[0]=='run' for c in graph.robot.calls)==1
    assert graph.driver.failed


def test_stop_during_entry_retry_prevents_new_submission(graph,monkeypatch):
    original=graph.control.status
    def status(state,**details):
        original(state,**details)
        if state=='entry_replanning':graph.control.cancel.set()
    monkeypatch.setattr(graph.control,'status',status)
    statuses,attempts=exercise(graph,monkeypatch,1,1)
    assert len(attempts)==1
    assert any(s['state']=='stopped' for s in statuses)
    assert not any(c[0]=='run' for c in graph.robot.calls)


def test_stop_callback_without_message_info_still_latches_stop():
    import threading
    from gento_driver.node import Bridge
    logs=[]
    driver=SimpleNamespace(stop_event=threading.Event(),
        get_publishers_info_by_topic=lambda _:[],
        get_logger=lambda:SimpleNamespace(warning=logs.append))
    Bridge.receive_stop(driver,None)
    assert driver.stop_event.is_set()
    assert json.loads(logs[-1].split(': ',1)[1])['publisher_gid'] is None
