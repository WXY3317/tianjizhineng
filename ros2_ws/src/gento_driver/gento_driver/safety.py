"""Independent validation at the hardware boundary; no planner is trusted."""
import math
from .conversions import JOINT_NAMES, BODY_JOINT_NAMES, HEAD_JOINT_NAMES, finite, pose_matrix
from .body_kinematics import LunaBodyKinematics, pose_error
from .body_cartesian import interpolate as body_interpolate

OBJECT_NAMES = {0: JOINT_NAMES[:7], 1: JOINT_NAMES[7:], 2: HEAD_JOINT_NAMES, 3: BODY_JOINT_NAMES}


class EntryStateChanged(ValueError):
    """Feedback drift makes the first sample unsafe; no limit is relaxed."""
    def __init__(self, obj, joint, planned, actual, value, limit, constraint):
        self.details = {
            'code': 'entry_state_changed', 'object': obj, 'joint': joint + 1,
            'planned_start_deg': planned, 'actual_start_deg': actual,
            'delta_deg': planned - actual, 'sample_period_s': .02,
            'constraint': constraint, 'value': value, 'limit': limit}
        unit = 'deg/s^2' if constraint == 'acceleration' else 'deg/s'
        super().__init__(f'object{obj} {constraint} limit exceeded at sample 0: '
            f'joint{joint+1}, planned={planned:.6f} deg, actual={actual:.6f} deg, '
            f'delta={planned-actual:.6f} deg, {constraint}={value:.6f} {unit}, '
            f'limit={limit:.6f} {unit}; fresh-feedback replan required')


def validate_goal(goal, snapshot, hardware, now_ns, check_freshness=True, planning_limits=None):
    if goal.session_id != snapshot['session_id']:
        raise ValueError('Stale driver session; obtain a new snapshot and replan')
    if not goal.task_id or len(goal.task_id) > 128:
        raise ValueError('Invalid task ID')
    state = goal.start_state
    age = (now_ns-state.header.stamp.sec*10**9-state.header.stamp.nanosec)/1e9
    if check_freshness and not 0 <= age <= hardware.c.command_max_age:
        raise ValueError('Stale or future trajectory start state')
    head_motion = any(list(t.joint_names)==HEAD_JOINT_NAMES for t in goal.trajectories)
    all_names = JOINT_NAMES+BODY_JOINT_NAMES+(HEAD_JOINT_NAMES if head_motion else [])
    if list(state.name) != all_names or len(state.position) != len(all_names):
        raise ValueError('Expected complete named start state')
    finite(state.position)
    if state.velocity or state.effort:raise ValueError('Start state must contain positions only')
    start = [math.degrees(q) for q in state.position]
    actual = snapshot['joints'][0]+snapshot['joints'][1]+snapshot['body']+(snapshot['head'] if head_motion else [])
    if max(abs(x-y) for x,y in zip(start,actual)) > .2:
        raise ValueError('Robot moved since planning; replan required')
    if not 1 <= len(goal.trajectories) <= 2 or (head_motion and len(goal.trajectories)!=1):
        raise ValueError('Expected one body/head trajectory or one/two arm trajectories')
    if len(goal.controller_ratios)!=2*len(goal.trajectories):raise ValueError('Missing expected controller ratios')
    finite(goal.controller_ratios)
    objects, plans = [], {}
    for trajectory in goal.trajectories:
        if trajectory.header.stamp.sec or trajectory.header.stamp.nanosec:
            raise ValueError('Scheduled trajectory headers are unsupported; action starts immediately')
        obj = next((key for key,names in OBJECT_NAMES.items() if list(trajectory.joint_names)==names), None)
        if obj is None or obj in objects:
            raise ValueError('Unknown or duplicate trajectory joints')
        objects.append(obj)
        if obj == 3 and len(goal.trajectories) != 1:
            raise ValueError('Body and arms cannot be executed together')
        count = len(trajectory.points)
        if (obj == 3 and count != 1 and not (5 <= count <= hardware.robot.max_point and 3 in goal.line_objects)
                or obj != 3 and not 5 <= count <= hardware.robot.max_point):
            raise ValueError('Invalid trajectory point count')
        points = []
        for index,point in enumerate(trajectory.points):
            if len(point.positions) != len(OBJECT_NAMES[obj]) or point.velocities or point.accelerations or point.effort:
                raise ValueError('Only complete joint position samples are accepted')
            finite(point.positions)
            if point.time_from_start.sec*10**9+point.time_from_start.nanosec != index*20000000:
                raise ValueError('Trajectory samples must be exactly 20 ms apart, starting at zero')
            points.append([math.degrees(q) for q in point.positions])
        plans[obj] = points
    # After enabling SDK playback, only the driver's previously measured low-speed
    # limits may be reused. Limits are never supplied by the action client.
    arm_limits = (hardware.read_cartesian_rate_limits([a for a in objects if a in (0,1)])
                  if planning_limits is None else planning_limits)
    if 2 in plans and 2 not in arm_limits:
        arm_limits[2]=hardware.read_head_rate_limits()
    if 3 in plans and len(plans[3])>1 and 3 not in arm_limits:
        arm_limits[3]=hardware.read_body_rate_limits()
    for index,obj in enumerate(objects):
        settings=arm_limits[obj] if obj!=3 else snapshot['controller']['body']['set']
        finite([settings['vel_ratio'],settings['acc_ratio']])
        if not all(0<settings[k]<=100 for k in ('vel_ratio','acc_ratio')):raise ValueError('Invalid controller ratios')
        expected=goal.controller_ratios[index*2:index*2+2]
        if any(abs(a-settings[key])>1e-6 for a,key in zip(expected,('vel_ratio','acc_ratio'))):
            raise ValueError('Controller ratios changed since planning; replan required')
    max_duration = 0.
    for obj,points in plans.items():
        origin = start[20:22] if obj==2 else start[14:20] if obj==3 else start[obj*7:obj*7+7]
        limits = hardware.head_limits if obj==2 else hardware.body_limits if obj==3 else hardware.limits[obj]
        for q in points:
            for i,(value,initial,(lo,hi)) in enumerate(zip(q,origin,limits)):
                # ROS radians -> SDK degrees can overshoot an exact limit by
                # one ULP. Accept conversion noise only, then clamp the SDK
                # command to the controller's measured limits.
                epsilon=1e-10  # degrees, far below encoder resolution
                if not lo-epsilon<=value<=hi+epsilon:
                    raise ValueError(f'object{obj} joint{i+1} exceeds limits')
                q[i]=min(hi,max(lo,value))
        if obj == 3 and len(points)==1: continue
        caps = arm_limits[obj]
        first_actual = actual[20:22] if obj==2 else actual[14:20] if obj==3 else actual[obj*7:obj*7+7]
        entry = [(x-y)*50 for x,y in zip(points[0],first_actual)]
        previous = entry
        for index in range(len(points)):
            velocity = entry if index == 0 else [(x-y)*50 for x,y in zip(points[index],points[index-1])]
            acceleration = [v*50 for v in velocity] if index == 0 else [(v-u)*50 for v,u in zip(velocity,previous)]
            for constraint, values, limits in (('speed', velocity, caps['speed']),
                                                ('acceleration', acceleration, caps['acceleration'])):
                for joint, (value, cap) in enumerate(zip(values, limits)):
                    if abs(value) <= cap+1e-7:
                        continue
                    # Only feedback drift at an originally stationary arm start is
                    # retryable. A nonzero planned entry, body/head, and all later
                    # samples remain ordinary safety faults.
                    if (obj in (0,1) and index == 0 and
                            max(abs(x-y) for x,y in zip(points[0], origin)) <= 1e-8):
                        raise EntryStateChanged(obj, joint, points[0][joint],
                                                first_actual[joint], value, cap, constraint)
                    raise ValueError(f'object{obj} {constraint} limit exceeded at sample {index}: '
                                     f'joint{joint+1}, value={value:.6f}, limit={cap:.6f}')
            previous = velocity
        if any(abs(v)*50>cap+1e-7 for v,cap in zip(previous,caps['acceleration'])):
            raise ValueError('Terminal deceleration exceeds limits')
        max_duration = max(max_duration,(len(points)-1)/50)
    if max_duration+1 >= hardware.c.timeout:
        raise ValueError('Trajectory exceeds motion timeout')
    lines = {}
    if not len(goal.line_objects)==len(goal.line_starts)==len(goal.line_goals):
        raise ValueError('Cartesian line metadata lengths differ')
    for obj,a,b in zip(goal.line_objects,goal.line_starts,goal.line_goals):
        if obj not in plans or obj in lines or obj==2 or (obj==3 and len(plans[obj])<5):
            raise ValueError('Invalid Cartesian line object')
        scale=.001 if obj==3 else hardware.c.sdk_length_to_m
        begin,end = pose_matrix(a,scale),pose_matrix(b,scale)
        body_model=LunaBodyKinematics() if obj==3 else None
        for index in (0,len(plans[obj])-1):
            fk = (body_model.forward(plans[obj][index]) if obj==3 else
                  hardware.h.fk(hardware.robot,obj,plans[obj][index]))
            target = begin if index == 0 else end
            if (math.sqrt(sum((fk[i][3]-target[i][3])**2 for i in range(3)))*scale > .0001 or
                    max(abs(fk[i][j]-target[i][j]) for i in range(3) for j in range(3)) > .001):
                raise ValueError('Cartesian line endpoints disagree with joint trajectory')
        # Verify all planned points against the supplied segment before touching hardware.
        for index,q in enumerate(plans[obj]):
            hardware.check_cancel()
            fk = body_model.forward(q) if obj==3 else hardware.h.fk(hardware.robot,obj,q)
            if line_error(fk,begin,end,scale)[0] > .0002:
                raise ValueError('Planned FK departs the Cartesian segment')
            if obj==3:
                t=index/(len(plans[obj])-1)
                fraction=t*t*t*(10+t*(-15+6*t))
                desired=body_interpolate(begin,end,fraction)
                position_mm,orientation_deg=pose_error(fk,desired)
                if position_mm>.2 or orientation_deg>.05:
                    raise ValueError(f'Body Cartesian pose mismatch at sample {index}')
                lower=min(begin[2][3],hardware.c.body_z_min_m*1000)
                upper=max(begin[2][3],hardware.c.body_z_max_m*1000)
                if not lower-.1<=fk[2][3]<=upper+.1:
                    raise ValueError(f'Body Cartesian z exceeds height envelope at sample {index}')
        lines[obj]=(begin,end)
    return plans,lines


def line_error(actual,begin,end,scale):
    direction=[end[i][3]-begin[i][3] for i in range(3)]
    offset=[actual[i][3]-begin[i][3] for i in range(3)]
    length2=sum(x*x for x in direction)
    fraction=min(1.,max(0.,sum(x*y for x,y in zip(offset,direction))/length2)) if length2>1e-12 else 0.
    vector=[(x-fraction*y)*scale for x,y in zip(offset,direction)]
    return math.sqrt(sum(x*x for x in vector)),vector
