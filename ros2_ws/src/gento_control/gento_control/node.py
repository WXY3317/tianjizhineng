"""Own motion tasks, Cartesian/joint planning, action execution and cancellation."""
import copy
import json
import math
import threading
import time
import uuid
from types import SimpleNamespace
from concurrent.futures import ThreadPoolExecutor

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped, Pose, Vector3Stamped
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from std_msgs.msg import String, Empty
from gento_interfaces.srv import DriverQuery
from gento_interfaces.action import ExecuteTrajectory
from .conversions import JOINT_NAMES,BODY_JOINT_NAMES,HEAD_JOINT_NAMES,joint_target,body_target,head_target,pose_matrix,quaternion,body_target_to_sdk,rotate_tcp_in_body_frame
from .planning import Planner


RECOVERY_TIMEOUT = 60.

def as_pose(matrix,scale):
    pose=Pose()
    pose.position.x,pose.position.y,pose.position.z=[matrix[i][3]*scale for i in range(3)]
    pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w=quaternion(matrix)
    return pose


class Control(Node):
    def __init__(self):
        super().__init__('gento_control')
        self.group=ReentrantCallbackGroup()
        self.rpc_client=self.create_client(DriverQuery,'/gento_driver/query',callback_group=self.group)
        self.action=ActionClient(self,ExecuteTrajectory,'/gento_driver/execute',callback_group=self.group)
        self.heartbeat_pub=self.create_publisher(String,'/gento_driver/heartbeat',1)
        self.stop_pub=self.create_publisher(Empty,'/gento_driver/stop',1)
        latched=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub=self.create_publisher(String,'/gento_control/status',latched)
        self.plan_pub=self.create_publisher(String,'/gento_control/plan',latched)
        self.body_ik_pub=self.create_publisher(String,'/gento_control/body/ik_result',latched)
        self.lock=threading.Lock()
        self.cancel=threading.Event()
        self.busy=False
        self.recovering=False
        self.closing=threading.Event()
        self.session=''
        self.command_max_age=None
        self.task_id=''
        self.saved_task=None
        self.connection_lost=False
        self.accept_after=self.get_clock().now().nanoseconds
        self.worker=ThreadPoolExecutor(max_workers=1,thread_name_prefix='motion-planner')
        self.subs=[]
        prefix='/gento_control'
        for arm,side in enumerate(('left','right')):
            self.subs.append(self.create_subscription(PoseStamped,f'{prefix}/{side}/target_pose',
                lambda msg,a=arm:self.submit('pose',a,msg),1))
            self.subs.append(self.create_subscription(PoseStamped,f'{prefix}/{side}/target_pose_ptp',
                lambda msg,a=arm:self.submit('pose_ptp',a,msg),1))
            self.subs.append(self.create_subscription(String,f'{prefix}/{side}/target_pose_elbow',
                lambda msg,a=arm:self.submit_elbow('pose_elbow',a,msg),1))
            self.subs.append(self.create_subscription(String,f'{prefix}/{side}/target_pose_ptp_elbow',
                lambda msg,a=arm:self.submit_elbow('pose_ptp_elbow',a,msg),1))
            self.subs.append(self.create_subscription(String,f'{prefix}/{side}/target_pose_a1_ranked',
                lambda msg,a=arm:self.submit_elbow('a1_ranked',a,msg),1))
            self.subs.append(self.create_subscription(String,f'{prefix}/{side}/target_joints_elbow',
                lambda msg,a=arm:self.submit_elbow('joints_elbow',a,msg),1))
            self.subs.append(self.create_subscription(JointState,f'{prefix}/{side}/target_joints',
                lambda msg,a=arm:self.submit('joints',a,msg),1))
            self.subs.append(self.create_subscription(Vector3Stamped,f'{prefix}/{side}/rotate_tcp',
                lambda msg,a=arm:self.submit('rotate_tcp',a,msg),1))
        self.subs.append(self.create_subscription(JointState,f'{prefix}/dual/target_joints',
            lambda msg:self.submit('dual_joints',-1,msg),1))
        self.subs.append(self.create_subscription(JointState,f'{prefix}/body/target_joints',lambda m:self.submit('body',3,m),1))
        self.subs.append(self.create_subscription(JointState,f'{prefix}/head/target_joints',lambda m:self.submit('head',2,m),1))
        self.subs.append(self.create_subscription(PoseStamped,f'{prefix}/body/target_pose',lambda m:self.submit('body_pose',3,m),1))
        self.subs.append(self.create_subscription(PoseStamped,f'{prefix}/body/target_pose_ptp',lambda m:self.submit('body_pose_ptp',3,m),1))
        self.subs.append(self.create_subscription(PoseStamped,f'{prefix}/body/preview_pose',lambda m:self.submit('body_pose_preview',3,m),1))
        self.subs.append(self.create_subscription(Empty,f'{prefix}/reconnect',lambda _:self.reconnect(),1))
        self.subs.append(self.create_subscription(Empty,f'{prefix}/reset_error',lambda _:self.reset(),1))
        for obj,side in ((0,'left'),(1,'right'),(2,'head'),(3,'body')):
            self.subs.append(self.create_subscription(Empty,f'{prefix}/{side}/reset_error',lambda _,o=obj:self.reset(o),1))
        # Observe the single stop topic to cancel planning immediately; only driver calls SDK stop.
        self.subs.append(self.create_subscription(Empty,'/gento_driver/stop',lambda _:self.cancel.set(),1,callback_group=self.group))
        self.create_subscription(String,'/gento_driver/status',self.driver_status,latched,callback_group=self.group)
        self.timer=self.create_timer(.1,self.heartbeat,callback_group=self.group)

    def status(self,state,**details):
        if self.context.ok(): self.status_pub.publish(String(data=json.dumps({'state':state,'session_id':self.session,'task_id':self.task_id,**details})))
        # Driver reports actual execution; keep control topics without duplicate console logs.
        if state=='running' or (state=='completed' and details.get('terminal')):return
        if state in ('fault','rejected'): self.get_logger().warning(state+': '+str(details.get('reason','')))
        else: self.get_logger().info(state)

    def driver_status(self,msg):
        try:
            value=json.loads(msg.data)
            with self.lock:
                if (self.busy and not self.recovering and value['state'] in ('fault','stopped')
                        and value.get('session_id')==self.session
                        and value.get('task_id') in (None,self.task_id)):
                    if 'disconnected' in value.get('reason', '').lower():
                        self.connection_lost=True
                    self.cancel.set()
        except (KeyError,ValueError,TypeError):pass

    def heartbeat(self):
        if self.context.ok() and self.busy and not self.recovering and self.session:
            self.heartbeat_pub.publish(String(data=json.dumps({'session_id':self.session,'task_id':self.task_id,'stamp_ns':self.get_clock().now().nanoseconds})))

    def wait(self,future,timeout=5.,interruptible=True):
        complete=threading.Event()
        future.add_done_callback(lambda _:complete.set())
        deadline=None if timeout is None else time.monotonic()+timeout
        while not complete.wait(.02):
            if not self.context.ok() or self.closing.is_set(): raise RuntimeError('ROS shutting down')
            if deadline is not None and time.monotonic()>deadline: raise TimeoutError('Driver RPC/action timeout')
            if interruptible and self.cancel.is_set(): raise ValueError('Task cancelled')
        return future.result()

    def rpc(self,operation,payload=None):
        if not self.rpc_client.wait_for_service(timeout_sec=2.): raise RuntimeError('Driver unavailable')
        future=self.rpc_client.call_async(DriverQuery.Request(
            session_id=self.session,operation=operation,payload=json.dumps(payload or {})))
        if operation in ('reset','object_reset','reconnect'):
            try:
                # A full reset can contain several sequential 3-second SDK waits.
                response=self.wait(future,timeout=RECOVERY_TIMEOUT,interruptible=False)
            except TimeoutError:
                self.stop()
                self.status('recovering',reason='Recovery timeout; stop requested; awaiting driver confirmation')
                # RPC timeout does not cancel work in the driver. Keep the task slot
                # reserved until the reply arrives, or until this node shuts down.
                response=self.wait(future,timeout=None,interruptible=False)
        else:response=self.wait(future,timeout=120. if operation=='body_cartesian' else 20. if operation=='ik_endpoint' else 5.)
        if not response.success: raise ValueError(response.error)
        if operation in ('snapshot','reset','object_reset','reconnect'): self.session=response.session_id
        result=json.loads(response.result or 'null')
        if operation=='snapshot':self.command_max_age=result['config']['command_max_age']
        return result

    def check_stamp(self,msg):
        stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        now=self.get_clock().now().nanoseconds
        if (stamp<=self.accept_after or now<stamp or
                (self.command_max_age is not None and now-stamp>self.command_max_age*10**9)):
            raise ValueError('Stale/future target; send a fresh stamped command after completion')

    def submit_elbow(self, kind, arm, message):
        """Keep the target and its MQTT-derived bound in one atomic command."""
        try:
            from .elbow import limit_y, validate_tool_offset, constraint_reference
            data = json.loads(message.data)
            constrained = kind != 'a1_ranked' or data.get('constrained') is True
            if kind == 'a1_ranked' and type(data.get('constrained')) is not bool:
                raise ValueError('A1 ranking requires explicit constrained boolean')
            position2_y_m = data.get('position2_y_m')
            constraint = data.get("y_constraint")
            if constrained:
                limit_y(arm, position2_y_m)
                constraint_reference(position2_y_m, constraint)
            tool_tip_offset_z_m = data['tool_tip_offset_z_m']
            validate_tool_offset(tool_tip_offset_z_m)
            if kind == 'joints_elbow':
                joints = JointState()
                joints.header.frame_id = data['frame_id']
                joints.header.stamp.sec = data['stamp']['sec']
                joints.header.stamp.nanosec = data['stamp']['nanosec']
                joints.name, joints.position = data['name'], data['joints_rad']
                joint_target(arm, joints.name, joints.position)
                self.submit(kind, arm, SimpleNamespace(header=joints.header,
                    name=joints.name, position=joints.position, velocity=[], effort=[],
                    elbow_position2_y_m=position2_y_m, tool_tip_offset_z_m=tool_tip_offset_z_m,
                    y_constraint=constraint))
                return
            pose = PoseStamped()
            pose.header.frame_id = data['frame_id']
            pose.header.stamp.sec = data['stamp']['sec']
            pose.header.stamp.nanosec = data['stamp']['nanosec']
            xyz, q = data['position'], data['orientation']
            if len(xyz) != 3 or len(q) != 4:
                raise ValueError('Expected XYZ and xyzw')
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = xyz
            pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z, pose.pose.orientation.w = q
            candidates = data.get('candidates', [])
            if kind == 'a1_ranked':
                from .a1_ranking import validate_candidates
                validate_candidates(pose.pose, candidates)
            rank_flow = data.get('rank_flow', 'A1')
            if rank_flow not in ('A1', 'A2') or (rank_flow == 'A2' and (kind != 'a1_ranked' or constrained)):
                raise ValueError('Invalid ranked flow or constrained A2 target')
            if 'a2_waypoints' in data:
                raise ValueError('A2 ranking accepts only the approach target')
            self.submit(kind, arm, SimpleNamespace(header=pose.header, pose=pose.pose,
                                                   elbow_position2_y_m=position2_y_m,
                                                   tool_tip_offset_z_m=tool_tip_offset_z_m,
                                                   y_constraint=constraint,
                                                   constrained=constrained, rank_candidates=candidates, rank_flow=rank_flow))
        except (ValueError, TypeError, KeyError, AssertionError) as exc:
            self.status('rejected', reason=f'Invalid constrained target: {exc}')

    def submit(self,kind,arm,msg):
        try:
            self.check_stamp(msg)
            with self.lock:
                if self.busy: raise ValueError('Busy; commands are not queued')
                if getattr(self, 'connection_lost', False) and getattr(self, 'saved_task', None):
                    raise ValueError('Interrupted task retained; reconnect before sending another target')
                self.busy=True
                self.cancel.clear()
                self.task_id=uuid.uuid4().hex
                self.saved_task=(kind,arm,copy.deepcopy(msg),self.task_id)
                self.connection_lost=False
            self.worker.submit(self.run_task,kind,arm,msg)
        except Exception as exc: self.status('rejected',reason=str(exc))

    def run_task(self,kind,arm,msg):
        """Retry only the driver's confirmed no-execution entry refusals."""
        try:
            for attempt in range(3):
                retry = self._run_task_once(kind, arm, msg, entry_retry=attempt)
                if not retry:
                    return
                if attempt == 2 or self.cancel.is_set():
                    self.status('stopped' if self.cancel.is_set() else 'fault', terminal=True,
                                reason='Trajectory entry still changed after 2 replans; no motion started')
                    return
                # Relative rotation tasks must retain their first absolute goal.
                if kind == 'rotate_tcp' and self.saved_task:
                    kind, arm, msg, _ = self.saved_task
                self.status('entry_replanning', attempt=attempt+1,
                            reason='Replanning the same target from fresh feedback; no motion started')
                if self.cancel.wait(.05):
                    self.status('stopped', terminal=True, reason='Entry replanning cancelled')
                    return
        finally:
            with self.lock:
                self.accept_after=self.get_clock().now().nanoseconds
                self.busy=False

    def _run_task_once(self,kind,arm,msg,entry_retry=0):
        handle=None
        submitted=False
        try:
            body_task=kind in ('body','body_pose','body_pose_ptp','body_pose_preview')
            snapshot_payload={'include_arm_limits':False, 'include_head_rates':kind=='head'} if body_task or kind=='head' else None
            snapshot=self.rpc('snapshot',snapshot_payload)
            if entry_retry == 0:
                self.check_stamp(msg)
            if not snapshot['config']['enable_control']: raise ValueError('Driver is feedback-only')
            if not snapshot['ready']: raise ValueError('Driver fault is latched; reset required')
            if snapshot['active_task']:raise ValueError('Driver busy; commands are not queued')
            self.heartbeat()
            planner=Planner(snapshot,self.rpc,self.cancel)
            lines=[]
            goals=snapshot['matrices']
            if kind=='rotate_tcp':
                expected=snapshot['config']['body_frame']
                if msg.header.frame_id!=expected:
                    raise ValueError(f'Expected frame {expected}')
                if snapshot['objects'][2]['state'] not in (0,1):
                    raise ValueError('Body must be stationary for body-frame arm rotation')
                target=rotate_tcp_in_body_frame(
                    snapshot['matrices'][arm],snapshot['arm_bases_in_body'][arm],
                    (msg.vector.x,msg.vector.y,msg.vector.z))
                absolute=PoseStamped()
                absolute.header=copy.deepcopy(msg.header)
                absolute.header.frame_id=snapshot['config']['left_frame' if arm==0 else 'right_frame']
                absolute.pose=as_pose(target,planner.c.sdk_length_to_m)
                self.saved_task=('pose',arm,absolute,self.task_id)
                plans,goals,info=planner.cartesian(arm,target)
                lines=list(plans)
            elif kind in ('pose','pose_ptp','pose_elbow','pose_ptp_elbow','a1_ranked'):
                expected=snapshot['config']['body_frame']
                native=snapshot['config']['left_frame' if arm==0 else 'right_frame']
                if msg.header.frame_id==expected:
                    if snapshot['objects'][2]['state'] not in (0,1):
                        raise ValueError('Body must be stationary for body-frame arm target')
                    target=body_target_to_sdk(
                        pose_matrix(msg.pose,planner.c.sdk_length_to_m),
                        snapshot['arm_bases_in_body'][arm],planner.c.sdk_length_to_m)
                elif msg.header.frame_id==native:
                    target=pose_matrix(msg.pose,planner.c.sdk_length_to_m)
                else:
                    raise ValueError(f'Expected frame {expected} or {native}')
                if kind == 'a1_ranked' and msg.header.frame_id != expected:
                    raise ValueError('Ranked A1 target requires body_base frame')
                if kind.endswith('_elbow') or (kind == 'a1_ranked' and msg.constrained):
                    if msg.header.frame_id != expected:
                        raise ValueError('Elbow-constrained target requires body_base frame')
                    if getattr(msg, "y_constraint", None) is None:
                        planner.configure_elbow(arm, msg.elbow_position2_y_m, msg.tool_tip_offset_z_m)
                    else:
                        planner.configure_elbow(arm, msg.elbow_position2_y_m, msg.tool_tip_offset_z_m, msg.y_constraint)
                if kind == 'a1_ranked':
                    from .a1_ranking import rank_candidates
                    candidates=[]
                    for candidate in msg.rank_candidates:
                        pose=copy.deepcopy(msg.pose)
                        pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w=candidate['orientation']
                        matrix=body_target_to_sdk(pose_matrix(pose,planner.c.sdk_length_to_m),
                                                 snapshot['arm_bases_in_body'][arm],planner.c.sdk_length_to_m)
                        candidates.append({**candidate, 'matrix': matrix})
                    if getattr(msg, 'rank_flow', 'A1') == 'A2':
                        from .a1_ranking import rank_a2_candidates
                        plans,target,info=rank_a2_candidates(planner,arm,candidates)
                    else:
                        plans,target,info=rank_candidates(planner,arm,candidates)
                    goals=list(goals);goals[arm]=target
                elif kind in ('pose','pose_elbow'):
                    plans,goals,info=planner.cartesian(arm,target)
                    lines=list(plans)
                else:
                    plans,info=planner.pose_ptp(arm,target)
                    goals=list(goals)
                    goals[arm]=target
            elif kind in ('joints', 'joints_elbow'):
                if kind == 'joints_elbow':
                    if msg.header.frame_id != snapshot['config']['body_frame']:
                        raise ValueError('Constrained joint target requires body_base frame')
                    if snapshot['objects'][2]['state'] not in (0,1):
                        raise ValueError('Body must be stationary for constrained joint target')
                    planner.configure_elbow(arm, msg.elbow_position2_y_m,
                                            msg.tool_tip_offset_z_m, msg.y_constraint)
                if msg.velocity or msg.effort: raise ValueError('Position targets only')
                plans,info=planner.joint(arm,joint_target(arm,msg.name,msg.position))
            elif kind=='dual_joints':
                if msg.velocity or msg.effort: raise ValueError('Position targets only')
                if len(msg.name)!=14 or len(set(msg.name))!=14 or set(msg.name)!=set(JOINT_NAMES) or len(msg.position)!=14:
                    raise ValueError('Expected exactly fourteen named left/right arm joints')
                values=dict(zip(msg.name,msg.position))
                plans,info=planner.dual_joint([
                    joint_target(a,JOINT_NAMES[a*7:(a+1)*7],
                                 [values[name] for name in JOINT_NAMES[a*7:(a+1)*7]])
                    for a in (0,1)])
            elif kind=='head':
                if msg.velocity or msg.effort: raise ValueError('Position targets only')
                if not snapshot['config']['enable_head_control']:
                    raise ValueError('Head control is disabled')
                plans,info=planner.head(head_target(msg.name,msg.position))
            elif kind in ('body_pose','body_pose_ptp','body_pose_preview'):
                expected=snapshot['config']['body_frame']
                if msg.header.frame_id!=expected:raise ValueError(f'Expected frame {expected}; no TF conversion')
                # The torso model always uses mm, independently of arm SDK units.
                matrix=pose_matrix(msg.pose,.001)
                plans,info=(planner.body_cartesian(matrix) if kind=='body_pose'
                            else planner.body_pose(matrix))
                if kind=='body_pose_preview':
                    joints=plans[3][0]
                    result={'task_id':self.task_id,'session_id':self.session,
                            'target_stamp':{'sec':msg.header.stamp.sec,
                                            'nanosec':msg.header.stamp.nanosec},
                            'frame_id':expected,'tip_frame':'BD_J6',
                            'reference_joints_deg':snapshot['body'],
                            'joints_deg':joints,
                            'joints_rad':[math.radians(q) for q in joints],
                            'ik':info['body_ik']}
                    self.body_ik_pub.publish(String(data=json.dumps(result)))
                    self.get_logger().info('Body IK preview: joints_deg=%s joints_rad=%s' %
                                           (result['joints_deg'],result['joints_rad']))
                    self.status('previewed',joints_deg=joints,joints_rad=result['joints_rad'])
                    return
                lines=[3] if kind=='body_pose' else []
            else:
                if msg.velocity or msg.effort: raise ValueError('Position targets only')
                plans={3:[body_target(msg.name,msg.position)]}
                info={}
            elbow_info = planner.validate_elbow(plans)
            if elbow_info is not None:
                info['elbow_constraint'] = elbow_info
            planner.check_cancel()
            if not plans:
                self.status('completed',reason='Already at target')
                return
            if not self.action.wait_for_server(timeout_sec=2.): raise RuntimeError('Driver execution action unavailable')
            goal=ExecuteTrajectory.Goal(session_id=self.session,task_id=self.task_id)
            latest=self.rpc('snapshot',snapshot_payload)
            # Confirm the driver has seen this task's heartbeat before submitting an action.
            heartbeat_deadline=time.monotonic()+3.
            while latest.get('heartbeat_task_id')!=self.task_id:
                planner.check_cancel()
                if time.monotonic()>heartbeat_deadline:raise TimeoutError('Driver did not confirm control heartbeat')
                self.heartbeat()
                time.sleep(.02)
                latest=self.rpc('snapshot',snapshot_payload)
            if latest['session_id']!=snapshot['session_id']: raise ValueError('Driver session changed; replan')
            goal.start_state.name=JOINT_NAMES+BODY_JOINT_NAMES+(HEAD_JOINT_NAMES if kind=='head' else [])
            goal.start_state.position=[math.radians(q) for q in
                                       snapshot['joints'][0]+snapshot['joints'][1]+snapshot['body']+
                                       (snapshot['head'] if kind=='head' else [])]
            goal.start_state.header.stamp.sec=latest['stamp']['sec']
            goal.start_state.header.stamp.nanosec=latest['stamp']['nanosec']
            for obj,path in plans.items():
                names=BODY_JOINT_NAMES if obj==3 else HEAD_JOINT_NAMES if obj==2 else JOINT_NAMES[obj*7:(obj+1)*7]
                trajectory=JointTrajectory(joint_names=names)
                for index,q in enumerate(path):
                    point=JointTrajectoryPoint(positions=[math.radians(v) for v in q])
                    point.time_from_start.sec=index//50
                    point.time_from_start.nanosec=(index%50)*20000000
                    trajectory.points.append(point)
                goal.trajectories.append(trajectory)
                settings=(snapshot['controller']['body']['set'] if obj==3 else
                          snapshot['head_rate_limits'] if obj==2 else planner.cartesian_rate_limits[obj])
                goal.controller_ratios.extend([settings['vel_ratio'],settings['acc_ratio']])
            goal.line_objects=lines
            goal.line_starts=[as_pose(snapshot['body_matrix'],.001) if a==3 else
                              as_pose(snapshot['matrices'][a],planner.c.sdk_length_to_m) for a in lines]
            goal.line_goals=[as_pose(info['body_target_matrix'],.001) if a==3 else
                             as_pose(goals[a],planner.c.sdk_length_to_m) for a in lines]
            self.plan_pub.publish(String(data=json.dumps({'task_id':self.task_id,'session_id':self.session,
                'plans':{str(a):q for a,q in plans.items()},'starts':snapshot['matrices'],'goals':goals,
                'config':snapshot['config'],'plan_info':info,'line_objects':lines})))
            planner.check_cancel()
            submitted=True
            handle=self.wait(self.action.send_goal_async(goal))
            if not handle.accepted: raise ValueError('Driver rejected execution goal')
            submitted=True
            choice_details={'a1_choice':info['a1_choice']} if 'a1_choice' in info else {}
            self.status('running',**choice_details)
            # Continue heartbeat while the task worker waits; the timer is in another callback group.
            result=self.wait(handle.get_result_async(),timeout=planner.c.timeout+10.).result
            if not result.success:
                try:
                    refusal = json.loads(result.details)
                except (ValueError, TypeError):
                    refusal = {}
                if (isinstance(refusal, dict) and refusal.get('code') == 'entry_state_changed'
                        and refusal.get('retryable_entry') is True
                        and refusal.get('execution_started') is False):
                    return True
            if result.success:
                self.saved_task=None
                self.connection_lost=False
            elif 'disconnected' in result.message.lower():
                self.connection_lost=True
            self.status('completed' if result.success else 'fault',reason=result.message,terminal=True,
                        reconnect_required=self.connection_lost,**choice_details)
        except Exception as exc:
            if 'disconnected' in str(exc).lower():
                self.connection_lost=True
            if submitted or (handle is not None and handle.accepted):
                self.get_logger().warning(f'Sending stop: task={self.task_id}, execution exception={exc}')
            if handle is not None and handle.accepted:
                handle.cancel_goal_async()
                if self.context.ok():self.stop_pub.publish(Empty())
            elif submitted:
                if self.context.ok():self.stop_pub.publish(Empty())
            self.status('stopped' if self.cancel.is_set() else ('rejected' if not submitted else 'fault'),reason=str(exc),terminal=True, reconnect_required=self.connection_lost)

    def stop(self,_=None):
        self.cancel.set()
        self.get_logger().warning(f'Sending stop: control stop callback, task={self.task_id}')
        if self.context.ok():self.stop_pub.publish(Empty())

    def reconnect(self):
        with self.lock:
            if self.busy:
                self.status('rejected',reason='Wait for the interrupted task to terminate before reconnecting')
                return
            saved=self.saved_task if self.connection_lost else None
            self.busy=True
            self.recovering=True
            self.cancel.clear()
        def recover_and_retry():
            retry_started=False
            try:
                self.status('recovering',reason='Reconnecting SDK link')
                self.rpc('reconnect')
                self.rpc('snapshot',{'include_arm_limits':False})
                if self.cancel.is_set():
                    raise ValueError('Reconnect cancelled by stop request')
                if saved is None:
                    self.status('ready',reason='Reconnected; no interrupted task to retry')
                    return
                kind,arm,message,old_task=saved
                message=copy.deepcopy(message)
                with self.lock:
                    self.accept_after=self.get_clock().now().nanoseconds
                    self.task_id=uuid.uuid4().hex
                    message.header.stamp=self.get_clock().now().to_msg()
                    self.saved_task=(kind,arm,copy.deepcopy(message),self.task_id)
                    self.connection_lost=False
                    self.recovering=False
                self.status('resuming',retry_of=old_task,reason='Replanning saved target from fresh feedback')
                retry_started=True
                self.run_task(kind,arm,message)
            except Exception as exc:
                self.status('fault',reason=f'Reconnect failed: {exc}',reconnect_required=True)
            finally:
                if not retry_started:
                    with self.lock:
                        self.accept_after=self.get_clock().now().nanoseconds
                        self.recovering=False
                        self.busy=False
        self.worker.submit(recover_and_retry)

    def reset(self,obj=None):
        with self.lock:
            if self.busy:
                self.status('rejected',reason='Stop and wait for task termination before reset')
                return
            self.busy=True
            self.recovering=True
            self.task_id=uuid.uuid4().hex
            self.cancel.clear()
        def recover():
            try:
                self.rpc('snapshot')
                self.rpc('reset' if obj is None else 'object_reset',{} if obj is None else {'object':obj})
            except Exception as exc: self.status('fault',reason=str(exc))
            finally:
                with self.lock:
                    self.accept_after=self.get_clock().now().nanoseconds
                    self.recovering=False
                    self.busy=False
        self.worker.submit(recover)

    def close(self):
        self.closing.set()
        if self.busy: self.stop()
        self.worker.shutdown(wait=True)


def main(args=None):
    rclpy.init(args=args)
    node=None
    executor=MultiThreadedExecutor(num_threads=3)
    try:
        node=Control()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException): pass
    finally:
        if node: node.close()
        executor.shutdown()
        if node: node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
