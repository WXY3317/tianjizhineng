"""Motion planning lives here; SDK computations are read-only RPC calls."""
import math
from types import SimpleNamespace
from .cartesian import prepare_cartesian
from .conversions import finite


def validate_target(start,target,limits):
    if len(target)!=7: raise ValueError('Expected seven joints')
    finite(target)
    for index,(a,b,(lo,hi)) in enumerate(zip(start,target,limits)):
        if not lo<=b<=hi:
            raise ValueError(f'joint{index+1} exceeds limits')


class Planner:
    def __init__(self,snapshot,rpc,cancel):
        self.snapshot=snapshot
        self.rpc=rpc
        self.cancel=cancel
        self.c=SimpleNamespace(**snapshot['config'])
        self.robot=SimpleNamespace(max_point=5000)
        self.h=SimpleNamespace(validate_target=validate_target)
        self.limits=snapshot['limits']
        self.cartesian_rate_limits={int(a):v for a,v in snapshot.get('controller_limits',{}).items()}
        self.on_retime=None
        self.elbow_model=None
        self.elbow_arm=None
        self.y_constraint=None
        self.elbow_position2_y_m=None
        self.tool_tip_offset_z_m=None

    def check_cancel(self):
        if self.cancel.is_set(): raise ValueError('Planning cancelled')

    def read_cartesian_rate_limits(self,moving):
        return {a:self.cartesian_rate_limits[a] for a in moving}

    def solve(self,matrices,starts,moving=(0,1)):
        self.check_cancel()
        payload={'matrices':matrices,'starts':starts,'moving':list(moving)}
        if self.elbow_model is not None:
            payload.update(elbow_arm=self.elbow_arm, position2_y_m=self.elbow_position2_y_m,
                           tool_tip_offset_z_m=self.tool_tip_offset_z_m,
                           y_constraint=self.y_constraint)
        result=self.rpc('ik',payload)
        self.check_cancel()
        return result

    def cartesian(self,arm,matrix):
        goals=[m for m in self.snapshot['matrices']]
        goals[arm]=matrix
        targets,plans,info=prepare_cartesian(self,self.snapshot['joints'],self.snapshot['matrices'],goals)
        return {a:[list(points[i*7:(i+1)*7]) for i in range(count)] for a,(points,count) in plans.items()},goals,info

    def pose_ptp(self, arm, matrix):
        """Solve only the endpoint, then interpolate a validated joint path."""
        self.check_cancel()
        payload={'arm':arm,'matrix':matrix,'reference':self.snapshot['joints'][arm]}
        if self.elbow_model is not None:
            payload.update(elbow_arm=self.elbow_arm, position2_y_m=self.elbow_position2_y_m,
                           tool_tip_offset_z_m=self.tool_tip_offset_z_m,
                           y_constraint=self.y_constraint)
        target=self.rpc('ik_endpoint',payload)
        self.check_cancel()
        plans,info=self.joint(arm,target)
        return plans,{'path_type':'joint_ptp','endpoint_joints_deg':target,**info}

    def configure_elbow(self, arm, position2_y_m, tool_tip_offset_z_m, constraint=None):
        from .elbow import limit_y, validate_tool_offset, constraint_reference
        validate_tool_offset(tool_tip_offset_z_m)
        self.tool_tip_offset_z_m = tool_tip_offset_z_m
        limit_y(arm, position2_y_m)
        constraint_reference(position2_y_m, constraint)
        self.y_constraint = constraint
        self.elbow_position2_y_m = position2_y_m
        self.check_cancel()
        self.elbow_model = self.rpc('elbow_model', {'arm': arm})
        self.elbow_arm = arm
        if max(abs(a-b) for a,b in zip(self.elbow_model['body'], self.snapshot['body'])) > .2:
            raise ValueError('Body moved before elbow-constrained planning')

    def validate_elbow(self, plans, samples=None):
        if self.elbow_model is not None:
            from .elbow import check_path
            path = plans.get(self.elbow_arm, [])
            result = check_path(path, self.elbow_model, self.elbow_arm, self.elbow_position2_y_m,
                                self.tool_tip_offset_z_m, self.y_constraint, samples=samples,
                                checkpoint=self.check_cancel)
            self.check_cancel()
            return result

    def body_pose(self,matrix):
        self.check_cancel()
        result=self.rpc('body_ik',{'matrix':matrix,'reference':self.snapshot['body']})
        self.check_cancel()
        if not result['success'] or result['joints_deg'] is None:
            raise ValueError('Body IK returned no feasible solution')
        joints=result['joints_deg']
        if len(joints)!=6:raise ValueError('Body IK must return six joints')
        finite(joints)
        for i,(q,start,(lo,hi)) in enumerate(zip(joints,self.snapshot['body'],self.snapshot['body_limits'])):
            if not lo<=q<=hi:
                raise ValueError(f'Body joint{i+1} exceeds limits')
        return {3:[joints]},{'body_target_matrix':matrix,'body_ik':result}

    def body_cartesian(self,matrix):
        self.check_cancel()
        result=self.rpc('body_cartesian',{'matrix':matrix,'reference':self.snapshot['body']})
        self.check_cancel()
        if not isinstance(result,dict) or 'path' not in result or 'info' not in result:
            raise ValueError('Invalid Body Cartesian plan from driver')
        path=result['path']
        if not path:return {},result['info']
        if len(path)<5 or len(path)>5000 or any(len(q)!=6 for q in path):
            raise ValueError('Invalid Body Cartesian trajectory length')
        for q in path:finite(q)
        return {3:path},result['info']

    def joint(self,arm,target):
        start=self.snapshot['joints'][arm]
        validate_target(start,target,self.limits[arm])
        limits=self.cartesian_rate_limits[arm]
        duration=max([1.]+[1.875*abs(b-a)/v for a,b,v in zip(start,target,limits['speed'])]
                     +[math.sqrt(5.774*abs(b-a)/v) for a,b,v in zip(start,target,limits['acceleration'])]) * 1.02
        steps=math.ceil(duration*50)
        if steps+1>5000 or steps/50+1>=self.c.timeout: raise ValueError('Joint trajectory exceeds timeout/capacity')
        path=[]
        for index in range(steps+1):
            self.check_cancel()
            t=index/steps
            s=t*t*t*(10+t*(-15+6*t))
            path.append([a+s*(b-a) for a,b in zip(start,target)])
        return {arm:path},{'planned_duration_s':steps/50}

    def dual_joint(self, targets):
        """Plan both arms on one 20 ms timeline for one driver action."""
        if len(targets) != 2:
            raise ValueError('Expected left and right joint targets')
        duration = 1.
        for arm, target in enumerate(targets):
            start = self.snapshot['joints'][arm]
            validate_target(start, target, self.limits[arm])
            limits = self.cartesian_rate_limits[arm]
            duration = max(duration, *[1.875 * abs(b-a) / v
                                       for a, b, v in zip(start, target, limits['speed'])],
                           *[math.sqrt(5.774 * abs(b-a) / v)
                             for a, b, v in zip(start, target, limits['acceleration'])])
        steps = math.ceil(duration * 1.02 * 50)
        if steps + 1 > 5000 or steps / 50 + 1 >= self.c.timeout:
            raise ValueError('Dual-arm joint trajectory exceeds timeout/capacity')
        paths = {}
        for arm, target in enumerate(targets):
            start = self.snapshot['joints'][arm]
            path = []
            for index in range(steps + 1):
                self.check_cancel()
                t = index / steps
                s = t*t*t*(10+t*(-15+6*t))
                path.append([a+s*(b-a) for a, b in zip(start, target)])
            paths[arm] = path
        return paths, {'planned_duration_s': steps / 50, 'synchronized_arms': True}

    def head(self,target):
        start=self.snapshot['head']
        if len(start)!=2 or len(target)!=2 or len(self.snapshot['head_limits'])!=2:
            raise ValueError('Head control requires two joint feedback values')
        finite(target)
        for index,(a,b,(lo,hi)) in enumerate(zip(start,target,self.snapshot['head_limits'])):
            if not lo<=b<=hi:
                raise ValueError(f'head joint{index+1} exceeds limits')
        limits=self.snapshot['head_rate_limits']
        duration=max([1.]+[1.875*abs(b-a)/v for a,b,v in zip(start,target,limits['speed'])]
                     +[math.sqrt(5.774*abs(b-a)/v) for a,b,v in zip(start,target,limits['acceleration'])]) * 1.02
        steps=math.ceil(duration*50)
        if steps+1>5000 or steps/50+1>=self.c.timeout:
            raise ValueError('Head trajectory exceeds timeout/capacity')
        path=[]
        for index in range(steps+1):
            self.check_cancel()
            t=index/steps
            s=t*t*t*(10+t*(-15+6*t))
            path.append([a+s*(b-a) for a,b in zip(start,target)])
        return {2:path},{'planned_duration_s':steps/50}
