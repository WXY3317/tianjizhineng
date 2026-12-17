"""Local ROS 2 console for the Marvin mesh simulator."""
import argparse
import json
import signal
import subprocess
import threading
import time
import xml.etree.ElementTree as ET
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from gripper.msg import GripperCommand, GripperState
from marvin_mesh_sim.body_kinematics import LunaBodyKinematics
from marvin_mesh_sim.frames import origin
from marvin_mesh_sim.gento_kinematics import GentoMeshKinematics
from marvin_mesh_sim.gripper_model import with_grippers
from marvin_sim.kinematics import JOINT_NAMES

HERE = Path(__file__).resolve().parent
MODEL = Path(get_package_share_directory('marvin_mesh_sim'))
PORT = 8765
XML = with_grippers((MODEL/'urdf/marvin_mesh_hands.urdf').read_text())
ROOT = ET.fromstring(XML)
MESHES = {m.get('filename').split('/meshes/')[1] for m in ROOT.iter('mesh')}
JOINTS = {j.get('name'): j for j in ROOT.findall('joint')}
BODY = [name for name in JOINTS if name.startswith('Gento_Luna_Leg_J')]
HEAD = [name for name in JOINTS if name.startswith('Head_J')]
GROUPS = dict(left=JOINT_NAMES[:7], right=JOINT_NAMES[7:], body=BODY, head=HEAD)
LIMITS = {n: [float(JOINTS[n].find('limit').get(k)) for k in ('lower','upper')]
          for names in GROUPS.values() for n in names}


def shoulder_path(side):
    by_child = {j.find('child').get('link'): j for j in JOINTS.values()}
    path = []
    link = 'Base_' + side
    while link != 'base_link':
        joint = by_child[link]
        fixed = origin(joint.find('origin'))
        # body_base is the J1 pivot with axes parallel to the chassis.
        if joint.get('name') == BODY[0]:
            fixed[:3, 3] = 0
        path.append((fixed, joint.get('name')))
        link = joint.find('parent').get('link')
    return path[::-1]


PATHS = [shoulder_path(s) for s in 'LR']


def shoulder(index, values):
    matrix = np.eye(4)
    for fixed, name in PATHS[index]:
        matrix = matrix @ fixed
        if name in BODY:
            axis = np.fromstring(JOINTS[name].find('axis').get('xyz'), sep=' ')
            matrix[:3,:3] = matrix[:3,:3] @ Rotation.from_rotvec(axis * values[name]).as_matrix()
    return matrix


class Console(Node):
    def __init__(self):
        super().__init__('marvin_web_console')
        self.kine = GentoMeshKinematics(HERE.parent/'tianji-robot-SDK', MODEL)
        self.body_kine = LunaBodyKinematics.from_model(MODEL)
        for i, name in enumerate(JOINT_NAMES):
            LIMITS[name] = [self.kine.lower[i], self.kine.upper[i]]
        self.lock = threading.Lock()
        self.samples = {}
        self.sim = None
        self.started = 0
        self.status = {}
        self.arm = self.create_publisher(JointState, '/marvin_sim/target_joints', 10)
        self.body = self.create_publisher(JointState, '/marvin_mesh_sim/body_targets', 10)
        self.grips = {}
        for key, topic in [('arms','/marvin_sim/sdk_joint_states'),('body','/marvin_mesh_sim/body_states')]:
            self.create_subscription(JointState, topic,
                lambda m,k=key: self.record(k, dict(zip(m.name,m.position))), 10)
        for side in ('left','right'):
            self.grips[side] = self.create_publisher(GripperCommand, f'/{side}_gripper/command',10)
            self.create_subscription(GripperState, f'/{side}_gripper/state',
                lambda m,k=side: self.record(k,m.position_m if m.valid and m.enabled and not m.error_code else None),10)
        for key, topic in [('arm','/marvin_sim/status'),('body','/marvin_mesh_sim/body_status')]:
            self.create_subscription(String,topic,lambda m,k=key:self.status.update({k:json.loads(m.data)}),10)

    def record(self,key,value):
        self.samples[key] = (time.monotonic(),value)

    def start_sim(self):
        if self.sim is not None and self.sim.poll() is None:
            return
        if self.state()['online'] or 'marvin_virtual_controller' in self.get_node_names():
            return
        self.sim = subprocess.Popen(
            [str(HERE/'run_marvin_mesh_sim.sh'), 'grippers:=true', 'rviz:=false', 'panel:=false'],
            cwd=HERE, start_new_session=True)
        self.started = time.monotonic()

    def close_sim(self):
        if self.sim is not None and self.sim.poll() is None:
            self.sim.send_signal(signal.SIGINT)
            try:
                self.sim.wait(timeout=12)
            except subprocess.TimeoutExpired:
                import os
                os.killpg(self.sim.pid, signal.SIGTERM)
                self.sim.wait(timeout=5)
        self.sim = None
        self.samples.clear()
        self.status.clear()

    def state(self):
        now = time.monotonic()
        fresh = {k:v for k,(t,v) in self.samples.copy().items() if now-t < 1}
        q = {**fresh.get('arms',{}), **fresh.get('body',{})}
        online = LIMITS.keys() <= q.keys()
        poses = {}
        if online:
            for i,side in enumerate(self.grips):
                matrix = shoulder(i,q) @ self.kine.fk(i,[q[n] for n in GROUPS[side]])
                poses[side] = [*(matrix[:3,3]*1000),
                    *Rotation.from_matrix(matrix[:3,:3]).as_euler('xyz',degrees=True)]
            body_matrix = self.body_kine.fk_rad([q[n] for n in BODY])
            poses['body'] = [*(body_matrix[:3,3]*1000),
                *Rotation.from_matrix(body_matrix[:3,:3]).as_euler('xyz',degrees=True)]
        starting = False
        error = ''
        if not online and self.sim is not None:
            code = self.sim.poll()
            if code is None:
                starting = True
                if now-self.started > 20:
                    error = '仿真反馈超时，请查看启动终端'
            elif code:
                error = f'仿真启动失败（{code}），请查看启动终端'
        managed = self.sim is not None and self.sim.poll() is None
        return dict(online=online,managed=managed,starting=starting,startError=error,q=q,poses=poses,status=self.status.copy(),
                    grips={s:fresh.get(s) for s in self.grips})

    def command(self,data):
        action = data.get('action')
        if action == 'ik' and data.get('group') == 'body':
            with self.lock:
                state = self.state()
            if not state['online']:
                raise ValueError('仿真反馈已断开')
            position_only = bool(data.get('position_only', False))
            values = np.asarray(data['values'], dtype=float)
            if position_only:
                if values.shape not in ((3,), (6,)) or not np.isfinite(values[:3]).all():
                    raise ValueError('请输入有效的 X/Y/Z 数值')
                target = values[:3] / 1000.0
            else:
                if values.shape != (6,) or not np.isfinite(values).all():
                    raise ValueError('请输入有效数值')
                target = np.eye(4)
                target[:3, 3] = values[:3] / 1000.0
                target[:3, :3] = Rotation.from_euler('xyz', values[3:], degrees=True).as_matrix()
            ref_body = [state['q'][n] for n in BODY]
            solution, res = self.body_kine.ik_rad(target, ref_body, position_only=position_only)
            return dict(
                values=solution.tolist(),
                body=None,
                position_error_mm=res.position_error_mm,
                orientation_error_deg=res.orientation_error_deg,
            )
        with self.lock:
            return self._command_locked(data)

    def _command_locked(self,data):
        if data.get('action') == 'stop':
            if self.sim is None or self.sim.poll() is not None:
                raise ValueError('只能关闭此控制台启动的仿真')
            try:
                self.close_sim()
            except subprocess.TimeoutExpired:
                raise RuntimeError('关闭超时，请检查仿真终端')
            return self.state()
        if data.get('action') == 'start':
            self.start_sim()
            return self.state()
        state = self.state()
        if not state['online']:
            raise ValueError('仿真反馈已断开')
        side = data['group']
        names = GROUPS[side]
        values = np.asarray(data['values'],dtype=float)
        if not np.isfinite(values).all():
            raise ValueError('请输入有效数值')
        action = data['action']
        if action == 'ik' and side in self.grips and values.shape == (6,):
            index = int(side == 'right')
            target = np.eye(4)
            target[:3,3] = values[:3]/1000
            target[:3,:3] = Rotation.from_euler('xyz',values[3:],degrees=True).as_matrix()
            q = state['q']
            local = np.linalg.inv(shoulder(index,q)) @ target
            if np.linalg.norm(local[:3,3]) > 1.2:
                raise ValueError('目标超出机械臂工作范围')
            solution = self.kine.ik(index,local,[q[n] for n in names])
            return dict(values=list(solution),body=[q[n] for n in BODY])
        if action == 'grip' and side in self.grips:
            if state['grips'][side] is None or values.shape != (1,) or not 0 <= values[0] <= 98:
                raise ValueError('检查夹爪反馈和开度范围')
            pub = self.grips[side]
            msg = GripperCommand(action=GripperCommand.MOVE,position_m=float(values[0]/1000))
            expected = 'sim_grippers'
        elif action == 'move' and values.shape == (len(names),):
            if data.get('body') is not None and not np.allclose(
                    data['body'],[state['q'][n] for n in BODY],atol=1e-4):
                raise ValueError('躯干位置已变化，请重新逆解')
            for name,v in zip(names,values):
                lo,hi = LIMITS[name]
                if not lo <= v <= hi:
                    raise ValueError(name+' 超出关节限位')
            if side in self.grips:
                index = int(side == 'right')
                values = self.kine.validate_joints(index,values)
            pub = self.arm if side in self.grips else self.body
            msg = JointState(name=names,position=values.tolist())
            msg.header.stamp = self.get_clock().now().to_msg()
            expected = 'gento_sdk_bridge'
        else:
            raise ValueError('命令格式错误')
        endpoints = self.get_subscriptions_info_by_topic(pub.topic_name)
        if [e.node_name for e in endpoints] != [expected] or 'marvin_virtual_controller' not in self.get_node_names():
            raise ValueError('请检查仿真控制器和订阅者')
        pub.publish(msg)
        return dict(sent=True)


class Handler(SimpleHTTPRequestHandler):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,directory=str(HERE/'web'),**kwargs)

    def log_message(self,*args):
        pass

    def reply(self,value,code=200):
        payload = json.dumps(value,allow_nan=False).encode()
        self.send_response(code)
        self.send_header('Content-Type','application/json')
        self.send_header('Cache-Control','no-store')
        self.send_header('Content-Length',str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def do_GET(self):
        if self.path == '/state':
            with node.lock:
                return self.reply(node.state())
        if self.path == '/model':
            return self.reply(dict(xml=XML,groups=GROUPS,limits=LIMITS,wrist=node.kine.wrist_bounds,
                                   bodyLimits=node.body_kine.joint_limits_rad))
        if self.path.startswith('/meshes/') and self.path[8:] in MESHES:
            self.directory = str(MODEL)
        super().do_GET()

    def do_POST(self):
        host = self.headers.get('Host')
        if (self.path != '/command' or host not in ('127.0.0.1:8765','localhost:8765')
                or self.headers.get('Origin') != 'http://'+host
                or self.headers.get_content_type() != 'application/json'):
            return self.send_error(403)
        try:
            size = int(self.headers.get('Content-Length',0))
            if not 0 < size <= 4096:
                return self.send_error(400)
            data = json.loads(self.rfile.read(size))
            self.reply(node.command(data))
        except (KeyError,ValueError,RuntimeError,TypeError,OverflowError,OSError) as exc:
            self.reply(dict(error=str(exc)),400)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--sim', action='store_true', help='启动本机夹爪仿真')
    args = parser.parse_args()
    rclpy.init()
    node = Console()
    server = ThreadingHTTPServer(('127.0.0.1',PORT),Handler)
    threading.Thread(target=rclpy.spin,args=(node,),daemon=True).start()
    print(f'http://127.0.0.1:{PORT}',flush=True)
    try:
        if args.sim:
            node.start_sim()
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        node.close_sim()
        rclpy.try_shutdown()
