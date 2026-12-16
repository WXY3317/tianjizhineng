import json
import importlib.util
import math
import sys
import threading
from unittest.mock import Mock
from array import array
from types import ModuleType, SimpleNamespace

import pytest


def attachment_feedback_pose():
    return SimpleNamespace(pose=SimpleNamespace(position=SimpleNamespace(x=0.,y=0.,z=0.),
        orientation=SimpleNamespace(x=0.,y=0.,z=0.,w=1.)))


class FakeCarNavigation:
    """Protocol-level fake; arrival is explicitly released by the test."""
    def __init__(self, on_start=None):
        self.on_start = on_start or Mock()
        self.state = 'idle'
        self.station = None
        self.request_id = 'sim-car'
        self.events = []
        self.error = None
        self.reason = ''
        self.allow_arrival = False

    def start(self, station):
        self.station = station
        self.state = 'moving'
        self.allow_arrival = False
        self.on_start(SimpleNamespace(data=int(station[1:])))

    def tick(self):
        if self.allow_arrival:
            self.state = 'arrived'


def test_place_photo_request_sent_when_entering_target_wait(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    import scene.node as scene_module
    monkeypatch.setattr(scene_module.mqtt, 'MQTT_ERR_SUCCESS', 0, raising=False)
    scene = SimpleNamespace(place_actions=[], place_mode='placement', place_target=None,
                            state='next', place_photo_request_topic='waitingforphoto',
                            mqtt=Mock(), report=Mock())
    scene.mqtt.publish.return_value.rc = 0
    VisionTargets.send_place_next(scene)
    assert scene.state == 'place_mqtt_wait'
    scene.mqtt.publish.assert_called_once_with('waitingforphoto', 'place', qos=0, retain=False)
    scene.report.assert_called_once_with('place_waiting_for_mqtt')


def import_scene_node(monkeypatch):
    # These tests call callbacks directly; no ROS graph or MQTT broker is needed.
    if importlib.util.find_spec('ament_index_python') is None:
        ament = ModuleType('ament_index_python')
        packages = ModuleType('ament_index_python.packages')
        packages.get_package_share_directory = lambda _: '/tmp/scene'
        ament.packages = packages
        monkeypatch.setitem(sys.modules, 'ament_index_python', ament)
        monkeypatch.setitem(sys.modules, 'ament_index_python.packages', packages)
    if importlib.util.find_spec('builtin_interfaces') is None:
        builtin = ModuleType('builtin_interfaces')
        messages = ModuleType('builtin_interfaces.msg')
        messages.Time = type('Time', (), {'__init__': lambda self: setattr(self, 'sec', 0)})
        builtin.msg = messages
        monkeypatch.setitem(sys.modules, 'builtin_interfaces', builtin)
        monkeypatch.setitem(sys.modules, 'builtin_interfaces.msg', messages)
    if 'paho.mqtt.client' not in sys.modules:
        paho = ModuleType('paho')
        mqtt = ModuleType('paho.mqtt')
        client = ModuleType('paho.mqtt.client')
        paho.mqtt = mqtt
        mqtt.client = client
        monkeypatch.setitem(sys.modules, 'paho', paho)
        monkeypatch.setitem(sys.modules, 'paho.mqtt', mqtt)
        monkeypatch.setitem(sys.modules, 'paho.mqtt.client', client)
    monkeypatch.setattr(sys.modules['paho.mqtt.client'], 'MQTT_ERR_SUCCESS', 0, raising=False)
    if importlib.util.find_spec('rclpy') is None:
        rclpy = ModuleType('rclpy')
        executors = ModuleType('rclpy.executors')
        node = ModuleType('rclpy.node')
        executors.ExternalShutdownException = type('ExternalShutdownException', (Exception,), {})
        node.Node = type('Node', (), {})
        rclpy.executors = executors
        rclpy.node = node
        for name, module in [('rclpy', rclpy), ('rclpy.executors', executors), ('rclpy.node', node)]:
            monkeypatch.setitem(sys.modules, name, module)
        for package, message in [('geometry_msgs', 'PoseStamped'),
                                 ('sensor_msgs', 'JointState'), ('std_msgs', 'String')]:
            parent = ModuleType(package)
            messages = ModuleType(package + '.msg')
            if message == 'JointState':
                class JointState:
                    def __init__(self):
                        self.header = SimpleNamespace(stamp=None)
                        self.name = []
                        self.position = []
                setattr(messages, message, JointState)
            elif message == 'PoseStamped':
                class PoseStamped:
                    def __init__(self):
                        self.header = SimpleNamespace(stamp=None, frame_id='')
                        self.pose = SimpleNamespace(
                            position=SimpleNamespace(x=0., y=0., z=0.),
                            orientation=SimpleNamespace(x=0., y=0., z=0., w=0.))
                setattr(messages, message, PoseStamped)
            else:
                setattr(messages, message, type(message, (), {}))
            parent.msg = messages
            monkeypatch.setitem(sys.modules, package, parent)
            monkeypatch.setitem(sys.modules, package + '.msg', messages)
        setattr(sys.modules['std_msgs.msg'], 'Int8', type('Int8', (), {}))
    if importlib.util.find_spec('std_srvs') is None:
        parent = ModuleType('std_srvs')
        services = ModuleType('std_srvs.srv')
        services.Trigger = type('Trigger', (), {})
        parent.srv = services
        monkeypatch.setitem(sys.modules, 'std_srvs', parent)
        monkeypatch.setitem(sys.modules, 'std_srvs.srv', services)
    if importlib.util.find_spec('gripper') is None:
        parent = ModuleType('gripper')
        messages = ModuleType('gripper.msg')
        messages.GripperCommand = type('GripperCommand', (), {'MOVE': 0, 'ENABLE': 2,
                                                              'position_m': 0.})
        messages.GripperState = type('GripperState', (), {})
        parent.msg = messages
        monkeypatch.setitem(sys.modules, 'gripper', parent)
        monkeypatch.setitem(sys.modules, 'gripper.msg', messages)
    from scene.node import VisionTargets
    return VisionTargets


def test_scene_status_tracks_two_grasps_and_failure(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    import scene.node as scene_module
    monkeypatch.setattr(scene_module, 'String', lambda data: SimpleNamespace(data=data))
    published = []
    scene = SimpleNamespace(
        workflow_state='running',
        status_pub=SimpleNamespace(publish=lambda message: published.append(json.loads(message.data))),
        get_logger=lambda: SimpleNamespace(info=lambda *_: None, warning=lambda *_: None),
    )
    VisionTargets.report(scene, 'grasp_started', grasp=1)
    VisionTargets.report(scene, 'awaiting_second_target', required_arm='right')
    VisionTargets.report(scene, 'grasp_started', grasp=2)
    assert published == [{'state': 'running', 'workpieces': {'left': None, 'right': None}}]
    scene.workpiece_faces = {'left': 'front', 'right': None}
    VisionTargets.report(scene, 'workpiece_attached', arm='left')
    assert published[-1] == {'state': 'running',
                             'workpieces': {'left': 'front', 'right': None}}
    scene.workpiece_faces['left'] = None
    VisionTargets.report(scene, 'post_grasp_completed', arm='right')
    assert published[-1] == {'state': 'scrap_success', 'completed_grasps': 2,
                            'workpieces': {'left': None, 'right': None}}
    VisionTargets.report(scene, 'grasp_started', grasp=1)
    assert published[-1]['state'] == 'running'  # A new cycle clears the prior result.
    VisionTargets.report(scene, 'post_grasp_skipped_completed', arm='right', completed_grasps=1)
    assert published[-1]['state'] == 'scrap_success'
    assert published[-1]['completed_grasps'] == 1
    VisionTargets.report(scene, 'grasp_started', grasp=1)
    VisionTargets.report(scene, 'rejected', reason='gripper fault')
    assert published[-1] == {'state': 'failed', 'reason': 'gripper fault',
                            'workpieces': {'left': None, 'right': None}}


def test_scene_status_periodic_publish_repeats_current_state(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    import scene.node as scene_module
    monkeypatch.setattr(scene_module, 'String', lambda data: SimpleNamespace(data=data))
    published = []
    scene = SimpleNamespace(
        workflow_state='running',
        workpiece_faces={'left': None, 'right': None},
        status_pub=SimpleNamespace(publish=lambda message: published.append(json.loads(message.data))),
        get_logger=lambda: SimpleNamespace(info=lambda *_: None, warning=lambda *_: None),
    )
    VisionTargets.report(scene, 'waiting_for_target')
    VisionTargets.publish_status(scene)
    assert published == [
        {'state': 'running', 'workpieces': {'left': None, 'right': None}},
        {'state': 'running', 'workpieces': {'left': None, 'right': None}},
    ]
    VisionTargets.report(scene, 'post_grasp_skipped_completed', arm='right', completed_grasps=1)
    VisionTargets.publish_status(scene)
    assert published[-2:] == [
        {'state': 'scrap_success', 'workpieces': {'left': None, 'right': None}, 'completed_grasps': 1},
        {'state': 'scrap_success', 'workpieces': {'left': None, 'right': None}, 'completed_grasps': 1},
    ]
    VisionTargets.report(scene, 'rejected', reason='timeout')
    VisionTargets.publish_status(scene)
    assert published[-2:] == [
        {'state': 'failed', 'workpieces': {'left': None, 'right': None}, 'reason': 'timeout'},
        {'state': 'failed', 'workpieces': {'left': None, 'right': None}, 'reason': 'timeout'},
    ]
    VisionTargets.report(scene, 'grasp_started', grasp=1)
    VisionTargets.publish_status(scene)
    assert published[-2:] == [
        {'state': 'running', 'workpieces': {'left': None, 'right': None}},
        {'state': 'running', 'workpieces': {'left': None, 'right': None}},
    ]


def test_scene_launch_defaults_status_publish_rate_to_2hz():
    from pathlib import Path
    launch_path = Path(__file__).resolve().parents[1] / 'launch' / 'scene.launch.py'
    text = launch_path.read_text(encoding='utf-8')
    assert "'status_publish_rate_hz': ('2.0', float)" in text


@pytest.mark.parametrize('state', ['idle', 'awaiting_second_target'])
def test_unsupported_mqtt_label_does_not_block_next_valid_target(monkeypatch, state):
    VisionTargets = import_scene_node(monkeypatch)
    scene = SimpleNamespace(
        state=state, queue_lock=threading.Lock(), queue=None,
        restore_mode=False, attached_workpiece=None, grasp_photo_ready=True,
    )
    def payload(label):
        return json.dumps({
            'label': label,
            'position1': {'x': .6, 'y': -.2, 'z': .4},
            'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1},
        }).encode()
    ignored = payload('有遮挡侧面')
    valid = payload('无遮挡正面')
    VisionTargets.on_message(scene, None, None, SimpleNamespace(retain=False, payload=ignored))
    assert scene.queue is None
    VisionTargets.on_message(scene, None, None,
                             SimpleNamespace(retain=False, payload=payload('其他测试标签')))
    assert scene.queue is None
    VisionTargets.on_message(scene, None, None, SimpleNamespace(retain=False, payload=valid))
    assert scene.queue == valid


def test_grasp_target_waits_for_photo_request_and_accepts_one_target(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    payload = json.dumps({'label': '无遮挡正面',
                          'position1': {'x': .6, 'y': .1, 'z': .4},
                          'position2': {'x': .6, 'y': .1, 'z': .3},
                          'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1}}).encode()
    scene = SimpleNamespace(state='idle', queue_lock=threading.Lock(), queue=None,
                            restore_mode=False, attached_workpiece=None,
                            grasp_photo_ready=False,
                            get_logger=lambda: SimpleNamespace(warning=lambda _: None))
    message = SimpleNamespace(retain=False, payload=payload)
    VisionTargets.on_message(scene, None, None, message)
    assert scene.queue is None
    scene.grasp_photo_ready = True
    VisionTargets.on_message(scene, None, None, message)
    assert scene.queue == payload
    VisionTargets.on_message(scene, None, None, message)
    assert scene.queue == payload


def test_grasp_photo_publish_failure_stops_waiting(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    reports = []
    scene = SimpleNamespace(state='awaiting_second_target', grasp_photo_ready=False,
                            place_photo_request_topic='waitingforphoto',
                            mqtt=SimpleNamespace(publish=lambda *args, **kwargs: SimpleNamespace(rc=4)),
                            report=lambda state, **details: reports.append((state, details)))
    assert not VisionTargets.request_grasp_photo(scene)
    assert scene.state == 'fault' and not scene.grasp_photo_ready
    assert reports[-1][0] == 'rejected'


@pytest.mark.parametrize('state', ['idle', 'awaiting_second_target'])
def test_out_of_range_position2_is_queued_for_tick_routing(monkeypatch, state):
    VisionTargets = import_scene_node(monkeypatch)
    from scene.workpiece_range import load_workpiece_range
    from pathlib import Path
    bounds = load_workpiece_range(Path(__file__).resolve().parents[1] /
                                  'config' / 'workpieceRange.yaml')
    logs = []
    scene = SimpleNamespace(
        state=state, queue_lock=threading.Lock(), queue=None,
        restore_mode=False, attached_workpiece=None, grasp_photo_ready=True,
        workpiece_range=bounds,
        get_logger=lambda: SimpleNamespace(info=logs.append),
    )

    def send(x, y):
        payload = json.dumps({
            'label': '无遮挡背面',
            'position1': {'x': x, 'y': y, 'z': .4},
            'position2': {'x': x, 'y': y, 'z': .3},
            'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1},
        }).encode()
        VisionTargets.on_message(scene, None, None,
                                 SimpleNamespace(retain=False, payload=payload))
        return payload

    for x, y in [(.459, 0), (.981, 0), (.7, -.271), (.7, .271)]:
        scene.queue = None
        message = send(x, y)
        assert scene.queue == message
    assert len(logs) == 4
    assert all(line.startswith('mqtt_target_received: ') for line in logs)
    assert json.loads(logs[-1].split(': ',1)[1])['payload'].encode() == message
    scene.queue = None
    valid = send(.46, bounds['y_max'])
    assert scene.queue == valid


def test_dry_run_uses_body_base_object_targets_without_body_feedback(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    reports = []
    logs = []
    payload = json.dumps({
        'label': '无遮挡背面',
        'position1': {'x': .1, 'y': .2, 'z': .3},
        'position2': {'x': .2, 'y': .3, 'z': .4},
        'orientation': {'x': 0, 'y': .5, 'z': 0, 'w': math.sqrt(.75)},
    }).encode()
    scene = SimpleNamespace(
        state='idle', queue_lock=threading.Lock(), queue=payload,
        control_state='running', dry_run=True, targets=[],
            tool_tip_offset_z_m=.20, body_z_lower_m=.10,
        get_logger=lambda: SimpleNamespace(info=logs.append),
        report=lambda state, **details: reports.append((state, details)),
        send_next=lambda: (_ for _ in ()).throw(AssertionError('Motion path called')),
    )
    VisionTargets.tick(scene)
    assert scene.state == 'idle' and scene.targets == [] and scene.queue is None
    assert reports.pop(0)[0] == 'a2_push_planned'
    assert [state for state, _ in reports] == [
        *(['previewed'] * 8), 'a2_previewed', 'body_shift_previewed', 'body_lower_previewed']
    assert reports[-2][1]['shift_x_m'] == -.20
    assert reports[-1][1]['shift_z_m'] == -.10
    assert set(reports[0][1]) == {'flange_position', 'flange_orientation', 'flow', 'tilt_deg'}
    assert reports[0][1]['flow'] == 'A2'
    assert reports[0][1]['tilt_deg'] == pytest.approx(60.)
    assert reports[0][1]['flange_position'] == pytest.approx((.1495, .3, .72 + .081*math.sin(math.radians(60.)) - .035))
    assert reports[0][1]['flange_orientation'] == pytest.approx((1., 0., 0., 0.))
    assert set(reports[1][1]) == {'flange_position', 'flange_orientation', 'flow', 'tilt_deg'}
    assert reports[1][1]['flange_position'] == pytest.approx((.1495, .3, .62 + .081*math.sin(math.radians(60.)) - .035))
    assert logs == []


@pytest.mark.parametrize('x,expected_x', [(.53, -.15), (.75, .30)])
def test_body_movement_preview_uses_configured_distances(monkeypatch, x, expected_x):
    VisionTargets = import_scene_node(monkeypatch)
    reports = []
    scene = SimpleNamespace(
        state='idle', queue_lock=threading.Lock(),
        queue=json.dumps({
            'label': '无遮挡正面',
            'position1': {'x': x, 'y': .2, 'z': .6},
            'position2': {'x': x, 'y': .2, 'z': .5},
            'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1},
        }).encode(),
        control_state=None, dry_run=True, targets=[], tool_tip_offset_z_m=.2,
        body_x_forward_m=.30, body_x_backward_m=.15, body_z_lower_m=.08,
        report=lambda state, **details: reports.append((state, details)),
    )
    VisionTargets.tick(scene)
    assert reports[-2] == ('body_shift_previewed', {'shift_x_m': expected_x})
    assert reports[-1] == ('body_lower_previewed', {'shift_z_m': -.08})


def test_zero_z_lower_distance_skips_body_motion_for_low_position2(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    sent = []
    scene = SimpleNamespace(
        state='idle', queue_lock=threading.Lock(),
        queue=json.dumps({
            'label': '无遮挡正面',
            'position1': {'x': .69, 'y': -.2, 'z': .53},
            'position2': {'x': .69, 'y': -.2, 'z': .438},
            'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1},
        }).encode(),
        control_state=None, dry_run=False, targets=[], tool_tip_offset_z_m=.2,
        body_z_lower_m=0., report=lambda state, **details: None,
        send_next=lambda: sent.append('arm target'),
    )
    VisionTargets.tick(scene)
    assert sent == ['arm target']
    assert scene.body_lower_m == 0. and not scene.body_lower_used


def test_scene_first_target_uses_ptp_second_uses_cartesian(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    import scene.node as scene_module

    class PoseStamped:
        def __init__(self):
            self.header = SimpleNamespace(stamp=None, frame_id='')
            self.pose = SimpleNamespace(
                position=SimpleNamespace(x=0., y=0., z=0.),
                orientation=SimpleNamespace(x=0., y=0., z=0., w=0.))

    monkeypatch.setattr(scene_module, 'PoseStamped', PoseStamped)
    sent, reports = [], []

    class Publisher:
        def __init__(self, mode):
            self.mode = mode

        def get_subscription_count(self):
            return 1

        def publish(self, message):
            sent.append((self.mode, message))

    turned = (0., 0., math.sqrt(.5), math.sqrt(.5))
    scene = SimpleNamespace(
        targets=[('left', (1., 2., 3.), (0., 0., 0., 1.), (1., 2., 3.)),
                 ('left', (4., 5., 6.), (0., 0., 0., 1.), (4., 5., 6.))],
        target_index=0, yaw_candidates=None, yaw_index=0, position1_solution=None,
        allow_tool_z_rotation=False, restore_mode=False,
        target_publishers={'left': Publisher('cartesian'), 'right': Publisher('cartesian')},
        ptp_publishers={'left': Publisher('ptp'), 'right': Publisher('ptp')},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(
                to_msg=lambda: __import__('builtin_interfaces.msg', fromlist=['Time']).Time())),
        report=lambda state, **details: reports.append((state, details)),
    )
    VisionTargets.send_next(scene)
    assert sent[0][0] == 'ptp' and reports[-1][1]['motion_mode'] == 'ptp'
    scene.targets.pop(0)
    scene.target_index = 1
    scene.position1_solution = (90., turned)
    scene.yaw_candidates = None
    VisionTargets.send_next(scene)
    assert sent[1][0] == 'cartesian' and reports[-1][1]['motion_mode'] == 'cartesian'
    assert tuple(getattr(sent[1][1].pose.orientation, axis) for axis in 'xyzw') == turned
    assert reports[-1][1]['tool_z_rotation_deg'] == 90.
    assert len(scene.yaw_candidates) == 1  # No alternate rotation at position2.


def test_scene_uses_position1_arm_for_both_positions(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    reports, sent = [], []
    payload = json.dumps({
        'label': '无遮挡正面',
        'position1': {'x': .69, 'y': .2, 'z': .6},
        'position2': {'x': .69, 'y': -.2, 'z': .6},
        'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1},
    }).encode()
    scene = SimpleNamespace(
        state='idle', queue_lock=threading.Lock(), queue=payload,
        control_state=None, dry_run=False, targets=[], tool_tip_offset_z_m=.2,
        report=lambda state, **details: reports.append((state, details)),
        send_next=lambda: sent.append(tuple(scene.targets)),
    )
    VisionTargets.tick(scene)
    assert [side for side, *_ in sent[0]] == ['left', 'left']


@pytest.mark.parametrize('y,side,j6', [(0., 'left', -.5), (.05, 'left', -.5), (.06, 'left', -.5), (.10, 'left', -.5),
                                      (-.01, 'right', .5), (-.05, 'right', .5),
                                      (-.05707584081460777, 'right', .5), (-.06, 'right', .5), (-.10, 'right', .5)])
def test_center_target_moves_body_before_arm(monkeypatch, y, side, j6):
    VisionTargets = import_scene_node(monkeypatch)
    sent, reports = [], []
    payload = json.dumps({
        'label': '无遮挡正面',
        'position1': {'x': .6, 'y': y, 'z': .6},
        'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1},
    }).encode()
    scene = SimpleNamespace(
        state='idle', queue_lock=threading.Lock(), queue=payload,
        control_state=None, dry_run=False, targets=[], tool_tip_offset_z_m=.2,
        right_post_grasp_joints=None, left_handover_joints=None,
        body_joint_publisher=SimpleNamespace(get_subscription_count=lambda: 1,
                                             publish=sent.append),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: object())),
        report=lambda state, **details: reports.append((state, details)),
        send_next=lambda: sent.append('arm target'),
        current_body_joints=lambda: (.12, .72, -1.34, -.18, .06, .2),
        body_pre_grasp_joints=lambda arm: VisionTargets.body_pre_grasp_joints(scene, arm),
        preset_targets=[], joint_restore_steps=None, post_grasp_targets=[],
        last_task_id=None,
    )
    scene.send_body_pre_grasp = lambda arm: VisionTargets.send_body_pre_grasp(scene, arm)
    VisionTargets.tick(scene)
    assert len(sent) == 1 and sent[0].position == pytest.approx(
        [.12, .72, -1.34, -.18, .06, j6])
    assert scene.body_pre_grasp_pending and scene.state == 'waiting'
    assert scene.targets[0][0] == side
    VisionTargets.on_control_status(scene, SimpleNamespace(
        data=json.dumps({'state': 'completed', 'task_id': 'body-1'})))
    assert scene.state == 'next' and not scene.body_pre_grasp_pending
    scene.next_at = 0.
    VisionTargets.tick(scene)
    assert sent[-1] == 'arm target'


@pytest.mark.parametrize('x,y,shift,turn', [
    (.50, .08, -.20, True), (.5001, .0801, 0., False),
    (.80, -.08, .25, True), (.7999, -.0801, .10, False),
])
def test_configured_x_and_first_y_boundaries(monkeypatch, x, y, shift, turn):
    VisionTargets = import_scene_node(monkeypatch)
    reports = []
    payload = json.dumps({
        'label': '无遮挡正面',
        'position1': {'x': x, 'y': y, 'z': .6},
        'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1},
    }).encode()
    scene = SimpleNamespace(
        state='idle', queue_lock=threading.Lock(), queue=payload,
        control_state=None, dry_run=True, targets=[], tool_tip_offset_z_m=.2,
        body_x_backward_threshold_m=.50, body_x_forward_threshold_m=.80,
        body_j6_y_min_m=-.08, body_j6_y_max_m=.08,
        report=lambda event, **details: reports.append((event, details)),
    )
    VisionTargets.tick(scene)
    assert scene.body_shift_m == pytest.approx(shift)
    assert any(event == 'body_pre_grasp_previewed' for event, _ in reports) == turn


@pytest.mark.parametrize('x,y,shift', [
    (.6999, .20, 0.), (.70, -.15, .10), (.70, 0., .10),
    (.70, .15, .10), (.8399, -.20, .10), (.8399, 0., .10),
    (.84, 0., .25),
])
def test_mid_x_forward_shift_for_all_y(monkeypatch, x, y, shift):
    VisionTargets = import_scene_node(monkeypatch)
    payload = json.dumps({
        'label': '无遮挡正面',
        'position1': {'x': x, 'y': y, 'z': .6},
        'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1},
    }).encode()
    scene = SimpleNamespace(
        state='idle', queue_lock=threading.Lock(), queue=payload,
        control_state=None, dry_run=True, targets=[], tool_tip_offset_z_m=.2,
        body_x_backward_threshold_m=.53, body_x_forward_threshold_m=.84,
        body_x_mid_forward_threshold_m=.70,
        body_x_mid_forward_m=.10,
        report=lambda *args, **kwargs: None,
    )
    VisionTargets.tick(scene)
    assert scene.body_shift_m == pytest.approx(shift)


@pytest.mark.parametrize('first_arm,y,expected_arm', [
    ('left', .05, 'right'), ('left', .20, 'right'),
    ('right', -.050001, 'left'), ('right', -.20, 'left'),
])
def test_second_target_outside_allowed_side_sends_no_without_motion(monkeypatch, first_arm, y, expected_arm):
    VisionTargets = import_scene_node(monkeypatch)
    reports, sent = [], []
    payload = json.dumps({
        'label': '无遮挡正面',
        'position1': {'x': .52, 'y': y, 'z': .44},
        'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1},
    }).encode()
    scene = SimpleNamespace(
        state='awaiting_second_target', front_grasp_arms=[first_arm], back_first_arm=None,
        queue_lock=threading.Lock(), queue=payload, control_state='completed', dry_run=False,
        targets=[], attached_workpiece=(first_arm, 0.),
        arm_positions={('home', 'left'): (0.,) * 7, ('home', 'right'): (0.,) * 7},
        report=lambda event, **details: reports.append((event, details)),
        send_next=lambda: sent.append('arm'), send_body_shift=lambda: sent.append('body'),
    )
    scene.mqtt = Mock()
    scene.mqtt.publish.return_value.rc = 0
    scene.place_photo_request_topic = 'waitingforphoto'
    scene.grasp_photo_ready = True
    VisionTargets.tick(scene)
    assert scene.state == 'awaiting_second_target' and scene.queue is None
    assert scene.front_grasp_arms == [first_arm] and scene.targets == [] and not sent and scene.grasp_photo_ready
    assert reports[-1][0] == 'second_target_out_of_range_ignored'
    assert reports[-1][1]['arm'] == expected_arm


    scene.mqtt.publish.assert_called_once_with('waitingforphoto', 'no', qos=0, retain=False)

def test_second_right_outside_center_shifts_x_without_turning_j6(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    sent = []
    payload = json.dumps({
        'label': '无遮挡正面',
        'position1': {'x': .52, 'y': -.11, 'z': .44},
        'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1},
    }).encode()
    scene = SimpleNamespace(
        state='awaiting_second_target', front_grasp_arms=['left'],
        back_first_arm=None, queue_lock=threading.Lock(), queue=payload,
        control_state='completed', dry_run=False, targets=[],
        tool_tip_offset_z_m=.2, attached_workpiece=('left', 0.),
        report=lambda state, **details: None,
        send_body_shift=lambda: sent.append('x_shift'),
        send_body_pre_grasp=lambda side: (_ for _ in ()).throw(
            AssertionError('Second grasp must not use the small-angle J6 preset')),
        send_second_body_turn=lambda side, target_j6_rad=None: (_ for _ in ()).throw(
            AssertionError('Y outside the center range must not trigger a J6 turn')),
    )
    VisionTargets.tick(scene)
    assert sent == ['x_shift'] and scene.targets[0][0] == 'right'
    assert scene.body_shift_m == pytest.approx(-.20)


@pytest.mark.parametrize('y,side', [(.100001, 'left'), (-.100001, 'right')])
def test_body_turn_range_excludes_values_outside_ten_cm(monkeypatch, y, side):
    VisionTargets = import_scene_node(monkeypatch)
    sent = []
    payload = json.dumps({
        'label': '无遮挡正面',
        'position1': {'x': .6, 'y': y, 'z': .6},
        'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1},
    }).encode()
    scene = SimpleNamespace(
        state='idle', queue_lock=threading.Lock(), queue=payload,
        control_state=None, dry_run=False, targets=[], tool_tip_offset_z_m=.2,
        report=lambda state, **details: None,
        send_next=lambda: sent.append(scene.targets[0][0]),
    )
    VisionTargets.tick(scene)
    assert sent == [side]


@pytest.mark.parametrize('x,shift', [(.53, -.20), (.530001, 0.), (.70, .10),
                                    (.749999, .10), (.75, .25), (.85, .25)])
def test_x_target_shifts_body_before_arm(monkeypatch, x, shift):
    VisionTargets = import_scene_node(monkeypatch)
    sent, reports = [], []
    payload = json.dumps({
        'label': '无遮挡正面',
        'position1': {'x': x, 'y': .11, 'z': .6},
        'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1},
    }).encode()
    publisher = SimpleNamespace(get_subscription_count=lambda: 1, publish=sent.append)
    scene = SimpleNamespace(
        state='idle', queue_lock=threading.Lock(), queue=payload,
        control_state=None, dry_run=False, targets=[], tool_tip_offset_z_m=.2,
        right_post_grasp_joints=None, left_handover_joints=None,
        body_pose_publisher=publisher, body_pose_feedback=None,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: object())),
        report=lambda state, **details: reports.append((state, details)),
        send_next=lambda: sent.append('arm target'),
        preset_targets=[], joint_restore_steps=None, post_grasp_targets=[],
        last_task_id=None,
    )
    pose = SimpleNamespace(header=SimpleNamespace(frame_id='body_base'), pose=SimpleNamespace(
        position=SimpleNamespace(x=.3, y=.02, z=.6),
        orientation=SimpleNamespace(x=0., y=0., z=0., w=1.)))
    VisionTargets.on_body_pose(scene, pose)
    scene.send_body_shift = lambda: VisionTargets.send_body_shift(scene)
    VisionTargets.tick(scene)
    if not shift:
        assert sent == ['arm target']
        return
    assert len(sent) == 1 and sent[0].pose.position.x == pytest.approx(.3 + shift)
    assert sent[0].pose.position.y == .02 and sent[0].pose.position.z == .6
    assert scene.body_shift_pending and scene.state == 'waiting'
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'body-shift'})))
    scene.next_at = 0.
    VisionTargets.tick(scene)
    assert sent[-1] == 'arm target'


def test_low_position2_lowers_body_after_x_shift_before_arm(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    sent, reports = [], []
    payload = json.dumps({
        'label': '无遮挡正面',
        'position1': {'x': .8, 'y': -.2, 'z': .6},
        'position2': {'x': .8, 'y': -.2, 'z': .5},
        'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1},
    }).encode()
    scene = SimpleNamespace(
        state='idle', queue_lock=threading.Lock(), queue=payload,
        control_state=None, dry_run=False, targets=[], tool_tip_offset_z_m=.2,
        body_z_lower_m=.10,
        body_pose_publisher=SimpleNamespace(get_subscription_count=lambda: 1,
                                            publish=sent.append),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: object())),
        report=lambda state, **details: reports.append((state, details)),
        send_next=lambda: sent.append('arm target'),
        preset_targets=[], joint_restore_steps=None, post_grasp_targets=[],
        last_task_id=None,
    )
    scene.send_body_shift = lambda: VisionTargets.send_body_shift(scene)
    scene.send_body_lower = lambda: VisionTargets.send_body_lower(scene)
    pose = SimpleNamespace(header=SimpleNamespace(frame_id='body_base'), pose=SimpleNamespace(
        position=SimpleNamespace(x=-.05, y=0., z=.7),
        orientation=SimpleNamespace(x=0., y=0., z=0., w=1.)))
    VisionTargets.on_body_pose(scene, pose)
    VisionTargets.tick(scene)
    assert sent[0].pose.position.x == pytest.approx(.20)
    assert sent[0].pose.position.z == pytest.approx(.7)
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'x-shift'})))
    pose.pose.position.x = .20
    VisionTargets.on_body_pose(scene, pose)
    scene.next_at = 0.
    VisionTargets.tick(scene)
    assert sent[1].pose.position.x == pytest.approx(.20)
    assert sent[1].pose.position.z == pytest.approx(.6)
    assert scene.body_lower_pending and scene.body_lower_used
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'z-lower'})))
    scene.next_at = 0.
    VisionTargets.tick(scene)
    assert sent[2] == 'arm target'
    assert [state for state, _ in reports if state.endswith('_completed')] == [
        'body_shift_completed', 'body_lower_completed']


def test_center_target_body_rejection_stops_before_arm(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    sent, reports = [], []
    scene = SimpleNamespace(
        state='waiting', body_pre_grasp_pending=True, waiting_task_id=None,
        last_task_id=None, targets=[('left', (), (), ())], saw_motion=False,
        report=lambda state, **details: reports.append((state, details)),
        send_next=lambda: sent.append('arm target'),
    )
    VisionTargets.on_control_status(scene, SimpleNamespace(
        data=json.dumps({'state': 'rejected', 'task_id': 'body-1', 'reason': 'limit'})))
    assert scene.state == 'idle' and scene.targets == [] and sent == []
    assert reports[-1][0] == 'rejected'


def test_back_right_requires_handover_joints_only_for_same_arm_second_target(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    reports = []
    payload = json.dumps({
        'label': '无遮挡背面',
        'position1': {'x': .5, 'y': -.2, 'z': .6},
        'position2': {'x': .5, 'y': -.2, 'z': .5},
        'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1},
    }).encode()
    scene = SimpleNamespace(
        state='awaiting_second_target', queue_lock=threading.Lock(), queue=payload,
        control_state=None, dry_run=False, targets=[], back_first_arm='right',
        front_grasp_arms=[], right_post_grasp_joints=None, left_handover_joints=None,
        report=lambda state, **details: reports.append((state, details)),
    )
    VisionTargets.tick(scene)
    assert scene.state == 'awaiting_second_target'
    assert reports[-1][0] == 'rejected'
    assert 'right_post_grasp_joints' in reports[-1][1]['reason']


def test_back_right_queues_reverse_handover_after_attach(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    reports = []
    scene = SimpleNamespace(
        grasp_target=('right', 30.), position1_goal=('right', (.1, -.2, .3), (0., 0., 0., 1.)),
        vision_label='无遮挡背面', state='idle', queue=None, gripper_pending=None,
        attached_workpiece=None, control_state='completed',
        target_publishers={'right': SimpleNamespace(get_subscription_count=lambda: 1)},
        joint_publishers={side: SimpleNamespace(get_subscription_count=lambda: 1)
                          for side in ('left', 'right')},
        body_joint_publisher=SimpleNamespace(get_subscription_count=lambda: 1),
        current_arm_pose=lambda side: attachment_feedback_pose(),
        publish_workpiece_pose=lambda pose: None,
        arm_positions={('pre', 'right'): (1.,) * 7,
                       ('body_photo', 'body_pose_ptp'): ((-.05, 0., .6), (0., 0., 0., 1.))},
        right_post_grasp_joints=(2.,) * 7,
        send_post_grasp_next=lambda: True,
        report=lambda state, **details: reports.append((state, details)),
    )
    response = SimpleNamespace(success=None, message='')
    scene.grasp_workpiece_pose = ((0.,0.,.2),(0.,0.,0.,1.))
    scene.tool_tip_offset_z_m = .2
    VisionTargets.attach_workpiece(scene, None, response)
    assert response.success
    assert [step[0] for step in scene.post_grasp_targets] == [
        'right_retreat', 'body_j4_clearance',
        'right_grasp_pre', 'body_photo_restore']
    assert scene.back_first_arm == 'right'
    assert scene.workpiece_faces == {'left': None, 'right': 'back'}


def test_workpiece_pose_tracks_flange_only_while_attached(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    import scene.node as scene_module

    class PoseStamped:
        def __init__(self):
            self.header = SimpleNamespace(stamp=None, frame_id='')
            self.pose = SimpleNamespace(
                position=SimpleNamespace(x=0., y=0., z=0.),
                orientation=SimpleNamespace(x=0., y=0., z=0., w=0.))

    monkeypatch.setattr(scene_module, 'PoseStamped', PoseStamped)
    published, reports, cartesian, joints, body_joints, body_poses = [], [], [], [], [], []
    photo_requests = Mock()
    photo_requests.publish.return_value.rc = 0
    now = [100 * 10**9]
    scene = SimpleNamespace(
        arm_poses={}, grasp_target=('left', 90.), attached_workpiece=None,
        position1_goal=('left', (.4, .2, .5), (0., 0., 0., 1.)),
        right_handover_joints=(.1,) * 7,
        left_post_grasp_joints=(2.845654625621635, 0.4907167724907257,
                                -2.826141844584338, -1.5708835932574963,
                                -2.0122948143793824, 0.49986229777117597,
                                -1.035084966187757),
        arm_positions={('pre', 'left'): (1., .8, -2., -1., 0., 0., 0.),
                       ('body_photo', 'body_pose_ptp'): ((-.05, 0., .6), (0., 0., 0., 1.))},
        post_grasp_targets=[], control_state='completed',
        target_publishers={'left': SimpleNamespace(get_subscription_count=lambda: 1, publish=cartesian.append)},
        joint_publishers={'left': SimpleNamespace(get_subscription_count=lambda: 1, publish=joints.append),
                          'right': SimpleNamespace(get_subscription_count=lambda: 1)},
        body_joint_publisher=SimpleNamespace(get_subscription_count=lambda: 1, publish=body_joints.append),
        body_pose_publisher=SimpleNamespace(get_subscription_count=lambda: 1,
                                            publish=body_poses.append),
        body_pose_ptp_publisher=SimpleNamespace(get_subscription_count=lambda: 0),
        state='idle', queue=None, tool_tip_offset_z_m=.2,
        max_arm_pose_age_ns=500_000_000,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=now[0], to_msg=lambda: None)),
        current_arm_pose=lambda side: VisionTargets.current_arm_pose(scene, side),
        current_arm_joints=lambda side: (0., .2, .3, .4, .5, .6, .7),
        current_body_joints=lambda: (0., 0., 0., -.2, 0., 0.),
        publish_workpiece_pose=lambda msg: VisionTargets.publish_workpiece_pose(scene, msg),
        send_post_grasp_next=lambda: VisionTargets.send_post_grasp_next(scene),
        workpiece_pose_pub=SimpleNamespace(publish=published.append),
        report=lambda state, **details: reports.append((state, details)),
        mqtt=photo_requests, place_photo_request_topic='waitingforphoto',
    )
    flange = PoseStamped()
    flange.header.frame_id = 'body_base'
    flange.header.stamp = SimpleNamespace(sec=100, nanosec=0)
    flange.pose.orientation.z = math.sqrt(.5)
    flange.pose.orientation.w = math.sqrt(.5)
    scene.arm_poses['left'] = flange
    response = SimpleNamespace(success=None, message='')
    scene.grasp_workpiece_pose = ((0.,0.,.2),(0.,0.,0.,1.))
    scene.tool_tip_offset_z_m = .2
    VisionTargets.attach_workpiece(scene, None, response)
    assert response.success and scene.attached_workpiece == ('left', 90.)
    assert len(cartesian) == 1 and not joints
    assert cartesian[0].pose.position.x == pytest.approx(.4)
    assert published[-1].pose.position.z == pytest.approx(.2)
    assert published[-1].pose.orientation.w == pytest.approx(1.)

    now[0] = 101 * 10**9
    flange.header.stamp = SimpleNamespace(sec=101, nanosec=0)
    flange.pose.position.x = .1
    flange.pose.position.y = .2
    flange.pose.position.z = .3
    VisionTargets.on_arm_pose(scene, 'left', flange)
    assert len(published) == 2
    assert published[-1].header.stamp == flange.header.stamp
    assert tuple(getattr(published[-1].pose.position, axis) for axis in 'xyz') == pytest.approx((.1, .2, .5))
    assert reports[-1][0] == 'post_grasp_sent'

    scene.last_task_id = 'previous'
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'retreat-task'})))
    assert scene.state == 'next' and [step[0] for step in scene.post_grasp_targets] == [
        'body_j4_clearance', 'pre', 'body_photo_restore']
    scene.next_at = 0.
    VisionTargets.tick(scene)
    assert not joints
    assert len(body_joints) == 1 and body_joints[0].position[3] == pytest.approx(.05)
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'j4-task'})))
    scene.next_at = 0.
    VisionTargets.tick(scene)
    assert len(joints) == 1 and list(joints[0].position) == [1., .8, -2., -1., 0., 0., 0.]
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'pre-task'})))
    assert scene.state == 'next' and not body_poses
    scene.next_at = 0.
    VisionTargets.tick(scene)
    assert len(body_poses) == 1 and body_poses[0].pose.position.x == pytest.approx(-.05)
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'body-photo-task'})))
    assert scene.state == 'awaiting_second_target'
    assert reports[-1] == ('awaiting_second_target', {'required_arm': 'left'})
    photo_requests.publish.assert_called_once_with('waitingforphoto', 'grasp', qos=0, retain=False)
    assert len(body_joints) == 1
    VisionTargets.detach_workpiece(scene, None, response)
    assert not response.success and scene.attached_workpiece == ('left', 90.)


def test_post_grasp_body_rejection_stops_transfer(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    reports = []
    scene = SimpleNamespace(
        state='waiting', control_state='running', last_task_id='pre-task',
        waiting_task_id=None, preset_targets=[],
        post_grasp_targets=[('body_zero', 'body_joints', (0.,) * 6, None),
                            ('transfer', 'joints', (1.,) * 7, None)],
        report=lambda state, **details: reports.append((state, details)),
    )
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'rejected', 'task_id': 'body-task', 'reason': 'body joint limit'})))
    assert scene.state == 'idle' and scene.post_grasp_targets == []
    assert reports[-1][0] == 'rejected'
    assert 'body_zero' in reports[-1][1]['reason']


def test_arm_position_moves_both_arms_in_one_task_and_rejects_other_values(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    reports, sent = [], []

    class Publisher:
        def __init__(self, side):
            self.side = side

        def get_subscription_count(self):
            return 1

        def publish(self, message):
            # ROS stores JointState.position as an array, which JSON cannot serialize.
            message.position = array('d', message.position)
            sent.append((self.side, message))

    scene = SimpleNamespace(
        dry_run=False, state='idle', queue=None, queue_lock=threading.Lock(),
        restore_mode=False, control_state='completed', preset_targets=[], preset_name=None,
        joint_publishers={side: Publisher(side) for side in ('left', 'right')},
        dual_joint_publisher=Publisher('both'),
        arm_positions={0: 'init', 1: 'pre', 9: 'home'}
        | {('init', side): (0.,) * 7 for side in ('left', 'right')}
        | {('pre', 'left'): (1.,) * 7, ('pre', 'right'): (2.,) * 7}
        | {('home', 'left'): (3.,) * 7, ('home', 'right'): (4.,) * 7},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(
                to_msg=lambda: __import__('builtin_interfaces.msg', fromlist=['Time']).Time())),
        report=lambda state, **details: reports.append((state, json.loads(json.dumps(details)))),
        send_preset_next=lambda: VisionTargets.send_preset_next(scene),
        last_task_id='previous', joint_restore_steps=None,
    )
    VisionTargets.on_arm_position(scene, SimpleNamespace(data=2))
    assert not sent and reports[-1][0] == 'rejected'

    VisionTargets.on_arm_position(scene, SimpleNamespace(data=1))
    assert len(sent) == 1 and sent[0][0] == 'both'
    assert list(sent[0][1].position) == [1.] * 7 + [2.] * 7
    assert len(sent[0][1].name) == 14
    assert sent[0][1].header.stamp.sec == 0
    VisionTargets.on_arm_position(scene, SimpleNamespace(data=0))
    assert len(sent) == 1 and reports[-1][0] == 'rejected'

    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'dual-task'})))
    assert scene.state == 'idle' and scene.preset_targets == []
    assert reports[-1] == ('arm_position_completed', {'position': 'pre'})

    VisionTargets.on_arm_position(scene, SimpleNamespace(data=9))
    assert len(sent) == 2 and sent[-1][0] == 'both'
    assert list(sent[-1][1].position) == [3.] * 7 + [4.] * 7


def test_arm_position_single_arm_preset_uses_its_own_joint_topic(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    sent = []
    publisher = lambda side: SimpleNamespace(
        get_subscription_count=lambda: 1,
        publish=lambda message: sent.append((side, message)))
    scene = SimpleNamespace(
        dry_run=False, state='idle', queue=None, queue_lock=threading.Lock(),
        restore_mode=False, control_state='completed', preset_targets=[], preset_name=None,
        joint_publishers={'left': publisher('left'), 'right': publisher('right')},
        dual_joint_publisher=publisher('both'),
        arm_positions={4: 'workpiece_place_left',
                       ('workpiece_place_left', 'left'): (1.,) * 7},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: None)),
        report=lambda event, **details: None,
        send_preset_next=lambda: VisionTargets.send_preset_next(scene),
    )
    VisionTargets.on_arm_position(scene, SimpleNamespace(data=4))
    assert len(sent) == 1 and sent[0][0] == 'left'
    assert sent[0][1].position == [1.] * 7


def test_start_topic_runs_pre_then_body_photo_and_keeps_individual_presets(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    sent, reports, gripper_sent = [], [], []
    photo_requests = Mock()
    photo_requests.publish.return_value.rc = 0
    publisher = SimpleNamespace(get_subscription_count=lambda: 1, publish=sent.append)
    gripper_publisher = lambda side: SimpleNamespace(
        get_subscription_count=lambda: 1,
        publish=lambda command: gripper_sent.append((side, command.action, command.position_m)))
    scene = SimpleNamespace(
        dry_run=False, state='idle', queue=None, queue_lock=threading.Lock(),
        restore_mode=False, control_state='completed', preset_targets=[], preset_name=None,
        start_sequence_stage=None, attached_workpiece=None, gripper_pending=None,
        gripper_publishers={side: gripper_publisher(side) for side in ('left', 'right')},
        dual_joint_publisher=publisher,
        body_pose_publisher=publisher,
        arm_positions={1: 'pre', 2: 'body_photo',
                       ('pre', 'left'): (1.,) * 7, ('pre', 'right'): (2.,) * 7,
                       ('body_photo', 'body_pose_ptp'): ((-.05, 0., .6), (0., 0., 0., 1.))},
        current_body_joints=lambda: (0.,) * 6,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: object())),
        report=lambda state, **details: reports.append((state, details)),
        send_gripper=lambda side, position, step: VisionTargets.send_gripper(
            scene, side, position, step),
        send_parallel_grippers=lambda sequence: VisionTargets.send_parallel_grippers(scene, sequence),
        send_preset_next=lambda: VisionTargets.send_preset_next(scene),
        last_task_id=None, waiting_task_id=None, post_grasp_targets=[], joint_restore_steps=None,
        mqtt=photo_requests, place_photo_request_topic='waitingforphoto',
    )
    scene.grasp_entry_arrived = True
    VisionTargets.handle_start(scene, SimpleNamespace(data='grasp'), station_verified=True)
    assert gripper_sent == [('left', 0, 0.), ('right', 0, 0.)] and not sent
    feedback = SimpleNamespace(valid=True, error_code=0, enabled=True, at_target=True,
                               position_m=0., target_position_m=0.)
    scene.parallel_gripper_pending = {'left': -100., 'right': -100.}
    VisionTargets.on_gripper_state(scene, 'left', feedback)
    assert gripper_sent == [('left', 0, 0.), ('right', 0, 0.)] and not sent
    VisionTargets.on_gripper_state(scene, 'right', feedback)
    assert len(sent) == 1 and sent[0].position == [1.] * 7 + [2.] * 7
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'pre-task'})))
    assert scene.state == 'next' and scene.start_sequence_stage == 'body_photo'
    scene.next_at = 0.
    VisionTargets.tick(scene)
    assert len(sent) == 2 and sent[1].pose.position.x == pytest.approx(-.05)
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'photo-task'})))
    assert scene.state == 'idle' and scene.start_sequence_stage is None
    assert reports[-1][0] == 'start_completed'
    photo_requests.publish.assert_called_once_with('waitingforphoto', 'grasp', qos=0, retain=False)
    assert scene.grasp_photo_ready
    VisionTargets.on_arm_position(scene, SimpleNamespace(data=1))
    assert len(sent) == 3 and scene.state == 'waiting'


def test_start_topic_stops_after_pre_rejection(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    sent, reports = [], []
    publisher = SimpleNamespace(get_subscription_count=lambda: 1, publish=sent.append)
    gripper_publisher = SimpleNamespace(get_subscription_count=lambda: 1, publish=lambda _: None)
    scene = SimpleNamespace(
        dry_run=False, state='idle', queue=None, queue_lock=threading.Lock(),
        restore_mode=False, control_state='completed', preset_targets=[], preset_name=None,
        start_sequence_stage=None, gripper_pending=None,
        gripper_publishers={'left': gripper_publisher, 'right': gripper_publisher},
        dual_joint_publisher=publisher,
        arm_positions={1: 'pre', ('pre', 'left'): (1.,) * 7, ('pre', 'right'): (2.,) * 7},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: object())),
        report=lambda state, **details: reports.append((state, details)),
        send_gripper=lambda side, position, step: VisionTargets.send_gripper(
            scene, side, position, step),
        send_parallel_grippers=lambda sequence: VisionTargets.send_parallel_grippers(scene, sequence),
        send_preset_next=lambda: VisionTargets.send_preset_next(scene),
        last_task_id=None, waiting_task_id=None,
    )
    scene.grasp_entry_arrived = True
    VisionTargets.handle_start(scene, SimpleNamespace(data='grasp'), station_verified=True)
    feedback = SimpleNamespace(valid=True, error_code=0, enabled=True, at_target=True,
                               position_m=0., target_position_m=0.)
    scene.parallel_gripper_pending = {'left': -100., 'right': -100.}
    VisionTargets.on_gripper_state(scene, 'left', feedback)
    VisionTargets.on_gripper_state(scene, 'right', feedback)
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'rejected', 'task_id': 'pre-task', 'reason': 'joint limit'})))
    assert len(sent) == 1 and scene.start_sequence_stage is None and scene.state == 'idle'
    assert reports[-1][0] == 'rejected'


@pytest.mark.parametrize('home_id', [9, 11])
def test_end_topic_zeros_body_then_homes_both_arms_then_closes_grippers_together(monkeypatch, home_id):
    VisionTargets = import_scene_node(monkeypatch)
    published, gripper_sent, reports = [], [], []
    publisher = SimpleNamespace(get_subscription_count=lambda: 1, publish=published.append)
    gripper_publisher = lambda side: SimpleNamespace(
        get_subscription_count=lambda: 1,
        publish=lambda command: gripper_sent.append((side, command.action, command.position_m)))
    scene = SimpleNamespace(
        dry_run=False, state='idle', queue=None, queue_lock=threading.Lock(),
        restore_mode=False, control_state='completed', preset_targets=[], preset_name=None,
        start_sequence_stage=None, attached_workpiece=None, gripper_pending=None,
        parallel_gripper_pending={}, gripper_publishers={side: gripper_publisher(side)
                                                    for side in ('left', 'right')},
        body_joint_publisher=publisher, dual_joint_publisher=publisher,
        arm_positions={3: 'body_home', ('body_home', 'body_joints'): (0.,) * 6,
                       home_id: 'home', ('home', 'left'): (1.,) * 7,
                       ('home', 'right'): (2.,) * 7},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: object())),
        report=lambda state, **details: reports.append((state, details)),
        send_preset_next=lambda: VisionTargets.send_preset_next(scene),
        send_parallel_grippers=lambda sequence: VisionTargets.send_parallel_grippers(scene, sequence),
        last_task_id=None, waiting_task_id=None, post_grasp_targets=[], joint_restore_steps=None,
    )
    VisionTargets.on_start(scene, SimpleNamespace(data='end'))
    assert len(published) == 1 and list(published[0].position) == [0.] * 6
    assert not gripper_sent
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'body-task'})))
    assert scene.start_sequence_stage == 'end_home' and scene.state == 'next'
    scene.next_at = 0.
    VisionTargets.tick(scene)
    assert len(published) == 2 and list(published[1].position) == [1.] * 7 + [2.] * 7
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'home-task'})))
    assert scene.start_sequence_stage == 'end_grippers' and not gripper_sent
    scene.next_at = 0.
    VisionTargets.tick(scene)
    assert gripper_sent == [('left', 0, 0.), ('right', 0, 0.)]
    assert set(scene.parallel_gripper_pending) == {'left', 'right'}
    for side in ('left', 'right'):
        scene.parallel_gripper_pending[side] = -100.
    feedback = SimpleNamespace(valid=True, error_code=0, enabled=True, at_target=True,
                               position_m=0., target_position_m=0.)
    VisionTargets.on_gripper_state(scene, 'right', feedback)
    assert scene.state == 'parallel_gripper_waiting' and set(scene.parallel_gripper_pending) == {'left'}
    assert not any(event == 'end_completed' for event, _ in reports)
    VisionTargets.on_gripper_state(scene, 'left', feedback)
    assert scene.state == 'idle' and scene.start_sequence_stage is None
    assert reports[-1][0] == 'end_completed'


def test_end_gripper_failure_stops_sequence(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    reports = []
    scene = SimpleNamespace(
        state='parallel_gripper_waiting', start_sequence_stage='end_grippers',
        parallel_gripper_pending={'left': -100., 'right': -100.},
        report=lambda state, **details: reports.append((state, details)),
    )
    VisionTargets.on_gripper_state(scene, 'left', SimpleNamespace(
        valid=False, error_code=1, enabled=False))
    assert scene.state == 'fault' and scene.start_sequence_stage is None
    assert scene.parallel_gripper_pending == {} and reports[-1][0] == 'rejected'


def test_start_topic_does_not_claim_an_existing_preset(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    reports = []
    scene = SimpleNamespace(
        state='waiting', preset_name='pre', start_sequence_stage=None,
        report=lambda state, **details: reports.append((state, details)),
    )
    VisionTargets.on_start(scene, SimpleNamespace(data='start'))
    assert scene.start_sequence_stage is None
    assert reports[-1][0] == 'rejected'


def test_arm_position_stops_after_rejected_first_arm(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    reports = []
    scene = SimpleNamespace(
        state='waiting', control_state='running', last_task_id='old',
        waiting_task_id='left-task', preset_targets=['left', 'right'], preset_name='init',
        report=lambda state, **details: reports.append((state, details)),
    )
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'rejected', 'task_id': 'left-task', 'reason': 'limit'})))
    assert scene.state == 'idle' and scene.preset_targets == []
    assert reports[-1][0] == 'rejected'


def test_post_grasp_pre_pair_uses_one_dual_arm_task(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    sent, reports = [], []
    scene = SimpleNamespace(
        post_grasp_targets=[('left_grasp_pre', 'joints', (1.,) * 7, None),
                            ('right_grasp_pre', 'joints', (2.,) * 7, None),
                            ('body_zero', 'body_joints', (0.,) * 6, None)],
        dual_joint_publisher=SimpleNamespace(get_subscription_count=lambda: 1,
                                             publish=sent.append),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: object())),
        report=lambda state, **details: reports.append((state, details)),
        state='idle', control_state='completed', preset_targets=[], last_task_id=None,
        attached_workpiece=('left', 0.),
    )
    assert VisionTargets.send_post_grasp_next(scene)
    assert len(sent) == 1 and list(sent[0].position) == [1.] * 7 + [2.] * 7
    assert scene.post_grasp_dual_pending and scene.state == 'waiting'
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'dual-pre-task'})))
    assert [step[0] for step in scene.post_grasp_targets] == ['body_zero']
    assert scene.state == 'next' and not scene.post_grasp_dual_pending


def test_rejected_ik_retries_yaw_but_never_after_motion(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)

    reports = []
    scene = SimpleNamespace(
        state='waiting', control_state=None, last_task_id='old', waiting_task_id='new',
        targets=[('left', (1., 2., 3.), (0., 0., 0., 1.), (1., 2., 3.))],
        yaw_candidates=[(0., (0., 0., 0., 1.)), (90., (0., 0., .7071, .7071))],
        yaw_index=0, allow_tool_z_rotation=True, saw_motion=False, restore_mode=False,
        joint_restore_steps=None,
        report=lambda state, **details: reports.append((state, details)),
        retryable_ik_rejection=VisionTargets.retryable_ik_rejection,
    )
    reject = SimpleNamespace(data=json.dumps({'state': 'rejected', 'task_id': 'new',
                                               'reason': 'joint5 exceeds limits/max_delta'}))
    VisionTargets.on_control_status(scene, reject)
    assert scene.state == 'next' and scene.yaw_index == 1
    assert reports[-1][0] == 'retrying_orientation'

    scene.state = 'waiting'
    scene.waiting_task_id = 'later'
    scene.saw_motion = False
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({'state': 'running', 'task_id': 'later'})))
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({'state': 'rejected', 'task_id': 'later',
                                                                      'reason': 'arm0 Cartesian IK jump at point 2'})))
    assert scene.state == 'idle' and scene.targets == []
    assert reports[-1][0] == 'rejected'


def test_descent_ik_limit_retries_from_approach_with_new_tool_angle(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    sent, reports = [], []
    publisher = SimpleNamespace(get_subscription_count=lambda: 1, publish=sent.append)
    original = (0., 0., 0., 1.)
    scene = SimpleNamespace(
        state='waiting', control_state='completed', last_task_id='approach',
        waiting_task_id='descent', saw_motion=False, restore_mode=False,
        target_index=1, descent_retry_count=0, allow_tool_z_rotation=True,
        position1_goal=('right', (.5, -.1, .6), original),
        position1_solution=(0., original), position1_tip=(.5, -.1, .4),
        targets=[('right', (.5, -.1, .5), original, (.5, -.1, .3))],
        yaw_candidates=[(0., original)], yaw_index=0, joint_restore_steps=None,
        target_publishers={'right': publisher}, ptp_publishers={'right': publisher},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: object())),
        report=lambda state, **details: reports.append((state, details)),
        retryable_ik_rejection=VisionTargets.retryable_ik_rejection,
    )
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'rejected', 'task_id': 'descent',
        'reason': 'arm1 IK failed: -1011; joint5=-173.3455 deg, limits=[-173,173]'})))
    assert scene.state == 'next' and scene.descent_retry_count == 1
    assert scene.target_index == 0 and len(scene.targets) == 2
    assert scene.yaw_candidates[scene.yaw_index][0] == 15.
    VisionTargets.send_next(scene)
    assert len(sent) == 1 and reports[-1][1]['motion_mode'] == 'ptp'
    assert reports[-1][1]['tool_z_rotation_deg'] == 15.


def test_completed_retry_saves_final_rotation_matrix(monkeypatch, tmp_path):
    VisionTargets = import_scene_node(monkeypatch)
    reports = []
    output = tmp_path / 'last.json'
    scene = SimpleNamespace(
        state='waiting', control_state='running', last_task_id='old',
        waiting_task_id='new', targets=[('left', (1., 2., 3.),
                                         (0., 0., 0., 1.), (1., 2., 3.))],
        yaw_candidates=[(0., (0., 0., 0., 1.)),
                        (90., (0., 0., math.sqrt(.5), math.sqrt(.5)))],
        yaw_index=1, last_rotation_file=output,
        tool_z_angle_file=tmp_path / 'tool_z.json', restore_mode=False,
        joint_restore_steps=None,
        save_last_rotation=lambda record: VisionTargets.save_last_rotation(scene, record),
        save_record=VisionTargets.save_record,
        report=lambda state, **details: reports.append((state, details)),
    )
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'new'})))
    saved = json.loads(output.read_text())
    for actual, expected in zip(saved['rotation_matrix'],
                                [[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]]):
        assert actual == pytest.approx(expected, abs=1e-12)
    assert saved['tool_z_rotation_deg'] == 90.
    assert saved['rotation_matrix_type'] == 'tool_z_delta'
    for actual, expected in zip(saved['flange_rotation_matrix'], saved['rotation_matrix']):
        assert actual == pytest.approx(expected, abs=1e-12)
    assert json.loads(scene.tool_z_angle_file.read_text())['tool_z_rotation_deg'] == 90.
    assert reports[-1][0] == 'step_completed'
    assert [list(row) for row in reports[-1][1]['rotation_matrix']] == saved['rotation_matrix']
    assert scene.state == 'idle' and scene.target_index == 1


def test_second_target_waits_configured_interval_after_first_completed(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    import scene.node as scene_module
    monkeypatch.setattr(scene_module.time, 'monotonic', lambda: 100.)
    scene = SimpleNamespace(
        state='waiting', control_state='running', last_task_id='old',
        waiting_task_id='first', target_index=0, interval=1.5,
        targets=[('left', (1., 2., 3.), (0., 0., 0., 1.), (1., 2., 3.)),
                 ('left', (4., 5., 6.), (0., 0., 0., 1.), (4., 5., 6.))],
        yaw_candidates=[(0., (0., 0., 0., 1.))], yaw_index=0,
        restore_mode=False, joint_restore_steps=None,
        save_last_rotation=lambda record: None,
        report=lambda state, **details: None,
    )
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'first'})))
    assert scene.state == 'next' and scene.target_index == 1
    assert scene.next_at == pytest.approx(101.5)
    assert len(scene.targets) == 1 and scene.targets[0][0] == 'left'
    assert scene.position1_solution == (0., (0., 0., 0., 1.))


def test_completed_position2_exposes_grasp_target(monkeypatch, tmp_path):
    VisionTargets = import_scene_node(monkeypatch)
    turned = (0., 0., math.sqrt(.5), math.sqrt(.5))
    scene = SimpleNamespace(
        state='waiting', control_state='running', last_task_id='old',
        waiting_task_id='second', target_index=1, interval=1.,
        targets=[('left', (.5, .2, .4), (0., 0., 0., 1.), (.5, .2, .6))],
        yaw_candidates=[(90., turned)], yaw_index=0,
        restore_mode=False, joint_restore_steps=None,
        tool_z_angle_file=tmp_path / 'tool_z.json',
        save_last_rotation=lambda record: None,
        save_record=lambda path, record: None,
        send_gripper=lambda side, position, step: None,
        report=lambda state, **details: None,
    )
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'second'})))
    assert scene.grasp_target == ('left', 90.)
    assert scene.state == 'idle'


def test_front_right_position2_commands_right_gripper(monkeypatch, tmp_path):
    VisionTargets = import_scene_node(monkeypatch)
    sent = []
    scene = SimpleNamespace(
        state='waiting', control_state='running', last_task_id='old',
        waiting_task_id='second', target_index=1, interval=1.,
        targets=[('right', (.5, -.2, .4), (0., 0., 0., 1.), (.5, -.2, .6))],
        yaw_candidates=[(15., (0., 0., 0., 1.))], yaw_index=0,
        restore_mode=False, joint_restore_steps=None,
        tool_z_angle_file=tmp_path / 'tool_z.json', vision_label='无遮挡正面',
        save_last_rotation=lambda record: None,
        save_record=lambda path, record: None,
        send_gripper=lambda side, position, step: sent.append((side, position, step)),
        report=lambda state, **details: None,
    )
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'second'})))
    assert scene.grasp_target == ('right', 15.)
    assert sent == [('right', .027, 'right_direct_grasp')]


def test_grasp_moves_only_selected_gripper_without_enable(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    sent = []
    publisher = lambda side: SimpleNamespace(
        get_subscription_count=lambda: 1,
        publish=lambda message: sent.append((side, message.action, message.position_m)))
    scene = SimpleNamespace(
        gripper_publishers={side: publisher(side) for side in ('left', 'right')},
        gripper_pending=None, state='idle',
        report=lambda *args, **kwargs: None,
    )
    assert VisionTargets.send_gripper(scene, 'right', .027, 'right_direct_grasp')
    assert sent == [('right', 0, .027)]
    assert scene.gripper_pending[:3] == ('right', .027, 'right_direct_grasp')


def test_disabled_gripper_feedback_still_stops_grasp(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    reports = []
    scene = SimpleNamespace(
        gripper_pending=('left', .027, 'left_grasp', 0.), state='gripper_waiting',
        start_sequence_stage=None,
        report=lambda state, **details: reports.append((state, details)),
    )
    VisionTargets.on_gripper_state(scene, 'left', SimpleNamespace(
        valid=True, error_code=0, enabled=False))
    assert scene.state == 'fault' and scene.gripper_pending is None
    assert reports[-1][0] == 'rejected'


def test_workpiece_pose_updates_each_arm_topic_after_two_grasps(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    import scene.node as scene_module

    class PoseStamped:
        def __init__(self):
            self.header = SimpleNamespace(stamp=None, frame_id='')
            self.pose = SimpleNamespace(
                position=SimpleNamespace(x=0., y=0., z=0.),
                orientation=SimpleNamespace(x=0., y=0., z=0., w=1.))

    monkeypatch.setattr(scene_module, 'PoseStamped', PoseStamped)
    left, right, legacy = [], [], []
    scene = SimpleNamespace(
        attached_workpiece=('right', 0.),
        workpiece_attachments={'left': (0., None), 'right': (0., None)},
        workpiece_relative=None, tool_tip_offset_z_m=.2,
        arm_poses={}, max_arm_pose_age_ns=500_000_000,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10**9)),
        current_arm_pose=lambda side: VisionTargets.current_arm_pose(scene, side),
        publish_workpiece_pose=lambda pose: VisionTargets.publish_workpiece_pose(scene, pose),
        workpiece_pose_pub=SimpleNamespace(publish=legacy.append),
        workpiece_pose_pubs={'left': SimpleNamespace(publish=left.append),
                             'right': SimpleNamespace(publish=right.append)},
    )
    for side, x in (('left', 1.), ('right', 2.)):
        flange = PoseStamped()
        flange.header.frame_id = 'body_base'
        flange.header.stamp = SimpleNamespace(sec=1, nanosec=0)
        flange.pose.position.x = x
        VisionTargets.on_arm_pose(scene, side, flange)
    assert len(left) == len(right) == len(legacy) == 1
    assert left[0].pose.position.x == 1.
    assert right[0].pose.position.x == legacy[0].pose.position.x == 2.



    # Release the legacy-selected workpiece, then keep tracking the other hand.
    scene.workpiece_faces = {'left': 'front', 'right': 'front'}
    scene.gripper_pending = ('right', 0., 'place_release_right', -100.)
    scene.place_step = ('release', 'right')
    scene.place_actions = [('release', 'right')]
    scene.start_sequence_stage = None
    scene.report = Mock()
    VisionTargets.on_gripper_state(scene, 'right', SimpleNamespace(
        valid=True, error_code=0, enabled=True, at_target=True,
        position_m=0., target_position_m=0., target_active=False,
        current_limit_reached=False, holding_position=False))
    assert scene.attached_workpiece is None
    assert set(scene.workpiece_attachments) == {'left'}
    flange.pose.position.x = 3.
    VisionTargets.on_arm_pose(scene, 'left', flange)
    VisionTargets.on_arm_pose(scene, 'right', flange)
    assert len(left) == 2 and len(right) == len(legacy) == 1
    assert left[-1].pose.position.x == 3.
    assert left[-1].pose.position.z == pytest.approx(.2)


def test_place_selects_left_front_and_waits_for_one_pose(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    import scene.node as scene_module
    monkeypatch.setattr(scene_module.mqtt, 'MQTT_ERR_SUCCESS', 0, raising=False)

    class PoseStamped:
        def __init__(self):
            self.header = SimpleNamespace(stamp=None, frame_id='')
            self.pose = SimpleNamespace(position=SimpleNamespace(x=0., y=0., z=0.),
                                        orientation=SimpleNamespace(x=0., y=0., z=0., w=1.))

    monkeypatch.setattr(scene_module, 'PoseStamped', PoseStamped)
    sent = []
    def pub(label):
        return SimpleNamespace(get_subscription_count=lambda: 1,
                               publish=lambda msg: sent.append((label, msg)))
    scene = SimpleNamespace(
        dry_run=False, state='idle', queue=None, preset_name=None, restore_mode=False,
        control_state='completed', last_task_id=None,
        place_step=None, place_active=False, place_actions=[], place_slot=1,
        place_target=None, place_payload=None, place_mode=None, place_side=None,
        arm_positions={('body_place_photo', 'body_pose_ptp'): ((0., 0., .7), (0., 0., 0., 1.)),
                       ('body_home', 'body_joints'): (0.,) * 6,
                       ('workpiece_place_left', 'left'): (1.,) * 7,
                       ('workpiece_place_right', 'right'): (2.,) * 7,
                       ('row1_body_place_left', 'body_pose_ptp'): ((-.05, -.1, .73), (0., 0., 0., 1.)),
                       ('row1_body_place_right', 'body_pose_ptp'): ((-.05, .1, .73), (0., 0., 0., 1.)),
                       ('row2_body_place_left', 'body_pose_ptp'): ((.1, -.1, .73), (0., 0., 0., 1.)),
                       ('row2_body_place_right', 'body_pose_ptp'): ((.1, .1, .73), (0., 0., 0., 1.)),
                       ('home', 'left'): (0.,) * 7, ('home', 'right'): (0.,) * 7,
                       ('pre', 'left'): (0.,) * 7, ('pre', 'right'): (0.,) * 7},
        body_pose_ptp_publisher=pub('body_pose_ptp'), body_joint_publisher=pub('body_joints'),
        dual_joint_publisher=pub('dual_joints'),
        car_navigation=FakeCarNavigation(pub('car').publish),
            place_photo_request_topic='waitingforphoto',
            mqtt=SimpleNamespace(publish=lambda topic, payload, qos, retain: (
                sent.append(('mqtt', topic, payload, qos, retain)) or SimpleNamespace(rc=0))),
        joint_publishers={side: pub(side + '_joints') for side in ('left', 'right')},
        target_publishers={side: pub(side + '_pose') for side in ('left', 'right')},
        gripper_publishers={side: pub(side + '_gripper') for side in ('left', 'right')},
        current_arm_joints=lambda side: (0.,) * 7,
        current_arm_pose=lambda side: SimpleNamespace(pose=SimpleNamespace(
            orientation=SimpleNamespace(x=0., y=0., z=0., w=1.))),
        tool_tip_offset_z_m=.2,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: None)),
        report=lambda event, **details: None,
        send_gripper=lambda side, position, step: VisionTargets.send_gripper(scene, side, position, step),
        workpiece_faces={'left': 'front', 'right': 'front'},
        workpiece_attachments={'left': (0., None), 'right': (0., None)},
        attached_workpiece=None, workpiece_relative=None,
    )
    VisionTargets.start_place(scene)
    assert scene.place_side == 'left' and sent[0][0] == 'car' and sent[0][1].data == 2
    assert scene.state == 'parking_wait'
    scene.car_navigation.allow_arrival = True
    VisionTargets.poll_car_navigation(scene)
    VisionTargets.send_place_next(scene)
    assert sent[-1][0] == 'body_pose_ptp'
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'photo-1'})))
    scene.next_at = 0.
    VisionTargets.tick(scene)
    assert scene.state == 'place_mqtt_wait'
    scene.place_payload = json.dumps({
        'position1': {'x': .5, 'y': .2, 'z': .6},
        'orientation': {'x': 0., 'y': 1., 'z': 0., 'w': 0.}}).encode()
    scene.queue_lock = threading.Lock()
    VisionTargets.tick(scene)
    assert [step[0] for step in scene.place_actions] == [
        'body_pose', 'arm_preset', 'orientation', 'approach', 'lower',
        'release', 'retreat', 'pre']
    assert scene.place_actions[0] == ('body_pose', 'row1_body_place_left')
    scene.place_side = 'right'
    VisionTargets.prepare_place_targets(scene, json.dumps({
        'position1': {'x': .5, 'y': .55, 'z': .6},
        'orientation': {'x': 0., 'y': 1., 'z': 0., 'w': 0.}}))
    assert scene.place_actions[0] == ('body_pose', 'row1_body_place_right')
    VisionTargets.prepare_place_targets(scene, json.dumps({
        'position1': {'x': .5, 'y': .56, 'z': .6},
        'orientation': {'x': 0., 'y': 1., 'z': 0., 'w': 0.}}))
    assert scene.place_actions[0] == ('body_pose', 'row1_body_place_right')
    scene.place_slot = 5
    VisionTargets.prepare_place_targets(scene, json.dumps({
        'position1': {'x': .5, 'y': .2, 'z': .6},
        'orientation': {'x': 0., 'y': 1., 'z': 0., 'w': 0.}}))
    assert scene.place_actions[0] == ('body_pose', 'row2_body_place_right')
    scene.place_side = 'left'
    scene.place_slot = 7
    VisionTargets.prepare_place_targets(scene, json.dumps({
        'position1': {'x': .5, 'y': .56, 'z': .6},
        'orientation': {'x': 0., 'y': 1., 'z': 0., 'w': 0.}}))
    assert scene.place_actions[0] == ('body_pose', 'row2_body_place_left')
    scene.place_slot = 4
    VisionTargets.prepare_place_targets(scene, json.dumps({
        'position1': {'x': .5, 'y': .2, 'z': .6},
        'orientation': {'x': 0., 'y': 1., 'z': 0., 'w': 0.}}))
    assert scene.place_actions[0] == ('body_pose', 'row1_body_place_left')
    scene.next_at = 0.
    VisionTargets.tick(scene)
    assert sent[-1][0] == 'body_pose_ptp'
    assert sent[-1][1].pose.position.x == pytest.approx(-.05)
    assert sent[-1][1].pose.position.y == pytest.approx(-.1)
    scene.place_actions.pop(0)
    scene.place_step = None
    VisionTargets.send_place_next(scene)
    assert sent[-1][0] == 'left_joints'
    scene.place_actions = [('approach', 'left'), ('lower', 'left')]
    VisionTargets.send_place_next(scene)
    assert sent[-1][0] == 'left_pose'
    assert sent[-1][1].pose.position.z == pytest.approx(.45)
    scene.place_actions.pop(0)
    VisionTargets.send_place_next(scene)
    assert sent[-1][1].pose.position.z == pytest.approx(.4)
    scene.place_actions = [('release', 'left')]
    VisionTargets.send_place_next(scene)
    assert sent[-1][0] == 'left_gripper'
    scene.gripper_pending = ('left', 0., 'place_release_left',
                             scene.gripper_pending[3] - 1.)
    VisionTargets.on_gripper_state(scene, 'left', SimpleNamespace(
        valid=True, error_code=0, enabled=True, at_target=True,
        position_m=0., target_position_m=0., target_active=False,
        current_limit_reached=False, holding_position=False))
    assert scene.workpiece_faces == {'left': None, 'right': 'front'}


def test_place_two_front_workpieces_simulated_to_completion(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    from scene.arm_positions import load_arm_positions
    from pathlib import Path
    import scene.node as scene_module
    monkeypatch.setattr(scene_module.mqtt, 'MQTT_ERR_SUCCESS', 0, raising=False)
    sent, reports = [], []

    def publisher(name):
        return SimpleNamespace(get_subscription_count=lambda: 1,
                               publish=lambda message: sent.append((name, message)))

    scene = SimpleNamespace(
        dry_run=False, state='idle', queue=None, queue_lock=threading.Lock(),
        preset_name=None, restore_mode=False, control_state='completed',
        place_step=None, place_active=False, place_actions=[], place_slot=1,
        place_target=None, place_payload=None, place_mode=None, place_side=None,
        place_approach_pose=None, interval=0., tool_tip_offset_z_m=.2,
        workpiece_faces={'left': 'front', 'right': 'front'},
        workpiece_attachments={'left': (0., None), 'right': (0., None)},
        attached_workpiece=None, workpiece_relative=None,
        arm_positions=load_arm_positions(Path(__file__).resolve().parents[1] /
                                         'config' / 'arm_positions.json'),
        car_navigation=FakeCarNavigation(publisher('car').publish),
        body_pose_ptp_publisher=publisher('body_pose_ptp'),
        body_joint_publisher=publisher('body_joints'),
        dual_joint_publisher=publisher('dual_joints'),
        joint_publishers={side: publisher(side + '_joints') for side in ('left', 'right')},
        target_publishers={side: publisher(side + '_pose') for side in ('left', 'right')},
        ptp_publishers={side: publisher(side + '_ptp') for side in ('left', 'right')},
        gripper_publishers={side: publisher(side + '_gripper') for side in ('left', 'right')},
        mqtt=SimpleNamespace(publish=lambda topic, payload, qos, retain: (
            sent.append(('mqtt', topic, payload, qos, retain)) or SimpleNamespace(rc=0))),
        place_photo_request_topic='waitingforphoto',
        current_arm_joints=lambda side: (0.,) * 7,
        current_arm_pose=lambda side: SimpleNamespace(pose=SimpleNamespace(
            position=SimpleNamespace(x=.3, y=0., z=.6),
            orientation=SimpleNamespace(x=0., y=1., z=0., w=0.))),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: None)),
        report=lambda event, **details: reports.append((event, details)),
        send_gripper=lambda side, position, step: VisionTargets.send_gripper(
            scene, side, position, step),
        last_task_id=None, waiting_task_id=None,
    )
    VisionTargets.start_place(scene)
    task_id = 0
    for _ in range(80):
        if scene.state == 'waiting':
            task_id += 1
            VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
                'state': 'completed', 'task_id': f'sim-{task_id}'})))
        elif scene.state == 'gripper_waiting':
            side = scene.gripper_pending[0]
            scene.gripper_pending = (*scene.gripper_pending[:3],
                                     scene.gripper_pending[3] - 1.)
            VisionTargets.on_gripper_state(scene, side, SimpleNamespace(
                valid=True, error_code=0, enabled=True, at_target=True,
                position_m=0., target_position_m=0., target_active=False,
                current_limit_reached=False, holding_position=False))
        elif scene.state == 'parking_wait':
            scene.car_navigation.allow_arrival = True
            VisionTargets.poll_car_navigation(scene)
        elif scene.state == 'place_mqtt_wait':
            scene.place_payload = json.dumps({
                'position1': {'x': .5, 'y': .2, 'z': .5},
                'orientation': {'x': 0., 'y': 1., 'z': 0., 'w': 0.}}).encode()
            VisionTargets.tick(scene)
        elif scene.state == 'next':
            scene.next_at = 0.
            VisionTargets.tick(scene)
        elif scene.state == 'idle' and not scene.place_active:
            break
        else:
            pytest.fail(f'Unexpected simulated place state: {scene.state}')
    else:
        pytest.fail('Simulated place did not finish within 80 transitions')

    assert [item[1].data for item in sent if item[0] == 'car'] == [2, 2]
    assert [item[1:3] for item in sent if item[0] == 'mqtt'] == [
        ('waitingforphoto', 'place')] * 2
    assert [tuple(getattr(item[1].pose.position, axis) for axis in 'xyz')
            for item in sent if item[0] == 'body_pose_ptp'] == [
        scene.arm_positions[name, 'body_pose_ptp'][0]
        for name in ('body_place_photo', 'row1_body_place_left',
                     'body_place_photo', 'row1_body_place_right')]
    assert [(detail['slot'], detail['arm']) for event, detail in reports
            if event == 'place_car_station_sent'] == [(1, 'left'), (2, 'right')]
    assert [item[0] for item in sent if item[0].endswith('_gripper')] == [
        'left_gripper', 'right_gripper']
    assert [item[0] for item in sent if item[0] in ('body_joints', 'dual_joints')] == [
        'body_joints', 'dual_joints']
    assert not any(event == 'rejected' for event, _ in reports)
    assert reports[-1][0] == 'place_completed'
    assert scene.workpiece_faces == {'left': None, 'right': None}
    assert scene.place_slot == 3


def test_place_mqtt_accepts_only_new_messages_on_its_own_topic(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    scene = SimpleNamespace(
        state='place_mqtt_wait', queue_lock=threading.Lock(), place_payload=None,
        mqtt_topic='vs/workpiece/6d_pose', place_mqtt_topic='vs/workpiece/place_pose',
        queue=None, restore_mode=False, attached_workpiece=None,
        get_logger=lambda: SimpleNamespace(warning=lambda message: None))
    payload = b'{"position1":{"x":0.5,"y":0.2,"z":0.6},"orientation":{"x":0,"y":1,"z":0,"w":0}}'
    for topic, retain in (('vs/workpiece/place_pose', True),
                          ('vs/workpiece/6d_pose', False)):
        VisionTargets.on_message(scene, None, None,
                                 SimpleNamespace(topic=topic, retain=retain, payload=payload))
        assert scene.place_payload is None
    VisionTargets.on_message(scene, None, None,
                             SimpleNamespace(topic='vs/workpiece/place_pose', retain=False,
                                             payload=payload))
    assert scene.place_payload == payload


def test_place_handover_is_queued_for_back_workpiece(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    sent = []
    scene = SimpleNamespace(
        car_navigation=FakeCarNavigation(),
        place_slot=2, place_actions=[], place_mode='placement', place_side='left',
        place_target=None, place_step=None, place_active=True,
        workpiece_faces={'left': None, 'right': 'back'},
        body_joint_publisher=SimpleNamespace(get_subscription_count=lambda: 1,
                                             publish=sent.append),
        arm_positions={('body_home', 'body_joints'): (0.,) * 6},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: None)),
        report=lambda event, **details: None,
    )
    VisionTargets.plan_next_place(scene)
    assert scene.place_mode == 'handover'
    assert scene.place_actions == [
        ('body_joints', 'body_home'), ('handover_source', 'right'),
        ('handover_receiver', 'left'), ('handover_approach', 'left'),
        ('handover_grasp', 'left'), ('handover_release', 'right'),
        ('handover_retreat', 'left'), ('dual_pre', 'pre')]
    assert len(sent) == 1 and sent[0].position == [0.] * 6
    scene.place_actions = [('dual_pre', 'pre')]
    scene.dual_joint_publisher = SimpleNamespace(get_subscription_count=lambda: 1,
                                                 publish=sent.append)
    scene.arm_positions['pre', 'left'] = (1.,) * 7
    scene.arm_positions['pre', 'right'] = (2.,) * 7
    VisionTargets.send_place_next(scene)
    assert sent[-1].position == [1.] * 7 + [2.] * 7


def test_place_rejects_when_no_workpiece_state(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    reports = []
    scene = SimpleNamespace(
        dry_run=False, state='idle', queue=None, preset_name=None, restore_mode=False,
        control_state='completed', place_step=None,
        arm_positions={('body_place_photo', 'body_pose_ptp'): None,
                       ('body_home', 'body_joints'): None,
                       ('workpiece_place_left', 'left'): None,
                       ('workpiece_place_right', 'right'): None,
                       ('row1_body_place_left', 'body_pose_ptp'): None,
                       ('row1_body_place_right', 'body_pose_ptp'): None,
                       ('row2_body_place_left', 'body_pose_ptp'): None,
                       ('row2_body_place_right', 'body_pose_ptp'): None,
                       ('home', 'left'): None, ('home', 'right'): None,
                       ('pre', 'left'): None, ('pre', 'right'): None},
        workpiece_faces={'left': None, 'right': None},
        report=lambda event, **details: reports.append((event, details)),
    )
    VisionTargets.start_place(scene)
    assert reports[-1][0] == 'rejected'
    assert 'No tracked workpiece' in reports[-1][1]['reason']


def test_place_handover_marks_receiving_arm_front_after_release(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    reports = []
    scene = SimpleNamespace(
        gripper_pending=('left', .027, 'place_handover_grasp_left', -100.),
        place_step=('handover_grasp', 'left'),
        place_actions=[('handover_grasp', 'left'), ('handover_release', 'right')],
        place_active=True, workpiece_faces={'left': None, 'right': 'back'},
        workpiece_attachments={'right': (30., None)}, attached_workpiece=None,
        report=lambda event, **details: reports.append((event, details)),
    )
    def capture(receiver):
        scene.attached_workpiece = (receiver, 0.)
        scene.workpiece_attachments[receiver] = (0., None)
    monkeypatch.setattr(VisionTargets, 'capture_attachment', lambda self, arm: capture(arm))
    grasp = SimpleNamespace(valid=True, error_code=0, enabled=True, at_target=True,
                            position_m=.027, target_position_m=.027, target_active=False,
                            current_limit_reached=False, holding_position=False)
    VisionTargets.on_gripper_state(scene, 'left', grasp)
    assert scene.workpiece_faces == {'left': None, 'right': 'back'}
    assert scene.place_actions[0] == ('handover_release', 'right')
    scene.gripper_pending = ('right', 0., 'place_handover_release_right', -100.)
    scene.place_step = ('handover_release', 'right')
    release = SimpleNamespace(valid=True, error_code=0, enabled=True, at_target=True,
                              position_m=0., target_position_m=0., target_active=False,
                              current_limit_reached=False, holding_position=False)
    VisionTargets.on_gripper_state(scene, 'right', release)
    assert scene.workpiece_faces == {'left': 'front', 'right': None}
    assert set(scene.workpiece_attachments) == {'left'}


def test_handover_uses_right_feedback(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    sent, reports = [], []
    pose = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0)),
        pose=SimpleNamespace(position=SimpleNamespace(x=1., y=2., z=3.),
                             orientation=SimpleNamespace(x=0., y=0., z=0., w=1.)))
    right = SimpleNamespace(
        header=pose.header,
        pose=SimpleNamespace(position=SimpleNamespace(x=1., y=2., z=2.8),
                             orientation=SimpleNamespace(x=0., y=0., z=0., w=1.)))
    scene = SimpleNamespace(
        attached_workpiece=('left', 0.), tool_tip_offset_z_m=.2,
        current_arm_pose=lambda side: pose if side == 'left' else right,
        report=lambda state, **details: reports.append((state, details)),
        publish_workpiece_pose=sent.append,
    )
    VisionTargets.capture_right_attachment(scene)
    assert scene.attached_workpiece[0] == 'right'
    assert scene.workpiece_relative[0] == pytest.approx((0., 0., .2))
    geometry = next(details for event, details in reports
                    if event == 'workpiece_transfer_geometry')
    assert geometry['measured_receiving_local_offset'] == pytest.approx((0., 0., .4))
    assert geometry['receiving_local_offset'] == pytest.approx((0., 0., .2))
    assert reports[-1][0] == 'workpiece_transferred'


@pytest.mark.parametrize('receiving', ['left', 'right'])
def test_handover_gap_does_not_raise_receiving_place_height(monkeypatch, receiving):
    VisionTargets = import_scene_node(monkeypatch)
    from scene.place import flange_place_target
    reports = []
    def pose(z):
        return SimpleNamespace(pose=SimpleNamespace(
            position=SimpleNamespace(x=0., y=0., z=z),
            orientation=SimpleNamespace(x=0., y=1., z=0., w=0.)))
    scene = SimpleNamespace(
        attached_workpiece=('right' if receiving == 'left' else 'left', 0.), tool_tip_offset_z_m=.2,
        workpiece_faces={'right' if receiving == 'left' else 'left': 'back', receiving: None},
        current_arm_pose=lambda side: pose(0. if side == receiving else -.05),
        report=lambda state, **details: reports.append((state, details)),
        publish_workpiece_pose=lambda pose: None)
    VisionTargets.capture_attachment(scene, receiving)
    geometry = next(details for event, details in reports
                    if event == 'workpiece_transfer_geometry')
    assert geometry['measured_receiving_local_offset'][2] == pytest.approx(.25)
    assert geometry['receiving_local_offset'][2] == pytest.approx(.2)
    flange = flange_place_target((0., 0., .526), (0., 1., 0., 0.), .2,
                                 relative_offset=scene.workpiece_relative[0])
    assert flange[2] == pytest.approx(.726)


@pytest.mark.parametrize('receiving', ['left', 'right'])
@pytest.mark.parametrize('relative', [False, True])
@pytest.mark.parametrize('face', ['back', 'front'])
def test_handover_front_frame_uses_local_x_flip(monkeypatch, receiving, relative, face):
    VisionTargets = import_scene_node(monkeypatch)
    from scene.geometry import quaternion_multiply
    source = 'right' if receiving == 'left' else 'left'
    half = math.sqrt(.5)
    source_q = (0., 0., half, half)
    target_q = (0., half, 0., half)
    relative_q = (half, 0., 0., half)
    def pose(q):
        return SimpleNamespace(pose=SimpleNamespace(
            position=SimpleNamespace(x=.5, y=.1, z=.3),
            orientation=SimpleNamespace(**dict(zip('xyzw', q)))))
    scene = SimpleNamespace(
        attached_workpiece=(source, 0.), tool_tip_offset_z_m=.2,
        workpiece_faces={source: face, receiving: None},
        workpiece_attachments={source: (0., ((0., 0., .2), relative_q) if relative else None)},
        current_arm_pose=lambda side: pose(source_q if side == source else target_q),
        report=Mock(), publish_workpiece_pose=Mock())
    VisionTargets.capture_attachment(scene, receiving)
    reconstructed = quaternion_multiply(target_q, scene.workpiece_relative[1])
    # For a source rotated 90 degrees about Z, a local X flip produces (h,h,0,0).
    expected = (half, half, 0., 0.) if face == 'back' else source_q
    if relative:
        before = quaternion_multiply(source_q, relative_q)
        expected = quaternion_multiply(before, (1., 0., 0., 0.)) if face == 'back' else before
    assert reconstructed == pytest.approx(expected)
    assert scene.workpiece_relative[0] == pytest.approx((-.2, 0., .2))
    assert scene.attached_workpiece == (receiving, 0.)


def test_reverse_handover_moves_left_toward_right_and_tracks_left_flange(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    reports, published, sent = [], [], []
    def pose(y):
        return SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0)),
            pose=SimpleNamespace(position=SimpleNamespace(x=.5, y=y, z=.3),
                                 orientation=SimpleNamespace(x=0., y=0., z=0., w=1.)))
    scene = SimpleNamespace(
        attached_workpiece=('right', 0.), tool_tip_offset_z_m=.2,
        current_arm_pose=lambda side: pose(-.1 if side == 'right' else .1),
        report=lambda state, **details: reports.append((state, details)),
        publish_workpiece_pose=published.append,
    )
    VisionTargets.capture_attachment(scene, 'left')
    assert scene.attached_workpiece == ('left', 0.)
    assert scene.workpiece_relative[0] == pytest.approx((0., -.2, .2))
    assert reports[-1] == ('workpiece_transferred', {'arm': 'left'})

    scene.post_grasp_targets = [('left_approach', 'cartesian', None, None)]
    scene.handover_y_offset_m = .065
    scene.left_handover_y_offset_m = .063
    scene.target_publishers = {'left': SimpleNamespace(
        get_subscription_count=lambda: 1, publish=sent.append)}
    scene.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: None))
    VisionTargets.send_post_grasp_next(scene)
    assert sent[-1].pose.position.y == pytest.approx(.037)
    scene.post_grasp_targets = [('right_approach', 'cartesian', None, None)]
    scene.target_publishers['right'] = SimpleNamespace(
        get_subscription_count=lambda: 1, publish=sent.append)
    VisionTargets.send_post_grasp_next(scene)
    assert sent[-1].pose.position.y == pytest.approx(-.035)


def test_reverse_handover_waits_for_left_pre_feedback(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    reports = []
    scene = SimpleNamespace(
        state='waiting', control_state='running', last_task_id=None,
        waiting_task_id='right-transfer-task', preset_targets=[],
        post_grasp_targets=[('right_transfer', 'joints', (1.,) * 7, None)],
        left_handover_joints=(2.,) * 7,
        attached_workpiece=('right', 0.), interval=1.,
        report=lambda state, **details: reports.append((state, details)),
    )
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'right-transfer-task'})))
    assert scene.post_grasp_targets == [('left_pre', 'joints', (2.,) * 7, None)]
    assert scene.attached_workpiece[0] == 'right'
    scene.state = 'waiting'
    scene.waiting_task_id = 'left-pre-task'
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'left-pre-task'})))
    assert [step[0] for step in scene.post_grasp_targets] == [
        'left_approach', 'left_handover_grasp']
    assert reports[-1][0] == 'handover_waiting'


def test_right_retreat_then_both_arms_return_pre_and_home(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    import scene.node as scene_module
    monkeypatch.setattr(scene_module.time, 'monotonic', lambda: 100.)
    reports = []
    right_pre = (.25, -.45, .3, -1., 0., 0., 0.)
    scene = SimpleNamespace(
        gripper_pending=('right', .027, 'right_grasp', 90.), state='gripper_waiting',
        post_grasp_targets=[], right_handover_joints=(.1,) * 7,
        arm_positions={('pre', 'right'): right_pre, ('pre', 'left'): (1.,) * 7,
                       ('home', 'left'): (2.,) * 7, ('home', 'right'): (3.,) * 7},
        attached_workpiece=('left', 0.),
        capture_right_attachment=lambda: setattr(scene, 'attached_workpiece', ('right', 0.)),
        report=lambda state, **details: reports.append((state, details)),
    )
    feedback = SimpleNamespace(
        valid=True, error_code=0, enabled=True, at_target=True,
        position_m=.027, target_position_m=.027, target_active=True,
        current_limit_reached=False, holding_position=False,
    )
    VisionTargets.on_gripper_state(scene, 'right', feedback)
    assert [step[0] for step in scene.post_grasp_targets] == [
        'left_release', 'right_handover_retreat']
    assert scene.post_grasp_targets[-1][2] == scene.right_handover_joints

    scene.post_grasp_targets = scene.post_grasp_targets[1:]
    scene.state = 'waiting'
    scene.waiting_task_id = 'retreat-task'
    scene.last_task_id = None
    scene.control_state = 'running'
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'retreat-task'})))
    assert scene.state == 'next' and [step[0] for step in scene.post_grasp_targets] == [
        'left_return_pre', 'right_return_pre', 'left_home', 'right_home',
        ]
    assert not any(state == 'post_grasp_completed' for state, _ in reports)


@pytest.mark.parametrize('previous_round', [False, True])
def test_front_right_grasp_returns_both_arms_pre_then_body_and_home(monkeypatch, previous_round):
    VisionTargets = import_scene_node(monkeypatch)
    import scene.node as scene_module
    monkeypatch.setattr(scene_module.time, 'monotonic', lambda: 100.)
    reports = []
    photo_requests = Mock()
    photo_requests.publish.return_value.rc = 0
    scene = SimpleNamespace(
        gripper_pending=('right', .027, 'right_direct_grasp', 90.),
        state='gripper_waiting', attached_workpiece=None, front_grasp_arms=[],
        report=lambda state, **details: reports.append((state, details)),
        mqtt=photo_requests, place_photo_request_topic='waitingforphoto',
    )
    scene.grasp_target = ('right', 30.)
    scene.position1_goal = ('right', (.1, -.2, .3), (0., 0., 0., 1.))
    scene.vision_label = '无遮挡正面'
    scene.queue = None
    scene.control_state = 'completed'
    scene.target_publishers = {'right': SimpleNamespace(get_subscription_count=lambda: 1)}
    scene.joint_publishers = {side: SimpleNamespace(get_subscription_count=lambda: 1)
                              for side in ('left', 'right')}
    scene.body_joint_publisher = SimpleNamespace(get_subscription_count=lambda: 1)
    scene.current_arm_pose = lambda side: attachment_feedback_pose()
    scene.publish_workpiece_pose = lambda pose: None
    scene.arm_positions = {('pre', 'right'): (1.,) * 7, ('pre', 'left'): (2.,) * 7,
                           ('home', 'left'): (3.,) * 7, ('home', 'right'): (4.,) * 7,
                           ('body_photo', 'body_pose_ptp'): ((-.05, 0., .6), (0., 0., 0., 1.))}
    scene.send_post_grasp_next = lambda: True
    scene.attach_workpiece = lambda request, response: VisionTargets.attach_workpiece(scene, request, response)
    feedback = SimpleNamespace(
        valid=True, error_code=0, enabled=True, at_target=False,
        position_m=.022, target_position_m=.022, target_active=True,
        current_limit_reached=True, holding_position=True,
    )
    if previous_round:
        # Reproduce a completed pair followed by a new round without node restart.
        scene.front_grasp_arms = ['left', 'right']
        scene.second_grasp_skipped = True
        scene.back_first_arm = 'left'
        scene.back_second_payload = b'old target'
        scene.back_second_skip = True
        scene.back_second_y = -.2
        scene.place_slot = 3
        scene.state = 'idle'
        scene.start_sequence_stage = None
        scene.preset_name = None
        scene.dry_run = False
        scene.restore_mode = False
        scene.grasp_entry_arrived = True
        scene.gripper_publishers = {side: SimpleNamespace(get_subscription_count=lambda: 1)
                                    for side in ('left', 'right')}
        scene.send_parallel_grippers = Mock()
        VisionTargets.handle_start(scene, SimpleNamespace(data='grasp'), station_verified=True)
        assert scene.front_grasp_arms == [] and not scene.second_grasp_skipped
        assert scene.back_first_arm is None and scene.back_second_payload is None
        assert not scene.back_second_skip and scene.back_second_y is None
        assert scene.place_slot == 3
        # The test resumes at the first grasp's completed gripper feedback.
        scene.start_sequence_stage = None
        scene.state = 'gripper_waiting'
    scene.grasp_workpiece_pose = ((.6,-.15,.5),(0.,0.,0.,1.))
    scene.tool_tip_offset_z_m = .2
    VisionTargets.on_gripper_state(scene, 'right', feedback)
    assert scene.attached_workpiece == ('right', 30.)
    assert any(state == 'workpiece_attached' for state, _ in reports)
    assert [step[0] for step in scene.post_grasp_targets] == [
        'right_retreat', 'body_j4_clearance',
        'right_grasp_pre', 'left_grasp_pre', 'body_photo_restore']
    assert scene.front_grasp_arms == ['right']

    scene.state = 'waiting'
    scene.post_grasp_targets = [scene.post_grasp_targets[-1]]
    scene.waiting_task_id = 'right-home-task'
    scene.last_task_id = None
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'right-home-task'})))
    assert scene.state == 'awaiting_second_target' and scene.post_grasp_targets == []
    assert reports[-1] == ('awaiting_second_target', {'required_arm': 'left'})
    photo_requests.publish.assert_called_once_with('waitingforphoto', 'grasp', qos=0, retain=False)


@pytest.mark.parametrize('second_label', ['无遮挡正面', '无遮挡背面'])
def test_second_front_grasp_queues_body_home_and_both_gripper_closes(monkeypatch, second_label):
    VisionTargets = import_scene_node(monkeypatch)
    reports = []
    scene = SimpleNamespace(
        front_grasp_arms=['right'], attached_workpiece=('right', 30.),
        grasp_target=('left', 0.), position1_goal=('left', (.4, .2, .5), (0., 0., 0., 1.)),
        vision_label=second_label, state='idle', queue=None, gripper_pending=None,
        control_state='completed',
        target_publishers={'left': SimpleNamespace(get_subscription_count=lambda: 1)},
        joint_publishers={side: SimpleNamespace(get_subscription_count=lambda: 1)
                          for side in ('left', 'right')},
        body_joint_publisher=SimpleNamespace(get_subscription_count=lambda: 1),
        current_arm_pose=lambda side: attachment_feedback_pose(),
        publish_workpiece_pose=lambda pose: None,
        arm_positions={('pre', 'left'): (1.,) * 7, ('pre', 'right'): (2.,) * 7,
                       ('home', 'left'): (3.,) * 7, ('home', 'right'): (4.,) * 7},
        send_post_grasp_next=lambda: True,
        report=lambda state, **details: reports.append((state, details)),
    )
    response = SimpleNamespace(success=None, message='')
    scene.grasp_workpiece_pose = ((0.,0.,.2),(0.,0.,0.,1.))
    scene.tool_tip_offset_z_m = .2
    VisionTargets.attach_workpiece(scene, None, response)
    assert response.success and scene.front_grasp_arms == ['right', 'left']
    assert [step[0] for step in scene.post_grasp_targets] == [
        'left_retreat', 'body_j4_clearance', 'left_grasp_pre', 'right_grasp_pre', 'body_zero',
        'left_home', 'right_home', ]


@pytest.mark.parametrize('used_turn,used_shift', [(True, False), (False, True), (False, False)])
def test_body_photo_restores_after_turn_or_x_shift(monkeypatch, used_turn, used_shift):
    VisionTargets = import_scene_node(monkeypatch)
    reports, sent, ptp_sent = [], [], []
    xyz = (-.05, 0., .6)
    xyzw = (0., .38941332986322064, 0., .9210631132147452)
    publisher = SimpleNamespace(get_subscription_count=lambda: 1, publish=sent.append)
    ptp_publisher = SimpleNamespace(get_subscription_count=lambda: 1, publish=ptp_sent.append)
    scene = SimpleNamespace(
        front_grasp_arms=[], body_pre_grasp_used=used_turn,
        body_shift_used=used_shift, attached_workpiece=None,
        grasp_target=('left', 0.), position1_goal=('left', (.4, .2, .5), (0., 0., 0., 1.)),
        vision_label='无遮挡正面', state='idle', queue=None, gripper_pending=None,
        control_state='completed',
        target_publishers={'left': publisher},
        joint_publishers={side: publisher for side in ('left', 'right')},
        body_joint_publisher=publisher, body_pose_publisher=publisher,
        body_pose_ptp_publisher=ptp_publisher,
        current_arm_pose=lambda side: attachment_feedback_pose(),
        publish_workpiece_pose=lambda pose: None,
        arm_positions={('pre', 'left'): (1.,) * 7, ('pre', 'right'): (2.,) * 7,
                       ('body_photo', 'body_pose_ptp'): (xyz, xyzw)},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: object())),
        send_post_grasp_next=lambda: True,
        report=lambda state, **details: reports.append((state, details)),
    )
    response = SimpleNamespace(success=None, message='')
    scene.grasp_workpiece_pose = ((0.,0.,.2),(0.,0.,0.,1.))
    scene.tool_tip_offset_z_m = .2
    VisionTargets.attach_workpiece(scene, None, response)
    assert response.success
    assert [step[0] for step in scene.post_grasp_targets] == [
        'left_retreat', 'body_j4_clearance',
        'left_grasp_pre', 'right_grasp_pre', 'body_photo_restore']
    assert scene.post_grasp_targets[-1][1] == 'body_pose'
    scene.post_grasp_targets = [scene.post_grasp_targets[-1]]
    VisionTargets.send_post_grasp_next(scene)
    assert not ptp_sent
    assert sent[-1].header.frame_id == 'body_base'
    assert sent[-1].pose.position.x == -.05
    assert sent[-1].pose.orientation.y == xyzw[1]
    assert reports[-1][1]['arm'] == 'body'
    assert reports[-1][1]['motion_mode'] == 'body_pose'


def test_second_grasp_restores_body_photo_after_z_lower(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    publisher = SimpleNamespace(get_subscription_count=lambda: 1)
    scene = SimpleNamespace(
        front_grasp_arms=['right'], body_pre_grasp_used=False,
        body_shift_used=False, body_lower_used=True,
        attached_workpiece=('right', 0.), grasp_target=('left', 0.),
        position1_goal=('left', (.4, .2, .5), (0., 0., 0., 1.)),
        vision_label='无遮挡正面', state='idle', queue=None, gripper_pending=None,
        control_state='completed', target_publishers={'left': publisher},
        joint_publishers={side: publisher for side in ('left', 'right')},
        body_joint_publisher=publisher,
        current_arm_pose=lambda side: attachment_feedback_pose(),
        publish_workpiece_pose=lambda pose: None,
        arm_positions={('pre', 'left'): (1.,) * 7, ('pre', 'right'): (2.,) * 7,
                       ('home', 'left'): (3.,) * 7, ('home', 'right'): (4.,) * 7,
                       ('body_photo', 'body_pose_ptp'): ((-.05, 0., .7), (0., 0., 0., 1.))},
        send_post_grasp_next=lambda: True,
        report=lambda state, **details: None,
    )
    response = SimpleNamespace(success=None, message='')
    scene.grasp_workpiece_pose = ((0.,0.,.2),(0.,0.,0.,1.))
    scene.tool_tip_offset_z_m = .2
    VisionTargets.attach_workpiece(scene, None, response)
    assert response.success
    assert 'body_photo_restore' in [step[0] for step in scene.post_grasp_targets]


def test_body_j4_clearance_preserves_other_joints_before_photo(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    sent, reports = [], []
    publisher = SimpleNamespace(get_subscription_count=lambda: 1, publish=sent.append)
    scene = SimpleNamespace(
        state='idle', post_grasp_targets=[
            ('body_j4_clearance', 'body_joints', None, None),
            ('body_photo_restore', 'body_pose', (-.05, 0., .6), (0., 0., 0., 1.))],
        body_joint_publisher=publisher, body_pose_publisher=publisher,
        body_pose_ptp_publisher=SimpleNamespace(get_subscription_count=lambda: 0),
        current_body_joints=lambda: (.1, .2, .3, -.4, .5, .6),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: object())),
        report=lambda state, **details: reports.append((state, details)),
        last_task_id=None,
    )
    scene.send_post_grasp_next = lambda: VisionTargets.send_post_grasp_next(scene)
    assert scene.send_post_grasp_next()
    assert sent[0].name == [f'body_joint_{index}' for index in range(1, 7)]
    assert sent[0].position == pytest.approx([.1, .2, .3, -.15, .5, .6])
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'body-j4'})))
    assert scene.state == 'next' and [step[0] for step in scene.post_grasp_targets] == ['body_photo_restore']
    scene.next_at = 0.
    VisionTargets.tick(scene)
    assert len(sent) == 2 and sent[1].pose.position.x == pytest.approx(-.05)
    assert reports[-1][1]['step'] == 'body_photo_restore'
    assert reports[-1][1]['motion_mode'] == 'body_pose'


def test_body_j4_clearance_requires_fresh_feedback(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    sent, reports = [], []
    scene = SimpleNamespace(
        state='idle', post_grasp_targets=[
            ('body_j4_clearance', 'body_joints', None, None),
            ('body_photo_restore', 'body_pose', (-.05, 0., .6), (0., 0., 0., 1.))],
        body_joint_publisher=SimpleNamespace(get_subscription_count=lambda: 1,
                                             publish=sent.append),
        current_body_joints=lambda: None,
        report=lambda state, **details: reports.append((state, details)),
    )
    assert not VisionTargets.send_post_grasp_next(scene)
    assert scene.state == 'fault' and scene.post_grasp_targets == [] and not sent
    assert reports[-1][0] == 'rejected'


def test_back_grasp_restores_body_photo_before_body_zero(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    publisher = SimpleNamespace(get_subscription_count=lambda: 1)
    scene = SimpleNamespace(
        front_grasp_arms=[], body_pre_grasp_used=True, attached_workpiece=None,
        grasp_target=('left', 0.), position1_goal=('left', (.4, .2, .5), (0., 0., 0., 1.)),
        vision_label='无遮挡背面', state='idle', queue=None, gripper_pending=None,
        control_state='completed', target_publishers={'left': publisher},
        joint_publishers={side: publisher for side in ('left', 'right')},
        body_joint_publisher=publisher,
        current_arm_pose=lambda side: attachment_feedback_pose(), publish_workpiece_pose=lambda pose: None,
        arm_positions={('pre', 'left'): (1.,) * 7,
                       ('body_photo', 'body_pose_ptp'): ((-.05, 0., .6), (0., 0., 0., 1.))},
        left_post_grasp_joints=(2.,) * 7,
        send_post_grasp_next=lambda: True, report=lambda state, **details: None,
    )
    response = SimpleNamespace(success=None, message='')
    scene.grasp_workpiece_pose = ((0.,0.,.2),(0.,0.,0.,1.))
    scene.tool_tip_offset_z_m = .2
    VisionTargets.attach_workpiece(scene, None, response)
    assert response.success
    assert [step[0] for step in scene.post_grasp_targets] == [
        'retreat', 'body_j4_clearance', 'pre', 'body_photo_restore']


@pytest.mark.parametrize('first_arm', ['left', 'right'])
def test_back_second_target_always_handover_before_grasp(monkeypatch, first_arm):
    VisionTargets = import_scene_node(monkeypatch)
    reports = []
    scene = SimpleNamespace(
        state='awaiting_second_target', back_first_arm=first_arm,
        back_second_payload=None, front_grasp_arms=[],
        queue_lock=threading.Lock(), queue=None, control_state='completed',
        dry_run=False, targets=[], tool_tip_offset_z_m=.2,
        attached_workpiece=(first_arm, 0.), restore_mode=False,
        report=lambda state, **details: reports.append((state, details)),
        preset_targets=[], joint_restore_steps=None, post_grasp_targets=[],
        left_post_grasp_joints=(1.,) * 7, right_post_grasp_joints=(2.,) * 7,
        left_handover_joints=(7.,) * 7,
        arm_positions={('pre', 'left'): (3.,) * 7, ('pre', 'right'): (4.,) * 7,
                       ('home', 'left'): (5.,) * 7, ('home', 'right'): (6.,) * 7,
                       ('body_home', 'body_joints'): (0.,) * 6},
    )
    def payload(side):
        return json.dumps({'label': '无遮挡背面',
                           'position1': {'x': .6, 'y': 0., 'z': .6},
                           'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1}}).encode()
    same = payload(first_arm)
    scene.queue = same
    VisionTargets.tick(scene)
    assert scene.state == 'next' and scene.back_second_payload == same
    assert [step[0] for step in scene.post_grasp_targets] == [
        'body_zero', 'transfer' if first_arm == 'left' else 'right_transfer']
    assert reports[-1][0] == 'back_handover_queued'
    scene.state = 'awaiting_second_target'
    scene.post_grasp_targets = []
    scene.back_second_payload = None
    opposite = payload('right' if first_arm == 'left' else 'left')
    scene.queue = opposite
    VisionTargets.tick(scene)
    assert scene.state == 'next' and scene.back_second_payload == opposite
    assert [step[0] for step in scene.post_grasp_targets] == [
        'body_zero', 'transfer' if first_arm == 'left' else 'right_transfer']
    assert reports[-1][0] == 'back_handover_queued'


@pytest.mark.parametrize('first_arm,y', [('left', -.050001), ('right', .05)])
def test_back_second_target_out_of_range_waits_before_handover(monkeypatch, first_arm, y):
    VisionTargets = import_scene_node(monkeypatch)
    reports = []
    payload = json.dumps({
        'label': '无遮挡正面',
        'position1': {'x': .6, 'y': y, 'z': .6},
        'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1},
    }).encode()
    scene = SimpleNamespace(
        state='awaiting_second_target', back_first_arm=first_arm,
        front_grasp_arms=[], back_second_payload=None, post_grasp_targets=[],
        queue_lock=threading.Lock(), queue=payload, control_state='completed',
        dry_run=False, targets=[], attached_workpiece=(first_arm, 0.),
        left_post_grasp_joints=(1.,) * 7, right_post_grasp_joints=(2.,) * 7,
        left_handover_joints=(3.,) * 7,
        arm_positions={('body_home', 'body_joints'): (0.,) * 6,
                       ('home', 'left'): (0.,) * 7, ('home', 'right'): (0.,) * 7},
        report=lambda event, **details: reports.append((event, details)),
    )
    scene.mqtt = Mock()
    scene.mqtt.publish.return_value.rc = 0
    scene.place_photo_request_topic = 'waitingforphoto'
    scene.grasp_photo_ready = True
    VisionTargets.tick(scene)
    assert scene.state == 'awaiting_second_target' and scene.back_second_payload is None
    assert not scene.post_grasp_targets and scene.grasp_photo_ready
    assert scene.attached_workpiece == (first_arm, 0.)
    scene.mqtt.publish.assert_called_once_with('waitingforphoto', 'no', qos=0, retain=False)
    assert reports[-1][0] == 'second_target_out_of_range_ignored'


@pytest.mark.parametrize('first_arm,receiver,y', [
    ('left', 'right', -.050001), ('right', 'left', .05),
])
def test_back_skipped_second_returns_pre_then_cleans_up_after_handover_retreat(
        monkeypatch, first_arm, receiver, y):
    VisionTargets = import_scene_node(monkeypatch)
    reports = []
    scene = SimpleNamespace(
        state='waiting', control_state='running', last_task_id='previous',
        waiting_task_id='retreat-task', post_grasp_dual_pending=False,
        post_grasp_targets=[(f'{receiver}_handover_retreat', 'joints', (1.,) * 7, None)],
        back_first_arm=first_arm, back_second_payload=b'second-target',
        back_second_skip=True, back_second_y=y, front_grasp_arms=[],
        attached_workpiece=(receiver, 0.),
        arm_positions={('pre', 'left'): (4.,) * 7, ('pre', 'right'): (5.,) * 7,
                       ('home', 'left'): (2.,) * 7, ('home', 'right'): (3.,) * 7},
        report=lambda event, **details: reports.append((event, details)),
    )
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'retreat-task'})))
    assert scene.state == 'next' and scene.second_grasp_skipped
    assert [step[0] for step in scene.post_grasp_targets] == [
        'left_return_pre', 'right_return_pre', 'body_zero', 'left_home', 'right_home',
        ]
    assert scene.back_second_payload is None and scene.front_grasp_arms == [receiver]
    assert any(event == 'second_target_skipped' for event, _ in reports)

def test_back_handover_returns_to_body_photo_before_second_grasp(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    reports = []
    second = b'second mqtt target'
    scene = SimpleNamespace(
        state='waiting', control_state='running', last_task_id=None,
        waiting_task_id='retreat-task', preset_targets=[],
        post_grasp_targets=[('right_handover_retreat', 'joints', (1.,) * 7, None)],
        back_first_arm='left', back_second_payload=second,
        front_grasp_arms=[], attached_workpiece=('right', 0.),
        queue_lock=threading.Lock(), queue=None,
        arm_positions={('pre', 'left'): (2.,) * 7, ('pre', 'right'): (3.,) * 7,
                       ('body_photo', 'body_pose_ptp'): ((-.05, 0., .6), (0., 0., 0., 1.))},
        report=lambda state, **details: reports.append((state, details)),
    )
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'retreat-task'})))
    assert [step[0] for step in scene.post_grasp_targets] == [
        'left_return_pre', 'right_return_pre', 'body_photo_restore']
    assert scene.post_grasp_targets[-1][1] == 'body_pose'
    scene.post_grasp_targets = [scene.post_grasp_targets[-1]]
    scene.state = 'waiting'
    scene.waiting_task_id = 'body-photo-task'
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'body-photo-task'})))
    assert scene.state == 'awaiting_second_target' and scene.queue == second
    assert scene.front_grasp_arms == ['right'] and scene.back_second_payload is None


def test_second_front_target_uses_opposite_arm_even_when_y_selects_first(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    reports, sent = [], []
    scene = SimpleNamespace(
        state='awaiting_second_target', front_grasp_arms=['right'],
        queue_lock=threading.Lock(), queue=None, control_state='completed',
        dry_run=False, targets=[], tool_tip_offset_z_m=.2,
        attached_workpiece=('right', 0.), restore_mode=False,
        report=lambda state, **details: reports.append((state, details)),
        send_next=lambda: sent.append('arm target'),
        preset_targets=[], joint_restore_steps=None, post_grasp_targets=[],
        arm_positions={('home', 'left'): (1.,) * 7, ('home', 'right'): (2.,) * 7},
    )
    scene.send_body_pre_grasp = lambda side: sent.append(('normal_turn', side))
    def payload(y, label='无遮挡正面'):
        return json.dumps({'label': label,
                           'position1': {'x': .6, 'y': y, 'z': .6},
                           'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1}}).encode()
    scene.queue = payload(-.11, '无遮挡背面')
    scene.mqtt = Mock()
    scene.mqtt.publish.return_value.rc = 0
    scene.place_photo_request_topic = 'waitingforphoto'
    scene.grasp_photo_ready = True
    VisionTargets.tick(scene)
    assert sent == [] and scene.state == 'awaiting_second_target' and scene.targets == [] and scene.grasp_photo_ready
    scene.state = 'awaiting_second_target'
    scene.second_grasp_skipped = False
    scene.post_grasp_targets = []
    scene.queue = payload(.11, '无遮挡背面')
    VisionTargets.tick(scene)
    assert sent[-1] == 'arm target'
    assert scene.targets[0][0] == 'left'


@pytest.mark.parametrize('first_arm,second_y,expected_arm,action', [
    ('left', .11, 'right', 'skip'),
    ('left', -.11, 'right', 'arm'),
    ('left', -.10, 'right', 'small'),
    ('left', -.05, 'right', 'small'),
    ('left', 0., 'right', 'small'),
    ('left', .049, 'right', 'small'),
    ('left', .05, 'right', 'skip'),
    ('right', -.11, 'left', 'skip'),
    ('right', -.050001, 'left', 'skip'),
    ('right', -.05, 'left', 'small'),
    ('right', 0., 'left', 'small'),
    ('right', .10, 'left', 'small'),
    ('right', .11, 'left', 'arm'),
])
def test_second_target_follows_first_arm_and_y_only_selects_extra_turn(
        monkeypatch, first_arm, second_y, expected_arm, action):
    VisionTargets = import_scene_node(monkeypatch)
    sent = []
    payload = json.dumps({
        'label': '无遮挡背面',
        'position1': {'x': .6, 'y': second_y, 'z': .6},
        'position2': {'x': .6, 'y': second_y, 'z': .6},
        'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1},
    }).encode()
    scene = SimpleNamespace(
        state='awaiting_second_target', front_grasp_arms=[first_arm],
        back_first_arm=None, queue_lock=threading.Lock(), queue=payload,
        control_state='completed', dry_run=False, targets=[],
        tool_tip_offset_z_m=.2, attached_workpiece=(first_arm, 0.),
        arm_positions={('home', 'left'): (0.,) * 7, ('home', 'right'): (0.,) * 7},
        report=lambda state, **details: None,
        send_next=lambda: sent.append(('arm', scene.targets[0][0])),
        send_second_body_turn=lambda side, target_j6_rad=None: sent.append(
            ('small', side, target_j6_rad)),
        send_body_pre_grasp=lambda side: (_ for _ in ()).throw(
            AssertionError('Second grasp must preserve the other five body joints')),
    )
    scene.mqtt = Mock()
    scene.mqtt.publish.return_value.rc = 0
    scene.place_photo_request_topic = 'waitingforphoto'
    scene.grasp_photo_ready = True
    VisionTargets.tick(scene)
    if action == 'skip':
        assert scene.state == 'awaiting_second_target' and scene.targets == [] and not sent and scene.grasp_photo_ready
        return
    assert [side for side, *_ in scene.targets] == [expected_arm, expected_arm]
    expected = (('small', expected_arm, -.5 if expected_arm == 'left' else .5)
                if action == 'small' else (action, expected_arm))
    assert sent == [expected]


@pytest.mark.parametrize('first_arm,y,action', [
    ('left', -.050001, 'skip'), ('left', -.05, 'small'),
    ('left', -.01, 'small'), ('left', 0., 'small'),
    ('left', .01, 'small'), ('left', .11, 'arm'),
    ('right', -.11, 'arm'), ('right', -.01, 'small'),
    ('right', 0., 'small'), ('right', .049, 'small'),
    ('right', .05, 'skip'),
])
def test_after_back_handover_original_arm_grasps_with_boundary_turn(
        monkeypatch, first_arm, y, action):
    VisionTargets = import_scene_node(monkeypatch)
    receiver = 'right' if first_arm == 'left' else 'left'
    sent = []
    payload = json.dumps({
        'label': '无遮挡背面',
        'position1': {'x': .6, 'y': y, 'z': .6},
        'position2': {'x': .6, 'y': y, 'z': .6},
        'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 1},
    }).encode()
    scene = SimpleNamespace(
        state='awaiting_second_target', front_grasp_arms=[receiver],
        back_first_arm=first_arm, queue_lock=threading.Lock(), queue=payload,
        control_state='completed', dry_run=False, targets=[],
        tool_tip_offset_z_m=.2, attached_workpiece=(receiver, 0.),
        arm_positions={('home', 'left'): (0.,) * 7, ('home', 'right'): (0.,) * 7},
        report=lambda state, **details: None,
        send_next=lambda: sent.append(('arm', scene.targets[0][0])),
        send_second_body_turn=lambda side, target_j6_rad=None: sent.append(
            ('small', side, target_j6_rad)),
        send_body_pre_grasp=lambda side: (_ for _ in ()).throw(
            AssertionError('Second grasp must not use the small-angle J6 preset')),
    )
    scene.mqtt = Mock()
    scene.mqtt.publish.return_value.rc = 0
    scene.place_photo_request_topic = 'waitingforphoto'
    scene.grasp_photo_ready = True
    VisionTargets.tick(scene)
    if action == 'skip':
        assert scene.state == 'awaiting_second_target' and scene.targets == [] and not sent and scene.grasp_photo_ready
        return
    assert [side for side, *_ in scene.targets] == [first_arm, first_arm]
    expected = (('small', first_arm, -.5 if first_arm == 'left' else .5)
                if action == 'small' else (action, first_arm))
    assert sent == [expected]


def test_first_turn_uses_configured_j6_and_requires_fresh_feedback(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    scene = SimpleNamespace(body_j6_small_turn_rad=.6,
                            current_body_joints=lambda: (.1, .2, .3, .4, .5, -.2))
    assert VisionTargets.body_pre_grasp_joints(scene, 'left') == pytest.approx(
        [.1, .2, .3, .4, .5, -.6])
    assert VisionTargets.body_pre_grasp_joints(scene, 'right') == pytest.approx(
        [.1, .2, .3, .4, .5, .6])
    scene.current_body_joints = lambda: None
    with pytest.raises(ValueError, match='No fresh body joint feedback'):
        VisionTargets.body_pre_grasp_joints(scene, 'left')


def test_second_center_turn_preserves_other_body_joints(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    sent = []
    scene = SimpleNamespace(
        current_body_joints=lambda: (.1, .2, .3, .4, .5, 0.),
        body_j6_small_turn_rad=.6,
        body_joint_publisher=SimpleNamespace(get_subscription_count=lambda: 1,
                                             publish=sent.append),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: object())),
        report=lambda state, **details: None,
    )
    VisionTargets.send_second_body_turn(scene, 'right',
                                        target_j6_rad=VisionTargets.j6_target(scene, 'right'))
    assert sent[0].position == pytest.approx([.1, .2, .3, .4, .5, .6])
    assert scene.body_pre_grasp_pending and scene.body_pre_grasp_used


def test_second_turn_reads_fresh_body_feedback_not_arm_feedback(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    feedback = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=10, nanosec=0)),
        name=[f'body_joint_{index}' for index in range(1, 7)],
        position=[.1, .2, .3, .4, .5, .6],
    )
    scene = SimpleNamespace(
        arm_joints=SimpleNamespace(name=['left_joint_1'], position=[9.]),
        body_joints=None, max_arm_pose_age_ns=500_000_000,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=10_100_000_000)),
    )
    assert VisionTargets.current_body_joints(scene) is None
    VisionTargets.on_body_joint_states(scene, feedback)
    assert VisionTargets.current_body_joints(scene) == pytest.approx((.1, .2, .3, .4, .5, .6))
    scene.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=11_000_000_000))
    assert VisionTargets.current_body_joints(scene) is None


@pytest.mark.parametrize('completed,skipped,event,count', [
    (['left', 'right'], False, 'post_grasp_completed', 2),
    (['left'], True, 'post_grasp_skipped_completed', 1),
])
def test_final_home_finishes_without_closing_grippers(monkeypatch, completed, skipped, event, count):
    VisionTargets = import_scene_node(monkeypatch)
    reports = []
    scene = SimpleNamespace(
        state='waiting', control_state='running', waiting_task_id='home-task',
        last_task_id=None, post_grasp_dual_pending=True,
        post_grasp_targets=[('left_home', 'joints', (), None),
                            ('right_home', 'joints', (), None)],
        attached_workpiece=('right', 0.),
        workpiece_faces={'left': 'front', 'right': 'back'},
        place_slot=1, car_navigation=FakeCarNavigation(),
        front_grasp_arms=completed, second_grasp_skipped=skipped,
        report=lambda state, **details: reports.append((state, details)),
    )
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'home-task'})))
    assert scene.car_position_target == 2
    scene.car_navigation.on_start.assert_called_once()
    assert scene.state == 'car_wait' and scene.post_grasp_targets == []
    assert scene.attached_workpiece == ('right', 0.)
    assert scene.workpiece_faces == {'left': 'front', 'right': 'back'}
    assert reports[-1] == (event, {'completed_grasps': count})


def test_status_keeps_workpiece_faces_after_auto_finish_and_later_arm_feedback(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    import scene.node as scene_module
    monkeypatch.setattr(scene_module, 'String', lambda data: SimpleNamespace(data=data))
    published = []
    scene = SimpleNamespace(
        state='waiting', control_state='running', waiting_task_id='home-task',
        last_task_id=None, post_grasp_dual_pending=True,
        post_grasp_targets=[('left_home', 'joints', (), None),
                            ('right_home', 'joints', (), None)],
        attached_workpiece=('right', 0.),
        workpiece_faces={'left': 'front', 'right': 'back'},
        place_slot=1, car_navigation=FakeCarNavigation(),
        front_grasp_arms=['left', 'right'], second_grasp_skipped=False,
        workflow_state='running',
        status_pub=SimpleNamespace(publish=lambda msg: published.append(json.loads(msg.data))),
        get_logger=lambda: SimpleNamespace(info=lambda *_: None, warning=lambda *_: None),
        arm_poses={}, current_arm_pose=lambda side: attachment_feedback_pose(),
        publish_workpiece_pose=lambda pose: None,
    )
    scene.report = lambda event, **details: VisionTargets.report(scene, event, **details)
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'home-task'})))
    assert published[-1] == {
        'state': 'scrap_success', 'completed_grasps': 2,
        'workpieces': {'left': 'front', 'right': 'back'}}
    pose = SimpleNamespace(header=SimpleNamespace(frame_id='body_base'))
    VisionTargets.on_arm_pose(scene, 'right', pose)
    VisionTargets.publish_status(scene)
    assert published[-1] == published[-2]
    assert scene.workpiece_faces == {'left': 'front', 'right': 'back'}


@pytest.mark.parametrize('releasing,receiving', [('left', 'right'), ('right', 'left')])
def test_handover_release_updates_workpiece_faces(monkeypatch, releasing, receiving):
    VisionTargets = import_scene_node(monkeypatch)
    import scene.node as scene_module
    monkeypatch.setattr(scene_module.time, 'monotonic', lambda: 10.)
    scene = SimpleNamespace(
        gripper_pending=(releasing, 0., f'{releasing}_release', 9.),
        post_grasp_targets=[(f'{releasing}_release', 'gripper', 0., None),
                            (f'{receiving}_handover_retreat', 'joints', (0.,) * 7, None)],
        workpiece_faces={releasing: 'back', receiving: None},
        report=lambda *args, **kwargs: None,
    )
    feedback = SimpleNamespace(valid=True, error_code=0, enabled=True, at_target=True,
                               position_m=0., target_position_m=0., target_active=True,
                               current_limit_reached=False, holding_position=False)
    VisionTargets.on_gripper_state(scene, releasing, feedback)
    assert scene.workpiece_faces == {releasing: None, receiving: 'front'}


def test_right_approach_waits_interval_after_right_pre_completed(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    import scene.node as scene_module
    now = [100.]
    monkeypatch.setattr(scene_module.time, 'monotonic', lambda: now[0])
    sent, reports = [], []
    scene = SimpleNamespace(
        state='waiting', waiting_task_id='right-pre-task', last_task_id='previous',
        control_state='running', post_grasp_targets=[('right_pre', 'joints', (0.,) * 7, None)],
        interval=1.5, report=lambda state, **details: reports.append((state, details)),
        send_post_grasp_next=lambda: sent.append('right_approach'),
    )
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'right-pre-task'})))
    assert scene.state == 'next' and scene.next_at == pytest.approx(101.5)
    assert scene.post_grasp_targets[0][0] == 'right_approach'
    now[0] = 101.49
    VisionTargets.tick(scene)
    assert sent == []
    now[0] = 101.5
    VisionTargets.tick(scene)
    assert sent == ['right_approach']


def test_grasp_current_limit_hold_attaches_automatically(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    import scene.node as scene_module
    monkeypatch.setattr(scene_module.time, 'monotonic', lambda: 10.)
    reports = []
    scene = SimpleNamespace(
        gripper_pending=('left', .027, 'left_grasp', 9.), state='gripper_waiting',
        report=lambda state, **details: reports.append((state, details)),
        attach_workpiece=lambda request, response: (
            setattr(response, 'success', True) or setattr(scene, 'attached_workpiece', ('left', 0.)) or response),
    )
    feedback = SimpleNamespace(
        valid=True, error_code=0, enabled=True, at_target=False,
        position_m=.02238, target_position_m=.02238, target_active=True,
        current_limit_reached=True, holding_position=True,
    )
    VisionTargets.on_gripper_state(scene, 'left', feedback)
    assert scene.attached_workpiece == ('left', 0.) and scene.gripper_pending is None
    assert reports[0] == ('gripper_completed', {
        'arm': 'left', 'step': 'left_grasp', 'completion': 'current_limit_hold',
        'position_m': .02238})

    scene.gripper_pending = ('left', 0., 'left_release', 9.)
    scene.state = 'gripper_waiting'
    VisionTargets.on_gripper_state(scene, 'left', feedback)
    assert scene.state == 'gripper_waiting' and scene.gripper_pending is not None


def test_restore_tool_z_uses_current_c_pose_and_saved_b_angle(monkeypatch, tmp_path):
    VisionTargets = import_scene_node(monkeypatch)
    angle_file = tmp_path / 'tool_z.json'
    angle_file.write_text(json.dumps({
        'arm': 'left', 'frame_id': 'body_base', 'tool_z_rotation_deg': 90.,
        'rotation_matrix_type': 'tool_z_delta',
        'rotation_matrix': [[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]],
        'flange_position': [1., 2., 3.],
        'flange_orientation': [0., 0., math.sqrt(.5), math.sqrt(.5)],
    }))
    feedback = SimpleNamespace(pose=SimpleNamespace(
        position=SimpleNamespace(x=4., y=5., z=6.),
        orientation=SimpleNamespace(x=0., y=0., z=1., w=0.)))
    sent = []
    scene = SimpleNamespace(
        dry_run=False, queue_lock=threading.Lock(), state='idle', queue=None,
        control_state='completed', tool_z_angle_file=angle_file,
        last_rotation_file=tmp_path / 'last.json',
        target_publishers={'left': SimpleNamespace(get_subscription_count=lambda: 1)},
        current_arm_pose=lambda side: feedback,
        tool_tip_offset_z_m=.2, targets=[], yaw_candidates=None,
        yaw_index=0, restore_mode=False,
        current_arm_joints=lambda side: (0., 0., 0., 0., 0., .1, 0.),
        joint_restore_steps=None,
        send_next=lambda: sent.append((scene.targets[:], scene.yaw_candidates[:])),
    )
    response = SimpleNamespace(success=None, message='')
    VisionTargets.restore_tool_z(scene, None, response)
    assert response.success
    assert sent[0][0][0][1] == (4., 5., 6.)  # C, not saved B position.
    assert sent[0][0][0][2] == pytest.approx((0., 0., math.sqrt(.5), math.sqrt(.5)))
    assert sent[0][1][0][0] == -90.
    assert scene.restore_mode


def test_restore_tool_z_refuses_dry_run(monkeypatch, tmp_path):
    VisionTargets = import_scene_node(monkeypatch)
    scene = SimpleNamespace(dry_run=True, state='idle', targets=[],
                            yaw_candidates=None, joint_restore_steps=None,
                            restore_mode=False)
    response = SimpleNamespace(success=None, message='')
    VisionTargets.restore_tool_z(scene, None, response)
    assert not response.success and 'dry_run' in response.message


def test_restore_prefers_joint5_when_wrist_six_seven_are_zero(monkeypatch, tmp_path):
    VisionTargets = import_scene_node(monkeypatch)
    angle_file = tmp_path / 'tool_z.json'
    angle_file.write_text(json.dumps({
        'arm': 'left', 'frame_id': 'body_base', 'tool_z_rotation_deg': 127.18532124600992,
        'rotation_matrix_type': 'tool_z_delta',
        'rotation_matrix': [[-0.6043950299627896, -0.7966847856939899, 0.],
                            [0.7966847856939899, -0.6043950299627896, 0.],
                            [0., 0., 1.]],
    }))
    feedback = SimpleNamespace(pose=SimpleNamespace(
        position=SimpleNamespace(x=4., y=5., z=6.),
        orientation=SimpleNamespace(x=0., y=0., z=1., w=0.)))
    sent = []
    scene = SimpleNamespace(
        dry_run=False, queue_lock=threading.Lock(), state='idle', queue=None,
        control_state='completed', tool_z_angle_file=angle_file,
        last_rotation_file=tmp_path / 'last.json',
        target_publishers={'left': SimpleNamespace(get_subscription_count=lambda: 1)},
        joint_publishers={'left': SimpleNamespace(get_subscription_count=lambda: 1)},
        current_arm_pose=lambda side: feedback,
        current_arm_joints=lambda side: (0., 0., 0., 0., 0., 0., 0.),
        tool_tip_offset_z_m=.2, targets=[], yaw_candidates=None,
        yaw_index=0, restore_mode=False,
        send_next=lambda: (_ for _ in ()).throw(AssertionError('Cartesian used')),
        send_joint_restore_step=lambda: sent.append(scene.joint_restore_steps[:]),
    )
    response = SimpleNamespace(success=None, message='')
    VisionTargets.restore_tool_z(scene, None, response)
    assert response.success and 'joint5' in response.message
    assert len(sent[0]) == 2
    assert sent[0][-1] == pytest.approx(-math.radians(127.18532124600992))
    assert scene.targets[0][1] == (4., 5., 6.)


def test_restore_completion_consumes_saved_angle(monkeypatch, tmp_path):
    VisionTargets = import_scene_node(monkeypatch)
    angle_file = tmp_path / 'tool_z.json'
    angle_file.write_text('{"tool_z_rotation_deg": 90}')
    reports = []
    scene = SimpleNamespace(
        state='waiting', control_state='running', last_task_id='old',
        waiting_task_id='new', targets=[('left', (4., 5., 6.),
                                         (0., 0., 1., 0.), (4., 5., 6.2))],
        yaw_candidates=[(-90., (0., 0., math.sqrt(.5), math.sqrt(.5)))],
        yaw_index=0, last_rotation_file=tmp_path / 'last.json',
        tool_z_angle_file=angle_file, restore_mode=True,
        joint_restore_steps=None,
        save_last_rotation=lambda record: VisionTargets.save_last_rotation(scene, record),
        save_record=VisionTargets.save_record,
        report=lambda state, **details: reports.append((state, details)),
    )
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'new'})))
    assert reports[-1][0] == 'restore_completed'
    assert not angle_file.exists()
    assert json.loads(scene.last_rotation_file.read_text())['restored_tool_z']


def test_joint5_restore_waits_for_first_step_before_sending_second(monkeypatch, tmp_path):
    VisionTargets = import_scene_node(monkeypatch)
    reports = []
    angle_file = tmp_path / 'tool_z.json'
    angle_file.write_text('{"tool_z_rotation_deg": 90}')
    scene = SimpleNamespace(
        state='waiting', control_state='running', last_task_id='old',
        waiting_task_id='first', restore_mode=True,
        joint_restore_steps=[-.8, -1.6], joint_restore_index=0,
        joint_restore_reference=(0., 0., 0., 0., 0., 0., 0.),
        restore_source_record={'tool_z_rotation_deg': 90.},
        tool_z_angle_file=angle_file, save_record=VisionTargets.save_record,
        targets=[('left', (4., 5., 6.), (0., 0., 1., 0.), (4., 5., 6.2))],
        report=lambda state, **details: reports.append((state, details)),
    )
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'first'})))
    assert scene.state == 'next' and scene.joint_restore_index == 1
    assert reports[-1][0] == 'restore_joint5_step_completed'
    residual = json.loads(angle_file.read_text())
    assert residual['tool_z_rotation_deg'] == pytest.approx(90. - math.degrees(.8))


def test_joint5_restore_rejection_stops_remaining_steps(monkeypatch, tmp_path):
    VisionTargets = import_scene_node(monkeypatch)
    reports = []
    angle_file = tmp_path / 'tool_z.json'
    angle_file.write_text('{"tool_z_rotation_deg": 127}')
    scene = SimpleNamespace(
        state='waiting', control_state='running', last_task_id='old',
        waiting_task_id='first', restore_mode=True, saw_motion=False,
        joint_restore_steps=[-.8, -1.6], joint_restore_index=0,
        targets=[('left', (4., 5., 6.), (0., 0., 1., 0.), (4., 5., 6.2))],
        yaw_candidates=[(-127., (0., 0., 0., 1.))], yaw_index=0,
        allow_tool_z_rotation=True, tool_z_angle_file=angle_file,
        report=lambda state, **details: reports.append((state, details)),
        retryable_ik_rejection=VisionTargets.retryable_ik_rejection,
    )
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'rejected', 'task_id': 'first', 'reason': 'joint5 exceeds limits/max_delta'})))
    assert scene.state == 'idle' and scene.joint_restore_steps is None
    assert angle_file.exists() and reports[-1][0] == 'rejected'


def test_interrupted_joint5_restore_requires_joint_review(monkeypatch, tmp_path):
    VisionTargets = import_scene_node(monkeypatch)
    angle_file = tmp_path / 'tool_z.json'
    angle_file.write_text('{"tool_z_rotation_deg": 90}')
    reports = []
    scene = SimpleNamespace(
        state='waiting', control_state='running', last_task_id='old',
        waiting_task_id='first', restore_mode=True, saw_motion=True,
        joint_restore_steps=[-.8, -1.6], joint_restore_index=0,
        targets=[('left', (4., 5., 6.), (0., 0., 1., 0.), (4., 5., 6.2))],
        yaw_candidates=[(-90., (0., 0., 0., 1.))], yaw_index=0,
        allow_tool_z_rotation=True, tool_z_angle_file=angle_file,
        save_record=VisionTargets.save_record,
        report=lambda state, **details: reports.append((state, details)),
        retryable_ik_rejection=VisionTargets.retryable_ik_rejection,
    )
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'fault', 'task_id': 'first', 'reason': 'motion interrupted'})))
    assert json.loads(angle_file.read_text())['restore_uncertain']
    assert scene.state == 'idle'


def test_joint5_restore_step_only_changes_fifth_joint(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    published = []
    reports = []
    start = (.1, -.2, .3, -.4, 0., 0., 0.)
    publisher = SimpleNamespace(get_subscription_count=lambda: 1,
                                publish=published.append)
    scene = SimpleNamespace(
        targets=[('left', (4., 5., 6.), (0., 0., 1., 0.), (4., 5., 6.2))],
        current_arm_joints=lambda side: start, joint_restore_reference=start,
        joint_restore_steps=[-.8, -1.6], joint_restore_index=0,
        joint_publishers={'left': publisher},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: 'now')),
        report=lambda state, **details: reports.append((state, details)),
    )
    VisionTargets.send_joint_restore_step(scene)
    assert published[0].name == [f'left_joint_{i}' for i in range(1, 8)]
    assert published[0].position == list(start[:4]) + [-.8] + list(start[5:])
    assert scene.state == 'waiting' and reports[-1][0] == 'restore_joint5_sent'


def test_arm_position_body_pose_publishes_and_completes(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    from builtin_interfaces.msg import Time
    sent, reports = [], []

    class Publisher:
        def get_subscription_count(self):
            return 1

        def publish(self, message):
            sent.append(message)

    scene = SimpleNamespace(
        dry_run=False, state='idle', queue=None, queue_lock=threading.Lock(),
        restore_mode=False, control_state='completed', preset_targets=[], preset_name=None,
        body_pose_publisher=Publisher(), joint_publishers={},
        arm_positions={2: 'body_photo', ('body_photo', 'body_pose'):
                       ((-.05, 0., .6), (0., .38941332986322064, 0., .9210631132147452))},
        current_body_joints=lambda: (0.,) * 6,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time)),
        report=lambda state, **details: reports.append((state, details)),
        last_task_id='previous', waiting_task_id=None,
    )
    VisionTargets.on_arm_position(scene, SimpleNamespace(data=2))
    assert len(sent) == 1 and sent[0].header.frame_id == 'body_base'
    assert sent[0].pose.position.z == .6
    assert scene.state == 'waiting'
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'body-task'})))
    assert scene.state == 'idle' and reports[-1] == (
        'arm_position_completed', {'position': 'body_photo'})


def test_arm_position_body_photo_uses_linear_topic_even_with_ptp_config(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    from builtin_interfaces.msg import Time
    sent, reports = [], []
    publisher = SimpleNamespace(get_subscription_count=lambda: 1, publish=sent.append)
    scene = SimpleNamespace(
        dry_run=False, state='idle', queue=None, queue_lock=threading.Lock(),
        restore_mode=False, control_state='completed', preset_targets=[], preset_name=None,
        body_pose_publisher=publisher, joint_publishers={},
        arm_positions={2: 'body_photo', ('body_photo', 'body_pose_ptp'):
                       ((-.05, 0., .6), (0., .38941332986322064, 0., .9210631132147452))},
        current_body_joints=lambda: (0.,) * 6,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time)),
        report=lambda state, **details: reports.append((state, details)),
        last_task_id='previous', waiting_task_id=None,
    )
    VisionTargets.on_arm_position(scene, SimpleNamespace(data=2))
    assert len(sent) == 1 and sent[0].header.frame_id == 'body_base'
    assert scene.state == 'waiting'
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'body-ptp-task'})))
    assert reports[-1] == ('arm_position_completed', {'position': 'body_photo'})


@pytest.mark.parametrize('j6', [-.6, .6])
def test_arm_position_body_photo_adds_j4_after_j6_turn(monkeypatch, j6):
    VisionTargets = import_scene_node(monkeypatch)
    from builtin_interfaces.msg import Time
    joints_sent, poses_sent, reports = [], [], []
    joint_pub = SimpleNamespace(get_subscription_count=lambda: 1, publish=joints_sent.append)
    pose_pub = SimpleNamespace(get_subscription_count=lambda: 1, publish=poses_sent.append)
    scene = SimpleNamespace(
        dry_run=False, state='idle', queue=None, queue_lock=threading.Lock(),
        restore_mode=False, control_state='completed', preset_targets=[], preset_name=None,
        body_joint_publisher=joint_pub, body_pose_publisher=pose_pub,
        arm_positions={2: 'body_photo', ('body_photo', 'body_pose_ptp'):
                       ((-.05, 0., .6), (0., .38941332986322064, 0., .9210631132147452))},
        current_body_joints=lambda: (.2, .3, .4, -.5, .6, j6),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time)),
        report=lambda state, **details: reports.append((state, details)),
        last_task_id=None, waiting_task_id=None,
    )
    VisionTargets.on_arm_position(scene, SimpleNamespace(data=2))
    assert joints_sent[0].position == pytest.approx([.2, .3, .4, -.35, .6, j6])
    assert not poses_sent
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'j4-task'})))
    assert scene.state == 'next' and not poses_sent
    VisionTargets.send_body_pose_preset(scene)
    assert poses_sent[0].pose.position.x == pytest.approx(-.05)
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'photo-task'})))
    assert reports[-1] == ('arm_position_completed', {'position': 'body_photo'})


def test_arm_position_body_joints_publishes_and_completes(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    from builtin_interfaces.msg import Time
    sent, reports = [], []
    publisher = SimpleNamespace(get_subscription_count=lambda: 1, publish=sent.append)
    scene = SimpleNamespace(
        dry_run=False, state='idle', queue=None, queue_lock=threading.Lock(),
        restore_mode=False, control_state='completed', preset_targets=[], preset_name=None,
        body_joint_publisher=publisher, joint_publishers={},
        arm_positions={3: 'body_home', ('body_home', 'body_joints'): (0.,) * 6},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=Time)),
        report=lambda state, **details: reports.append((state, details)),
        last_task_id='previous', waiting_task_id=None,
    )
    VisionTargets.on_arm_position(scene, SimpleNamespace(data=3))
    assert len(sent) == 1
    assert sent[0].name == [f'body_joint_{index}' for index in range(1, 7)]
    assert list(sent[0].position) == [0.] * 6
    assert scene.state == 'waiting'
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'body-task'})))
    assert scene.state == 'idle'
    assert reports[-1] == ('arm_position_completed', {'position': 'body_home'})


@pytest.mark.parametrize('side', ['left', 'right'])
@pytest.mark.parametrize('transferred', [False, True])
def test_place_full_orientation_preserves_workpiece_origin(monkeypatch, side, transferred):
    VisionTargets = import_scene_node(monkeypatch)
    from scene.geometry import quaternion_multiply, rotate_vector
    half = math.sqrt(.5)
    flange_q = (0., 0., 0., 1.)
    relative_q = (1., 0., 0., 0.) if transferred else (0., 0., -half, half)
    offset = (.03, -.04, .2) if transferred else (0., 0., .2)
    target_q = (0., half, 0., half)
    sent = []
    scene = SimpleNamespace(
        place_actions=[('orientation', side)],
        ptp_publishers={side: SimpleNamespace(get_subscription_count=lambda: 1, publish=sent.append)},
        current_arm_pose=lambda arm: SimpleNamespace(pose=SimpleNamespace(
            position=SimpleNamespace(x=.4, y=.1, z=.6),
            orientation=SimpleNamespace(**dict(zip('xyzw', flange_q))))),
        workpiece_attachments={side: (90., (offset, relative_q) if transferred else None)},
        tool_tip_offset_z_m=.2, place_target=((.5, .2, .3), target_q),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: None)),
        report=Mock())
    VisionTargets.send_place_next(scene)
    message = sent[-1]
    commanded_q = tuple(getattr(message.pose.orientation, axis) for axis in 'xyzw')
    assert quaternion_multiply(commanded_q, relative_q) == pytest.approx(target_q)
    commanded_p = tuple(getattr(message.pose.position, axis) for axis in 'xyz')
    assert tuple(a+b for a,b in zip(commanded_p, rotate_vector(commanded_q, offset))) == pytest.approx(
        tuple(a+b for a,b in zip((.4,.1,.6), offset)))
    assert scene.place_step == ('orientation', side)
    assert scene.state == 'waiting'
    geometry = [call.kwargs for call in scene.report.call_args_list
                if call.args[0] == 'place_geometry']
    assert geometry[0]['flange_target_position'] == pytest.approx(commanded_p)
    assert geometry[0]['estimated_workpiece_target_position'] == pytest.approx(
        tuple(a+b for a,b in zip((.4,.1,.6), offset)))


@pytest.mark.parametrize('faces,slot,parking', [
    ({'left': 'front', 'right': 'front'}, 1, 2),
    ({'left': None, 'right': 'front'}, 2, 2),
    ({'left': 'back', 'right': None}, 3, 3),
    ({'left': None, 'right': 'back'}, 4, 5),
    ({'left': None, 'right': None}, 4, None),
    ({'left': 'front', 'right': None}, 9, None),
])
def test_car_position_maps_to_http_station_without_starting_place(monkeypatch, faces, slot, parking):
    VisionTargets = import_scene_node(monkeypatch)
    sent = []
    scene = SimpleNamespace(workpiece_faces=faces, place_slot=slot, state='idle',
                            car_navigation=FakeCarNavigation(lambda m: sent.append(m.data)), report=Mock())
    VisionTargets.update_car_position(scene)
    assert sent == ([parking] if parking is not None else [])
    assert scene.car_position_target == parking
    if parking is not None:
        assert scene.car_navigation.station == f'S{parking}'
        assert scene.state == 'car_wait'


@pytest.mark.parametrize('placement', [False, True])
@pytest.mark.parametrize('failure_state', ['fault', 'rejected'])
def test_disconnect_retains_current_scene_step_and_resumes_new_task(monkeypatch, placement, failure_state):
    VisionTargets = import_scene_node(monkeypatch)
    actions = [('arm_preset', 'right'), ('orientation', 'right')]
    targets = [('body_photo', 'body_pose', (), None)]
    scene = SimpleNamespace(state='waiting', control_state='running',
        waiting_task_id='interrupted', last_task_id='previous',
        place_step=('arm_preset', 'right') if placement else None,
        place_actions=actions.copy(), place_active=placement,
        preset_targets=targets.copy(), preset_name='body_photo' if not placement else None,
        start_sequence_stage='start_photo' if not placement else None,
        report=Mock(), interval=0.)
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': failure_state, 'task_id': 'interrupted',
        'reason': 'Controller disconnected or feedback interrupted'})))
    assert scene.state == 'reconnect_waiting'
    assert scene.place_actions == actions and scene.preset_targets == targets
    assert scene.place_active == placement
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'resuming', 'task_id': 'unrelated', 'retry_of': 'other'})))
    assert scene.state == 'reconnect_waiting'
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'resuming', 'task_id': 'retried', 'retry_of': 'interrupted'})))
    assert scene.state == 'waiting' and scene.waiting_task_id == 'retried'
    assert scene.workflow_state == 'running'
    # A delayed completion for the old execution must not advance the retained step.
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'interrupted'})))
    assert scene.state == 'waiting' and scene.place_actions == actions
    if placement:
        VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
            'state': 'completed', 'task_id': 'retried'})))
        assert scene.state == 'next'
        assert scene.place_actions == [('orientation', 'right')]
        assert scene.place_step is None


@pytest.mark.parametrize('direction,delta', [(1, .10), (-1, -.05)])
def test_body_move_is_relative_linear_target_and_waits_for_completion(monkeypatch, direction, delta):
    VisionTargets = import_scene_node(monkeypatch)
    import time
    sent = []
    feedback = SimpleNamespace(header=SimpleNamespace(frame_id='body_base', stamp='feedback'),
        pose=SimpleNamespace(position=SimpleNamespace(x=-.1, y=.02, z=.55),
                             orientation=SimpleNamespace(x=0., y=.6, z=0., w=.8)))
    scene = SimpleNamespace(queue_lock=threading.Lock(), dry_run=False, state='idle',
        queue=None, restore_mode=False, preset_name=None, control_state='completed',
        body_pose_feedback=(feedback, time.monotonic()),
        body_pose_publisher=SimpleNamespace(get_subscription_count=lambda: 1, publish=sent.append),
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: 'fresh')),
        report=Mock(), last_task_id='old')
    VisionTargets.on_body_move(scene, SimpleNamespace(data=direction))
    command = sent[-1]
    assert command.header.stamp == 'fresh'
    assert command.pose.position.x == -.1 and command.pose.position.y == .02
    assert command.pose.position.z == pytest.approx(.55 + delta)
    assert command.pose.orientation == feedback.pose.orientation
    assert feedback.pose.position.z == .55
    assert scene.body_move_pending and scene.state == 'waiting'
    # Repeating the command while moving must not queue another relative move.
    VisionTargets.on_body_move(scene, SimpleNamespace(data=direction))
    assert len(sent) == 1
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'running', 'task_id': 'move'})))
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'move'})))
    assert scene.state == 'idle' and not scene.body_move_pending


@pytest.mark.parametrize('case', ['invalid', 'stale', 'missing', 'dry_run', 'subscriber', 'nan', 'quaternion'])
def test_body_move_rejects_invalid_or_unavailable_motion(monkeypatch, case):
    VisionTargets = import_scene_node(monkeypatch)
    import time
    feedback = SimpleNamespace(header=SimpleNamespace(frame_id='body_base'),
        pose=SimpleNamespace(position=SimpleNamespace(x=0., y=0., z=.55),
                             orientation=SimpleNamespace(x=0., y=0., z=0., w=1.)))
    publisher = Mock()
    publisher.get_subscription_count.return_value = 0 if case == 'subscriber' else 1
    scene = SimpleNamespace(queue_lock=threading.Lock(), dry_run=case == 'dry_run', state='idle',
        queue=None, restore_mode=False, preset_name=None, control_state='completed', report=Mock(),
        body_pose_feedback=None if case == 'missing' else (feedback, time.monotonic() - (1. if case == 'stale' else 0.)),
        body_pose_publisher=publisher)
    if case == 'nan':
        feedback.pose.position.z = float('nan')
    if case == 'quaternion':
        feedback.pose.orientation.w = 0.
    VisionTargets.on_body_move(scene, SimpleNamespace(data=0 if case == 'invalid' else 1))
    publisher.publish.assert_not_called()
    assert scene.state == 'idle'
    assert scene.report.call_args.args[0] == 'rejected'


@pytest.mark.parametrize('case', ['valid', 'stale', 'missing', 'subscriber'])
def test_body_move_two_only_increments_latest_j4(monkeypatch, case):
    VisionTargets = import_scene_node(monkeypatch)
    joints = (.1, .2, -.3, .4, -.5, .6)
    sent = []
    clock = SimpleNamespace(nanoseconds=10**9, to_msg=lambda: 'fresh')
    scene = SimpleNamespace(queue_lock=threading.Lock(), dry_run=False, state='idle',
        queue=None, restore_mode=False, preset_name=None, control_state='completed',
        body_joints=None if case == 'missing' else SimpleNamespace(
            header=SimpleNamespace(stamp=SimpleNamespace(sec=0 if case == 'stale' else 1, nanosec=0)),
            name=[f'body_joint_{i}' for i in range(6, 0, -1)], position=list(reversed(joints))),
        max_arm_pose_age_ns=500_000_000,
        current_body_joints=lambda: VisionTargets.current_body_joints(scene),
        body_joint_publisher=SimpleNamespace(get_subscription_count=lambda: 0 if case == 'subscriber' else 1,
                                              publish=sent.append),
        get_clock=lambda: SimpleNamespace(now=lambda: clock), report=Mock(), last_task_id='old')
    VisionTargets.on_body_move(scene, SimpleNamespace(data=2))
    if case != 'valid':
        assert not sent and scene.state == 'idle'
        return
    target = sent[-1]
    assert target.position == pytest.approx((.1, .2, -.3, .55, -.5, .6))
    assert target.name == [f'body_joint_{i}' for i in range(1, 7)]
    assert target.header.stamp == 'fresh'
    assert scene.body_joints.position == list(reversed(joints))
    assert scene.body_move_pending and scene.state == 'waiting'
    VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
        'state': 'completed', 'task_id': 'j4-task'})))
    assert scene.state == 'idle' and not scene.body_move_pending


@pytest.mark.parametrize('after_handover', [False, True])
def test_second_place_waits_for_parking_in_branch_specific_order(monkeypatch, after_handover):
    VisionTargets = import_scene_node(monkeypatch)
    import scene.node as scene_module
    monkeypatch.setattr(scene_module.mqtt, 'MQTT_ERR_SUCCESS', 0, raising=False)
    events = []
    scene = SimpleNamespace(place_items_completed=1, place_after_handover=False,
        place_slot=2, place_active=True, place_mode='handover' if after_handover else 'placement',
        workpiece_faces={'left': None, 'right': 'front'}, place_actions=[], place_step=None,
        place_side='right', place_payload=None, car_position_target=1,
        body_pose_ptp_publisher=SimpleNamespace(get_subscription_count=lambda: 1,
                                               publish=lambda m: events.append('photo_pose')),
        car_navigation=FakeCarNavigation(lambda m: events.append(('parking', m.data))),
        arm_positions={('body_place_photo', 'body_pose_ptp'): ((0., 0., .68), (0., 0., 0., 1.))},
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(to_msg=lambda: None)),
        mqtt=SimpleNamespace(publish=lambda *args, **kw: (events.append('mqtt_place') or SimpleNamespace(rc=0))),
        place_photo_request_topic='waitingforphoto', report=Mock(), state='next', last_task_id=None)
    if after_handover:
        VisionTargets.send_place_next(scene)
    else:
        VisionTargets.plan_next_place(scene)
    if not after_handover:
        assert events == ['photo_pose'] and scene.car_position_target == 1
        VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
            'state': 'completed', 'task_id': 'photo'})))
        VisionTargets.send_place_next(scene)
    assert scene.state == 'parking_wait'
    assert 'mqtt_place' not in events
    # While HTTP reports moving, neither arm motion nor MQTT may advance.
    VisionTargets.poll_car_navigation(scene)
    assert scene.state == 'parking_wait'
    scene.car_navigation.allow_arrival = True
    VisionTargets.poll_car_navigation(scene)
    assert scene.state == 'next'
    VisionTargets.send_place_next(scene)
    if after_handover:
        assert events[-1] == 'photo_pose' and 'mqtt_place' not in events
        VisionTargets.on_control_status(scene, SimpleNamespace(data=json.dumps({
            'state': 'completed', 'task_id': 'photo'})))
        VisionTargets.send_place_next(scene)
    assert events[-1] == 'mqtt_place' and scene.state == 'place_mqtt_wait'
    expected = [('parking', 2), 'photo_pose', 'mqtt_place'] if after_handover else [
        'photo_pose', ('parking', 2), 'mqtt_place']
    assert events == expected


def test_place_request_during_initial_car_trip_waits_for_http_arrival(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    scene = SimpleNamespace(state='car_wait', car_place_requested=False,
                            car_navigation=FakeCarNavigation(), report=Mock())
    scene.car_navigation.start('S1')
    VisionTargets.start_place(scene)
    assert scene.car_place_requested and scene.state == 'car_wait'
    VisionTargets.poll_car_navigation(scene)
    assert scene.state == 'car_wait'
    started = []
    monkeypatch.setattr(VisionTargets, 'start_place', lambda obj: started.append(obj.state))
    scene.car_navigation.allow_arrival = True
    VisionTargets.poll_car_navigation(scene)
    assert started == ['idle'] and not scene.car_place_requested


def test_http_navigation_failure_retains_placement_actions_and_never_advances(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    actions = [('parking', 'right'), ('body_pose', 'body_place_photo')]
    scene = SimpleNamespace(state='parking_wait', place_active=True, place_actions=actions.copy(),
                            car_navigation=FakeCarNavigation(), report=Mock())
    scene.car_navigation.state = 'failed'
    scene.car_navigation.reason = 'Car canceled: manual takeover'
    VisionTargets.poll_car_navigation(scene)
    assert scene.state == 'car_failed' and scene.place_actions == actions
    assert scene.report.call_args.args[0] == 'rejected'


def test_start_navigates_to_s6_and_automatically_grasps_after_arrival(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    scene = SimpleNamespace(state='idle', preset_name=None, start_sequence_stage=None,
        dry_run=False, queue=None, restore_mode=False, control_state='completed',
        grasp_require_s6_ready=False,
        attached_workpiece=None, workpiece_faces={'left': None, 'right': None},
        car_navigation=FakeCarNavigation(), send_parallel_grippers=Mock(), report=Mock(),
        gripper_publishers={side: SimpleNamespace(get_subscription_count=lambda: 1)
                            for side in ('left', 'right')})
    VisionTargets.on_start(scene, SimpleNamespace(data='start'))
    assert scene.car_navigation.station == 'S6' and scene.state == 'car_wait'
    assert scene.car_grasp_entry_pending and not scene.grasp_entry_arrived
    scene.send_parallel_grippers.assert_not_called()
    VisionTargets.on_start(scene, SimpleNamespace(data='grasp'))
    VisionTargets.start_place(scene)
    assert not scene.car_place_requested
    VisionTargets.poll_car_navigation(scene)
    assert scene.state == 'car_wait'
    scene.car_navigation.allow_arrival = True
    VisionTargets.poll_car_navigation(scene)
    assert scene.state == 'idle' and scene.auto_cycle_active
    scene.send_parallel_grippers.assert_called_once_with('start')
    assert not scene.grasp_entry_arrived
    assert scene.start_sequence_stage == 'start_grippers'


def test_failed_s6_trip_does_not_authorize_grasp(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    scene = SimpleNamespace(state='car_wait', car_grasp_entry_pending=True,
        grasp_entry_arrived=False, car_navigation=FakeCarNavigation(), report=Mock())
    scene.car_navigation.state = 'failed'
    scene.car_navigation.reason = 'Navigation canceled'
    VisionTargets.poll_car_navigation(scene)
    assert scene.state == 'car_failed' and not scene.grasp_entry_arrived
    assert scene.car_grasp_entry_pending


@pytest.mark.parametrize('value,allowed', [
    ({'ready': True, 'currentStation': 'S6'}, True),
    ({'ready': True, 'currentStation': 's6'}, True),
    ({'ready': True, 'currentStation': 'S5'}, False),
    ({'ready': False, 'currentStation': 'S6', 'reason': 'manual'}, False),
    ({'ready': True}, False),
    ({'ready': 'true', 'currentStation': 'S6'}, False),
    (None, False),
    (TimeoutError('network timeout'), False),
])
def test_grasp_checks_current_station_without_start(monkeypatch, value, allowed):
    from concurrent.futures import Future
    VisionTargets = import_scene_node(monkeypatch)
    calls = []
    def call(path, body):
        calls.append((path, body))
        if isinstance(value, Exception):
            raise value
        return value
    def submit(fn, *args):
        future = Future()
        try:
            future.set_result(fn(*args))
        except Exception as exc:
            future.set_exception(exc)
        return future
    nav = SimpleNamespace(client=SimpleNamespace(call=call),
                          executor=SimpleNamespace(submit=submit), start=Mock())
    scene = SimpleNamespace(state='idle', preset_name=None, start_sequence_stage=None,
        dry_run=False, queue=None, restore_mode=False, control_state='completed',
        attached_workpiece=None, workpiece_faces={'left': None, 'right': None},
        car_navigation=nav, send_parallel_grippers=Mock(), report=Mock(),
        gripper_publishers={side: SimpleNamespace(get_subscription_count=lambda: 1)
                            for side in ('left', 'right')})
    # An old arrival flag must not bypass the new live check.
    scene.grasp_entry_arrived = True
    VisionTargets.on_start(scene, SimpleNamespace(data='grasp'))
    assert scene.state == 'grasp_station_check'
    assert calls == [('/ready', None)]
    scene.send_parallel_grippers.assert_not_called()
    VisionTargets.on_start(scene, SimpleNamespace(data='grasp'))
    assert calls == [('/ready', None)]
    VisionTargets.tick(scene)
    nav.start.assert_not_called()
    if allowed:
        scene.send_parallel_grippers.assert_called_once_with('start')
        assert scene.start_sequence_stage == 'start_grippers'
    else:
        scene.send_parallel_grippers.assert_not_called()
        assert scene.state == 'idle' and not scene.grasp_photo_ready
        assert scene.report.call_args.args[0] == 'rejected'


def test_grasp_station_query_waits_and_rechecks_control(monkeypatch):
    from concurrent.futures import Future
    VisionTargets = import_scene_node(monkeypatch)
    future = Future()
    scene = SimpleNamespace(state='idle', preset_name=None, start_sequence_stage=None,
        dry_run=False, queue=None, restore_mode=False, control_state='completed',
        attached_workpiece=None, workpiece_faces={'left': None, 'right': None},
        car_navigation=SimpleNamespace(executor=SimpleNamespace(submit=lambda *args: future),
                                       client=SimpleNamespace(call=Mock())),
        send_parallel_grippers=Mock(), report=Mock(),
        gripper_publishers={side: SimpleNamespace(get_subscription_count=lambda: 1)
                            for side in ('left', 'right')})
    VisionTargets.on_start(scene, SimpleNamespace(data='grasp'))
    VisionTargets.tick(scene)
    assert scene.state == 'grasp_station_check'
    scene.send_parallel_grippers.assert_not_called()
    scene.control_state = 'running'
    future.set_result({'ready': True, 'currentStation': 'S6'})
    VisionTargets.tick(scene)
    scene.send_parallel_grippers.assert_not_called()
    assert scene.report.call_args.args[0] == 'rejected'


@pytest.mark.parametrize('busy', [False, True])
def test_grasp_test_mode_bypasses_station_but_preserves_busy_guard(monkeypatch, busy):
    VisionTargets = import_scene_node(monkeypatch)
    scene = SimpleNamespace(state='waiting' if busy else 'idle', preset_name=None,
        start_sequence_stage=None, grasp_require_s6_ready=False,
        car_navigation=SimpleNamespace(executor=SimpleNamespace(submit=Mock())),
        gripper_publishers={side: SimpleNamespace(get_subscription_count=lambda: 1)
                            for side in ('left', 'right')},
        report=Mock(), send_parallel_grippers=Mock())
    VisionTargets.on_start(scene, SimpleNamespace(data='grasp'))
    scene.car_navigation.executor.submit.assert_not_called()
    if busy:
        scene.send_parallel_grippers.assert_not_called()
    else:
        scene.send_parallel_grippers.assert_called_once_with('start')
        assert scene.start_sequence_stage == 'start_grippers'


@pytest.mark.parametrize('held', [False, True])
@pytest.mark.parametrize('waiting', ['idle', 'awaiting_second_target'])
def test_all_no_photo_result_dispatches_end_or_place(monkeypatch, held, waiting):
    VisionTargets = import_scene_node(monkeypatch)
    end, place = Mock(), Mock()
    monkeypatch.setattr(VisionTargets, 'handle_start', end)
    monkeypatch.setattr(VisionTargets, 'start_place', place)
    payload = json.dumps(dict.fromkeys(('label','position1','position2','orientation'), 'no')).encode()
    scene = SimpleNamespace(state=waiting, queue_lock=threading.Lock(), queue=None,
        grasp_photo_ready=True, restore_mode=False, dry_run=False, control_state='completed',
        attached_workpiece=('left', 0.) if held else None,
        workpiece_faces={'left': 'front' if held else None, 'right': None},
        report=Mock(), get_logger=lambda: SimpleNamespace(warning=Mock()),
        arm_positions={('body_home','body_joints'): [0.]*6,
                       ('home','left'): [1.]*7, ('home','right'): [-1.]*7})
    VisionTargets.on_message(scene, None, None, SimpleNamespace(retain=False, payload=payload))
    assert scene.queue == payload
    VisionTargets.tick(scene)
    assert not scene.grasp_photo_ready
    if held:
        assert scene.state == 'next'
        assert [s[0] for s in scene.post_grasp_targets] == ['empty_body_home','left_empty_home','right_empty_home']
        place.assert_not_called()
        end.assert_not_called()
    else:
        assert end.call_args.args[1].data == 'end'
        place.assert_not_called()
    assert scene.attached_workpiece == (('left', 0.) if held else None)


@pytest.mark.parametrize('retained,ready,state', [(True,True,'idle'),(False,False,'idle'),(False,True,'waiting')])
def test_all_no_ignored_outside_photo_wait(monkeypatch, retained, ready, state):
    VisionTargets = import_scene_node(monkeypatch)
    payload = json.dumps(dict.fromkeys(('label','position1','position2','orientation'), 'no')).encode()
    scene = SimpleNamespace(state=state, queue_lock=threading.Lock(), queue=None,
        grasp_photo_ready=ready, restore_mode=False, attached_workpiece=None,
        get_logger=lambda: SimpleNamespace(warning=Mock()))
    VisionTargets.on_message(scene,None,None,SimpleNamespace(retain=retained,payload=payload))
    assert scene.queue is None


def test_partial_no_does_not_complete_grasp(monkeypatch):
    VisionTargets = import_scene_node(monkeypatch)
    payload = json.dumps({'label':'no','position1':'no','position2':{'x':1},'orientation':'no'}).encode()
    scene = SimpleNamespace()
    VisionTargets.on_message(scene,None,None,SimpleNamespace(retain=False,payload=payload))
    assert not hasattr(scene,'queue')
