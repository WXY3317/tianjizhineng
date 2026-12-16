import base64
import json
import threading
from types import SimpleNamespace
import pytest
from test_a2 import make_scene,payload
from test_dry_run import import_scene_node
from test_outside_elbow import orientation,BOUNDS
from scene.workpiece_range import outside_y_a1


def mqtt_scene(state='idle'):
    logs=[]
    node=SimpleNamespace(state=state,queue=None,queue_lock=threading.Lock(),
        mqtt_topic='vs/workpiece/6d_pose',place_mqtt_topic='vs/workpiece/place_pose',
        place_payload=None,grasp_photo_ready=True,restore_mode=False,attached_workpiece=None,
        get_logger=lambda:SimpleNamespace(info=logs.append,warning=lambda _:None))
    return node,logs


@pytest.mark.parametrize('retained,state',[(False,'idle'),(True,'idle'),(False,'waiting')])
def test_raw_payload_logged_verbatim_before_acceptance_filter(monkeypatch,retained,state):
    Node=import_scene_node(monkeypatch);node,logs=mqtt_scene(state)
    raw=payload('left')
    message=SimpleNamespace(topic=node.mqtt_topic,payload=raw,retain=retained,qos=0)
    Node.on_message(node,None,None,message)
    assert len(logs)==1
    record=json.loads(logs[0].split(': ',1)[1])
    assert record['payload'].encode()==raw
    assert record['topic']==node.mqtt_topic and record['retain']==retained
    assert record['qos']==0 and record['scene_state']==state
    assert record['received_unix_ns']>0
    assert (node.queue==raw)==(not retained and state=='idle')


@pytest.mark.parametrize('raw',[b'not json',b'\xff\x00\xfe',"{'label': '未知',\n 'x': 0.8238695958467621}".encode()])
def test_malformed_or_unsupported_messages_still_have_lossless_single_line_log(monkeypatch,raw):
    Node=import_scene_node(monkeypatch);node,logs=mqtt_scene()
    Node.on_message(node,None,None,SimpleNamespace(topic=node.mqtt_topic,payload=raw,retain=False))
    assert len(logs)==1 and len(logs[0].splitlines())==1
    record=json.loads(logs[0].split(': ',1)[1])
    recovered=(base64.b64decode(record['payload_base64']) if record['payload'] is None
               else record['payload'].encode())
    assert recovered==raw


def test_place_message_logs_full_payload_without_changing_queue(monkeypatch):
    Node=import_scene_node(monkeypatch);node,logs=mqtt_scene('place_mqtt_wait')
    raw=b'{"test_place": 1}'
    Node.on_message(node,None,None,SimpleNamespace(topic=node.place_mqtt_topic,payload=raw,retain=False))
    assert node.place_payload==raw and node.queue is None
    assert json.loads(logs[0].split(': ',1)[1])['topic']==node.place_mqtt_topic


@pytest.mark.parametrize('label',['无遮挡正面','无遮挡背面'])
@pytest.mark.parametrize('threshold,tilt,flow',[(50.,48.,'A1'),(40.,44.,'A3'),
    (50.,50.,'A1'),(40.,40.,'A1'),(50.,50.00001,'A3')])
def test_configured_threshold_controls_both_outside_branches(monkeypatch,label,threshold,tilt,flow):
    Node,node,sent,reports=make_scene(monkeypatch,'left')
    node.dry_run=True;node.workpiece_range=BOUNDS;node.outside_grasp_tilt_threshold_deg=threshold
    data=json.loads(payload('left',label,tilt));data['position2']['y']=.3
    data['orientation']=dict(zip('xyzw',orientation(90.,tilt)))
    node.queue=json.dumps(data).encode();Node.tick(node)
    assert node.grasp_flow==flow
    record=next(d for event,d in reports if event==f'outside_y_{flow.lower()}_routed')
    assert record['tilt_threshold_deg']==threshold
    assert not sent


@pytest.mark.parametrize('tilt,flow',[(20.,'A1'),(30.,'A2')])
def test_outside_threshold_does_not_change_inside_classification(monkeypatch,tilt,flow):
    Node,node,sent,reports=make_scene(monkeypatch,'left')
    node.dry_run=True;node.workpiece_range=BOUNDS;node.outside_grasp_tilt_threshold_deg=10.
    node.grasp_tilt_threshold_deg=25.;node.queue=payload('left',tilt=tilt)
    Node.tick(node)
    assert node.grasp_flow==flow and not node.outside_elbow_grasp and not node.a3_grasp


@pytest.mark.parametrize('threshold',[0.,-1.,float('nan'),float('inf'),90.1,True])
def test_invalid_outside_threshold_is_rejected(threshold):
    with pytest.raises(ValueError,match='outside_grasp_tilt_threshold_deg'):
        outside_y_a1((.6,.3,.4),orientation(90.),BOUNDS,45.,threshold)


def test_configured_threshold_keeps_original_a1_heading_requirement(monkeypatch):
    Node,node,sent,reports=make_scene(monkeypatch,'left')
    node.dry_run=True;node.workpiece_range=BOUNDS;node.outside_grasp_tilt_threshold_deg=50.
    data=json.loads(payload('left',tilt=48.));data['position2']['y']=.3
    data['orientation']=dict(zip('xyzw',orientation(270.,48.)))
    node.queue=json.dumps(data).encode();Node.tick(node)
    assert reports[-1][0]=='outside_low_ignored' and not sent


def test_unrelated_topic_is_not_queued_or_logged(monkeypatch):
    Node=import_scene_node(monkeypatch);node,logs=mqtt_scene()
    Node.on_message(node,None,None,SimpleNamespace(topic='unrelated',payload=b'test',retain=False))
    assert node.queue is None and logs==[]
