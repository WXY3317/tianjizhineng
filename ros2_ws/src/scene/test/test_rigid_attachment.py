import math
from types import SimpleNamespace
import numpy as np
import pytest
from scipy.spatial.transform import Rotation
from scene.geometry import relative_pose,compose_pose,quaternion_multiply
from scene.place import flange_place_target
from test_a2 import make_scene


def transform(p,q):
    t=np.eye(4);t[:3,:3]=Rotation.from_quat(q).as_matrix();t[:3,3]=p
    return t


def pose(position,orientation):
    return SimpleNamespace(header=SimpleNamespace(frame_id='body_base',stamp=SimpleNamespace(sec=1,nanosec=0)),
        pose=SimpleNamespace(position=SimpleNamespace(**dict(zip('xyz',position))),
                             orientation=SimpleNamespace(**dict(zip('xyzw',orientation)))))


@pytest.mark.parametrize('angles',[(20.,30.,40.),(-45.,70.,110.),(0.,0.,180.)])
def test_full_relative_transform_matches_matrix_reference(angles):
    ref=((.4,.2,.3),Rotation.from_euler('xyz',angles,degrees=True).as_quat())
    obj=((.6,-.1,.5),Rotation.from_euler('xyz',[-10.,45.,75.],degrees=True).as_quat())
    rel=relative_pose(*ref,*obj)
    assert transform(*rel)==pytest.approx(np.linalg.inv(transform(*ref))@transform(*obj))
    assert transform(*compose_pose(*ref,rel))==pytest.approx(transform(*obj))


@pytest.mark.parametrize('side',['left','right'])
@pytest.mark.parametrize('second',[False,True])
def test_grasp_uses_original_mqtt_and_actual_feedback_then_tracks_full_motion(monkeypatch,side,second):
    VisionTargets,scene,_,reports=make_scene(monkeypatch,side,second)
    raw=((.6,.25 if side=='left' else -.25,.5),tuple(Rotation.from_euler('xyz',[20.,30.,40.],degrees=True).as_quat()))
    actual=((.43,.12,.31),tuple(Rotation.from_euler('xyz',[23.,29.,80.],degrees=True).as_quat()))
    scene.grasp_workpiece_pose=raw;scene.grasp_flow='A1';scene.vision_label='无遮挡正面'
    scene.grasp_target=(side,45.);scene.position1_goal=(side,(.3,.1,.6),(0.,0.,0.,1.))
    scene.state='idle';scene.queue=None;scene.gripper_pending=None
    scene.arm_poses={side:pose(*actual)};scene.current_arm_pose=lambda s:scene.arm_poses.get(s)
    published=[];scene.workpiece_pose_pub=SimpleNamespace(publish=published.append)
    scene.publish_workpiece_pose=lambda p:VisionTargets.publish_workpiece_pose(scene,p)
    other='right' if side=='left' else 'left'
    if second:scene.workpiece_attachments[other]=(0.,((.1,.2,.3),(0.,0.,0.,1.)))
    previous=scene.workpiece_attachments.get(other)
    response=VisionTargets.attach_workpiece(scene,None,SimpleNamespace(success=False,message=''))
    assert response.success,response.message
    relative=scene.workpiece_attachments[side][1]
    assert transform(*relative)==pytest.approx(np.linalg.inv(transform(*actual))@transform(*raw))
    initial=published[0]
    assert transform(tuple(getattr(initial.pose.position,a) for a in 'xyz'),
                     tuple(getattr(initial.pose.orientation,a) for a in 'xyzw'))==pytest.approx(transform(*raw))
    record=scene.workpiece_grasp_records[side]
    assert record['mqtt_workpiece_pose']==raw and record['grasp_flange_pose']==actual
    assert transform(*record['tool_to_workpiece'])==pytest.approx(
        np.linalg.inv(transform(*record['grasp_tool_pose']))@transform(*raw))
    if second:assert scene.workpiece_attachments[other]==previous
    new=((.7,-.2,.8),tuple(Rotation.from_euler('xyz',[-35.,10.,120.],degrees=True).as_quat()))
    scene.tool_tip_offset_z_m=.8  # Saved flange relation must not use the global nominal depth again.
    VisionTargets.on_arm_pose(scene,side,pose(*new))
    output=published[-1]
    assert transform(tuple(getattr(output.pose.position,a) for a in 'xyz'),
                     tuple(getattr(output.pose.orientation,a) for a in 'xyzw'))==pytest.approx(
                         transform(*new)@np.linalg.inv(transform(*actual))@transform(*raw))


@pytest.mark.parametrize('bad',[None,((.6,.2,.5),(0.,0.,0.,0.))])
def test_invalid_or_missing_mqtt_cannot_create_attachment_or_retreat(monkeypatch,bad):
    VisionTargets,scene,sent,_=make_scene(monkeypatch,'left')
    scene.grasp_workpiece_pose=bad;scene.grasp_flow='A1';scene.vision_label='无遮挡正面'
    scene.grasp_target=('left',0.);scene.position1_goal=('left',(.6,.2,.5),(0.,0.,0.,1.))
    scene.state='idle';scene.queue=None
    before=scene.workpiece_attachments.copy()
    response=VisionTargets.attach_workpiece(scene,None,SimpleNamespace(success=False,message=''))
    assert not response.success and scene.attached_workpiece is None
    assert scene.workpiece_attachments==before and not sent


@pytest.mark.parametrize('receiver',['left','right'])
@pytest.mark.parametrize('back',[False,True])
def test_transfer_calibrates_depth_preserving_xy_and_orientation(monkeypatch,receiver,back):
    VisionTargets,scene,sent,_=make_scene(monkeypatch,receiver)
    source='right' if receiver=='left' else 'left'
    source_pose=((.4,.1,.5),tuple(Rotation.from_euler('xyz',[10.,30.,40.],degrees=True).as_quat()))
    receiver_pose=((.6,-.15,.3),tuple(Rotation.from_euler('xyz',[-20.,70.,100.],degrees=True).as_quat()))
    work=((.52,.2,.72),tuple(Rotation.from_euler('xyz',[40.,15.,60.],degrees=True).as_quat()))
    scene.attached_workpiece=(source,0.)
    scene.workpiece_faces={source:'back' if back else 'front',receiver:None}
    scene.workpiece_attachments={source:(0.,relative_pose(*source_pose,*work))}
    scene.current_arm_pose=lambda s:pose(*(source_pose if s==source else receiver_pose))
    published=[];scene.publish_workpiece_pose=published.append
    VisionTargets.capture_attachment(scene,receiver)
    wanted_q=quaternion_multiply(work[1],(1.,0.,0.,0.)) if back else work[1]
    relative=scene.workpiece_attachments[receiver][1]
    measured = np.linalg.inv(transform(*receiver_pose)) @ transform(work[0], wanted_q)
    expected = measured.copy()
    expected[2, 3] = scene.tool_tip_offset_z_m
    assert transform(*relative) == pytest.approx(expected)
    record = scene.workpiece_grasp_records[receiver]
    assert transform(*record['measured_flange_to_workpiece']) == pytest.approx(measured)
    assert transform(*record['flange_to_workpiece']) == pytest.approx(expected)
    calibrated = transform(*receiver_pose) @ expected
    assert transform(*record['calibrated_workpiece_pose']) == pytest.approx(calibrated)
    assert transform(*record['grasp_tool_pose']) @ transform(*record['tool_to_workpiece']) == pytest.approx(calibrated)
    # A full attachment supplies both target flange orientation and translation for placement.
    target_p=(.8,-.25,.45);target_q=Rotation.from_euler('xyz',[25.,-15.,80.],degrees=True).as_quat()
    inverse=tuple(-v for v in relative[1][:3])+(relative[1][3],)
    flange_q=quaternion_multiply(target_q,inverse)
    flange_p=flange_place_target(target_p,flange_q,.2,relative_offset=relative[0])
    assert transform(*compose_pose(flange_p,flange_q,relative))==pytest.approx(transform(target_p,target_q))

    # Exercise the actual placement state machine: rotate about current workpiece
    # origin, then approach the new workpiece target using the full saved offset.
    scene.place_actions=[('orientation',receiver)];scene.place_target=(target_p,target_q)
    VisionTargets.send_place_next(scene)
    oriented=sent[-1][1]
    def command_pose(message):
        return (tuple(getattr(message.pose.position,a) for a in 'xyz'),
                tuple(getattr(message.pose.orientation,a) for a in 'xyzw'))
    assert transform(*compose_pose(*command_pose(oriented),relative))==pytest.approx(transform(tuple(calibrated[:3, 3]),target_q))
    scene.place_actions=[('approach',receiver)];scene.place_step=None
    scene.current_arm_pose=lambda _:oriented
    VisionTargets.send_place_next(scene)
    approach=sent[-1][1]
    above=(target_p[0],target_p[1],target_p[2]+.05)
    assert transform(*compose_pose(*command_pose(approach),relative))==pytest.approx(transform(above,target_q))
