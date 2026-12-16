"""Automatic navigation/grasp/place transitions, with no robot commands."""
import json
import threading
from types import SimpleNamespace
from unittest.mock import Mock
import pytest
from test_dry_run import import_scene_node, FakeCarNavigation


@pytest.mark.parametrize('active', [True, False])
def test_finish_grasp_without_navigation(monkeypatch, active):
    cls = import_scene_node(monkeypatch)
    place = Mock()
    monkeypatch.setattr(cls, 'start_place', place)
    scene = SimpleNamespace(auto_cycle_active=active, front_grasp_arms=['left','right'], report=Mock())
    cls.finish_post_grasp(scene)
    assert scene.state == 'idle'
    assert place.call_count == int(active)


@pytest.mark.parametrize('active,slot,expected',[(True,3,True),(False,3,False),(True,9,False)])
def test_place_final_home_completion_returns_to_s6_only_when_enabled(monkeypatch,active,slot,expected):
    cls=import_scene_node(monkeypatch)
    start=Mock()
    monkeypatch.setattr(cls,'handle_start',start)
    scene=SimpleNamespace(place_actions=[],place_mode='final',place_step=('dual_home','home'),
                          place_active=True,state='next',auto_cycle_active=active,
                          place_slot=slot,report=Mock())
    cls.send_place_next(scene)
    assert scene.state=='idle' and not scene.place_active
    if expected:
        assert start.call_args.args[1].data=='start'
    else:
        start.assert_not_called()
    if slot>8:assert not scene.auto_cycle_active


@pytest.mark.parametrize('held',[False,True])
@pytest.mark.parametrize('active',[False,True])
def test_all_no_held_returns_for_confirmation_empty_ends(monkeypatch,held,active):
    cls=import_scene_node(monkeypatch)
    end=Mock()
    monkeypatch.setattr(cls,'handle_start',end)
    scene=SimpleNamespace(state='awaiting_second_target' if held else 'idle',
        queue_lock=threading.Lock(),queue=json.dumps(dict.fromkeys(
            ('label','position1','position2','orientation'),'no')).encode(),
        auto_cycle_active=active,grasp_photo_ready=True,restore_mode=False,preset_name=None,
        dry_run=False,control_state='completed',attached_workpiece=('left',0.) if held else None,
        workpiece_faces={'left':'front' if held else None,'right':None},report=Mock(),
        arm_positions={('body_home','body_joints'):[0.]*6,('home','left'):[0.]*7,('home','right'):[0.]*7})
    cls.tick(scene)
    assert scene.auto_cycle_active is held and not scene.grasp_photo_ready
    if held:
        assert scene.state=='next' and scene.post_grasp_targets
        end.assert_not_called()
        # Once the placement and final home finish, the same flow requests S6.
        scene.place_actions=[]
        scene.place_mode='final'
        scene.place_slot=2
        cls.send_place_next(scene)
        assert end.call_args.args[1].data=='start'
        # At the next empty-handed photo, all-no ends instead of returning again.
        scene.state='idle'
        scene.queue=json.dumps(dict.fromkeys(
            ('label','position1','position2','orientation'),'no')).encode()
        scene.grasp_photo_ready=True
        scene.attached_workpiece=None
        scene.workpiece_faces={'left':None,'right':None}
        cls.tick(scene)
        assert not scene.auto_cycle_active
        assert end.call_args.args[1].data=='end'
    else:
        assert end.call_args.args[1].data=='end'


@pytest.mark.parametrize('command', ['start', 'grasp'])
def test_direct_grasp_entry(monkeypatch, command):
    cls = import_scene_node(monkeypatch)
    scene = SimpleNamespace(state='idle', start_sequence_stage=None, preset_name=None,
        gripper_publishers={side: SimpleNamespace(get_subscription_count=lambda: 1)
                            for side in ('left','right')},
        report=Mock(), send_parallel_grippers=Mock())
    cls.on_start(scene, SimpleNamespace(data=command))
    scene.send_parallel_grippers.assert_called_once_with('start')
    assert scene.auto_cycle_active == (command == 'start')
