import math

import pytest

from scene.geometry import (flange_target_from_tip, joint5_restore_waypoints,
                            parse_targets, parse_vision_message, rotate_vector,
                            route_targets, tool_z_rotation_matrix, tool_z_rotations,
                            undo_tool_z_matrix, undo_tool_z_rotation,
                            workpiece_pose_from_flange)


SAMPLE = '''{
position1:{"x": 0.12, "y":-0.08, "z":0.39},
position2:{"x":0.0,"y":0.0,"z":0.0},
orientation:{"x":0.0,"y":0.0,"z":0.0,"w":1.0}
}'''


def test_pictured_payload_retains_two_distinct_targets():
    targets = parse_targets(SAMPLE)
    assert targets[0][0] == (.12, -.08, .39)
    assert targets[1][0] == (0., 0., 0.)
    assert [side for side, _ in route_targets(targets)] == ['right']


def test_targets_route_by_position1_y_and_keep_order():
    targets = parse_targets('''{"position1":{"x":0,"y":0.2,"z":0.3},
        "position2":{"x":0,"y":-0.1,"z":0.4},
        "orientation":{"x":0,"y":0,"z":0,"w":1}}''')
    assert [side for side, _ in route_targets(targets)] == ['left', 'left']
    assert route_targets([((.1, 0., .3), targets[0][1])])[0][0] == 'left'


def test_labeled_front_and_back_route_before_motion():
    back = '''{"label":"无遮挡背面","position1":{"x":0.12,"y":-0.08,"z":0.39},
        "position2":{"x":0.12,"y":-0.08,"z":0.35},
        "orientation":{"x":0,"y":0,"z":0,"w":1}}'''
    label, targets = parse_vision_message(back)
    assert [side for side, _ in route_targets(targets, label=label)] == ['right', 'right']
    front = back.replace('无遮挡背面', '无遮挡正面')
    label, targets = parse_vision_message(front)
    assert [side for side, _ in route_targets(targets, label=label)] == ['right', 'right']
    for y, side in ((.05, 'left'), (.049, 'left'), (0., 'left'),
                    (-.049, 'right'), (-.05, 'right')):
        assert route_targets([((.12, y, .39), targets[0][1])], label='无遮挡正面')[0][0] == side
        assert route_targets([((.12, y, .39), targets[0][1])], label='无遮挡背面')[0][0] == side
    with pytest.raises(ValueError, match='Unsupported grasp label'):
        route_targets(targets, label='无遮挡侧面')
    with pytest.raises(ValueError, match='label'):
        parse_vision_message(front.replace('"label":"无遮挡正面",', ''))


def test_tool_tip_target_is_shifted_along_rotated_local_z():
    q = (0., math.sqrt(.5), 0., math.sqrt(.5))  # Local +Z points along body +X.
    flange, orientation = flange_target_from_tip((1., 2., 3.), q, .20)
    assert flange == pytest.approx((.8, 2., 3.))
    assert orientation == pytest.approx(q)
    flange_negative, _ = flange_target_from_tip((1., 2., 3.), q, -.20)
    assert flange_negative == pytest.approx((1.2, 2., 3.))


def test_attached_workpiece_pose_reverses_selected_tool_z_rotation():
    requested = (0., 0., 0., 1.)
    tip = (.5, .2, .6)
    flange, _ = flange_target_from_tip(tip, requested, .2)
    selected = list(tool_z_rotations(requested))[1]
    assert selected[0] == 15.
    position, orientation = workpiece_pose_from_flange(flange, selected[1], .2, selected[0])
    assert position == pytest.approx(tip)
    assert orientation == pytest.approx(requested)
    moved_position, moved_orientation = workpiece_pose_from_flange(
        (.6, .2, .4), selected[1], .2, selected[0])
    assert moved_position == pytest.approx((.6, .2, .6))
    assert moved_orientation == pytest.approx(requested)
    tilted = (0., math.sqrt(.5), 0., math.sqrt(.5))
    tilted_position, tilted_orientation = workpiece_pose_from_flange(
        (.2, .3, .4), tilted, .2, 0.)
    assert tilted_position == pytest.approx((.4, .3, .4))
    assert tilted_orientation == pytest.approx(tilted)


def test_tool_z_candidates_keep_tip_position_and_try_small_angles_first():
    original = (.93310935, -.34575016, .09466474, .02832574)
    candidates = list(tool_z_rotations(original))
    assert [angle for angle, _ in candidates[:5]] == [0., 15., -15., 30., -30.]
    assert candidates[-1][0] == 180.
    assert len({round(angle, 6) for angle, _ in candidates}) == len(candidates)
    tip = (.6313, .17275, .29167)
    flange, _ = flange_target_from_tip(tip, original, .20)
    for _, q in candidates:
        assert rotate_vector(q, (0, 0, 1)) == pytest.approx(rotate_vector(original, (0, 0, 1)), abs=1e-7)
        candidate_flange, _ = flange_target_from_tip(tip, q, .20)
        assert candidate_flange == pytest.approx(flange, abs=1e-7)


def test_joint5_restore_is_split_and_checked_before_motion():
    waypoints = joint5_restore_waypoints(0., 127.18532124600992)
    assert len(waypoints) == 2
    assert waypoints[0] == pytest.approx(-math.radians(127.18532124600992) / 2)
    assert waypoints[-1] == pytest.approx(-math.radians(127.18532124600992))
    with pytest.raises(ValueError, match='limits'):
        joint5_restore_waypoints(-2., 127.18532124600992)


def test_undo_tool_z_rotation_uses_current_orientation():
    current_c = (0., 0., 1., 0.)
    returned = undo_tool_z_rotation(current_c, 90.)
    assert returned == pytest.approx((0., 0., math.sqrt(.5), math.sqrt(.5)))
    assert rotate_vector(returned, (0., 0., 1.)) == pytest.approx(
        rotate_vector(current_c, (0., 0., 1.)))
    assert undo_tool_z_matrix(current_c, tool_z_rotation_matrix(90.)) == pytest.approx(returned)
    with pytest.raises(ValueError, match='local Z'):
        undo_tool_z_matrix(current_c, ((1., 0., 0.), (0., 0., -1.), (0., 1., 0.)))


@pytest.mark.parametrize('payload', [
    '{position1:{"x":0,"y":0,"z":0},orientation:{"x":0,"y":0,"z":0,"w":0}}',
    '{position1:{"x":0,"y":0,"z":NaN},orientation:{"x":0,"y":0,"z":0,"w":1}}',
    '{position1:{"x":0,"y":0,"z":0},orientation:{"x":0,"y":0,"z":0,"w":1},extra:1}',
])
def test_invalid_vision_pose_is_rejected(payload):
    with pytest.raises(ValueError):
        parse_targets(payload)


@pytest.mark.parametrize('tilt',[46.,60.,80.,90.,120.])
@pytest.mark.parametrize('heading',[0.,75.,180.,280.])
def test_true_high_side_is_on_plane_at_radius_and_highest(tilt,heading):
    from scene.geometry import high_side_edge, rotate_vector, quaternion_multiply
    t=math.radians(tilt)/2.;h=math.radians(heading)/2.
    q=quaternion_multiply((0.,0.,math.sin(h),math.cos(h)),(math.sin(t),0.,0.,math.cos(t)))
    center=(.8,-.3,.4)
    point=high_side_edge(center,q)
    delta=[b-a for a,b in zip(center,point)]
    n=rotate_vector(q,(0.,0.,1.))
    assert sum(a*b for a,b in zip(n,delta))==pytest.approx(0.,abs=1e-12)
    assert math.sqrt(sum(v*v for v in delta))==pytest.approx(.081)
    assert point[2]==pytest.approx(.4+.081*abs(math.sin(math.radians(tilt))))
    # Reversing the face normal represents the same physical plane and edge.
    opposite=quaternion_multiply(q,(1.,0.,0.,0.))
    assert high_side_edge(center,opposite)==pytest.approx(point)


@pytest.mark.parametrize('diameter',[.1,.162,.2])
def test_true_high_side_respects_diameter(diameter):
    from scene.geometry import high_side_edge
    half=math.radians(60.)/2.
    p=high_side_edge((.8,-.3,.4),(math.sin(half),0.,0.,math.cos(half)),diameter)
    assert p==pytest.approx((.8,-.3+diameter/2.*.5,.4+diameter/2.*math.sqrt(.75)))


@pytest.mark.parametrize('center,q,diameter',[
    ((.8,-.3,float('nan')),(0.,0.,0.,1.),.162),
    ((.8,-.3,.4),(0.,0.,0.,0.),.162),
    ((.8,-.3,.4),(0.,0.,0.,1.),.162),
    ((.8,-.3,.4),(.5,0.,0.,math.sqrt(.75)),0.),
])
def test_true_high_side_rejects_invalid_or_flat_geometry(center,q,diameter):
    from scene.geometry import high_side_edge
    with pytest.raises(ValueError):high_side_edge(center,q,diameter)


@pytest.mark.parametrize('tilt',[46.,60.,80.,90.,120.])
@pytest.mark.parametrize('heading',[0.,75.,180.,280.])
def test_high_side_inset_is_horizontal_inward_and_keeps_true_edge_z(tilt,heading):
    from scene.geometry import high_side_edge,high_side_inset,rotate_vector,quaternion_multiply
    t=math.radians(tilt)/2.;h=math.radians(heading)/2.
    q=quaternion_multiply((0.,0.,math.sin(h),math.cos(h)),(math.sin(t),0.,0.,math.cos(t)))
    center=(.8,-.3,.4)
    edge=high_side_edge(center,q)
    target=high_side_inset(center,q)
    n=rotate_vector(q,(0.,0.,1.))
    if n[2]<0:n=tuple(-v for v in n)
    horizontal=math.hypot(n[0],n[1])
    assert target==pytest.approx((edge[0]+.01*n[0]/horizontal,edge[1]+.01*n[1]/horizontal,edge[2]))
    assert math.hypot(target[0]-edge[0],target[1]-edge[1])==pytest.approx(.01)
    assert target[2]==edge[2]


@pytest.mark.parametrize('inset',[0.,.005,.02])
def test_high_side_inset_configurable_distance(inset):
    from scene.geometry import high_side_edge,high_side_inset
    q=(.5,0.,0.,math.sqrt(.75));c=(.8,-.3,.4)
    edge=high_side_edge(c,q)
    assert high_side_inset(c,q,inset=inset)==pytest.approx((edge[0],edge[1]-inset,edge[2]))


@pytest.mark.parametrize('inset',[-.01,float('nan'),float('inf'),True])
def test_high_side_inset_rejects_invalid_distance(inset):
    from scene.geometry import high_side_inset
    with pytest.raises(ValueError):high_side_inset((.8,-.3,.4),(.5,0.,0.,math.sqrt(.75)),inset=inset)
