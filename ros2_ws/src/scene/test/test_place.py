import json
import math

import pytest

from scene.place import parse_place_target, car_position, joint5_place_delta, flange_place_target


def test_place_payload_uses_position1_and_orientation():
    payload = json.dumps({'position1': {'x': .4, 'y': .2, 'z': .6},
                          'orientation': {'x': 0., 'y': 1., 'z': 0., 'w': 0.}})
    assert parse_place_target(payload) == ((.4, .2, .6), (0., 1., 0., 0.))
    for bad in ({'position1': {'x': .4, 'y': .2, 'z': .6}},
                {'position1': {'x': .4, 'y': .2, 'z': float('nan')},
                 'orientation': {'x': 0., 'y': 1., 'z': 0., 'w': 0.}}):
        with pytest.raises(ValueError):
            parse_place_target(json.dumps(bad))


def test_slot_to_car_position_for_both_rows():
    assert [car_position(slot, 'left') for slot in range(1, 9)] == [2, 3, 4, 5, 2, 3, 4, 5]
    assert [car_position(slot, 'right') for slot in range(1, 9)] == [1, 2, 3, 4, 1, 2, 3, 4]


def test_place_joint5_rotation_and_clearance():
    initial = (0., 1., 0., 0.)
    target = (-0.5787284443122416, 0.8151263480866908, 0., 0.)
    delta = joint5_place_delta(initial, target)
    assert delta == pytest.approx(-1.234, abs=.01)
    assert flange_place_target((.5, .2, .6), (0., 0., 0., 1.), .2, .05) == pytest.approx((.5, .2, .45))
    assert flange_place_target((.5, .2, .6), (0., 0., 0., 1.), .2) == pytest.approx((.5, .2, .4))
    assert flange_place_target((.5, .2, .6), (0., 0., 0., 1.), .2,
                               relative_offset=(.1, 0., .3)) == pytest.approx((.4, .2, .3))
    with pytest.raises(ValueError):
        joint5_place_delta(initial, (0., 0., math.sqrt(.5), math.sqrt(.5)))
