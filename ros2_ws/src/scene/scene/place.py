"""Validate placement targets and derive a wrist rotation for the trial workflow."""
import math

from .geometry import _parse_payload, parse_targets, quaternion_multiply, rotate_vector


def parse_place_target(payload):
    """Read one workpiece pose from the same position1/orientation shape as vision."""
    value = _parse_payload(payload)
    if 'position2' in value:
        raise ValueError('Place payload must contain only position1 and orientation')
    return parse_targets(payload)[0]


def car_position(slot, side):
    """Map a slot and holding arm to parking number 1 through 5 (a through e)."""
    if not 1 <= slot <= 8 or side not in ('left', 'right'):
        raise ValueError('Place slot must be 1..8 and arm left or right')
    return (slot - 1) % 4 + (2 if side == 'left' else 1)


def joint5_place_delta(initial_workpiece_q, target_workpiece_q):
    """Return local Z rotation when target differs from initial only about Z."""
    for label, q in (('initial', initial_workpiece_q), ('target', target_workpiece_q)):
        if (len(q) != 4 or any(not math.isfinite(v) for v in q) or
                abs(sum(v*v for v in q) - 1.) > 1e-3):
            raise ValueError(f'{label} workpiece orientation must be a unit quaternion')
    inverse = tuple(-v for v in initial_workpiece_q[:3]) + (initial_workpiece_q[3],)
    delta = quaternion_multiply(inverse, target_workpiece_q)
    if abs(delta[0]) > 1e-4 or abs(delta[1]) > 1e-4:
        raise ValueError('Placement orientation cannot be reached by joint 5 alone')
    return 2. * math.atan2(delta[2], delta[3])


def flange_place_target(workpiece_xyz, flange_orientation, tip_offset_m,
                        clearance_m=0., relative_offset=None):
    if (len(flange_orientation) != 4 or
            any(not math.isfinite(v) for v in flange_orientation) or
            abs(sum(v*v for v in flange_orientation) - 1.) > 1e-3 or
            not math.isfinite(tip_offset_m)):
        raise ValueError('Fresh unit flange orientation and finite tool offset required')
    tip = (workpiece_xyz[0], workpiece_xyz[1], workpiece_xyz[2] + clearance_m)
    local_offset = ((0., 0., tip_offset_m) if relative_offset is None
                    else relative_offset)
    if len(local_offset) != 3 or any(not math.isfinite(v) for v in local_offset):
        raise ValueError('Workpiece attachment offset must be finite')
    offset = rotate_vector(flange_orientation, local_offset)
    return tuple(a - b for a, b in zip(tip, offset))
