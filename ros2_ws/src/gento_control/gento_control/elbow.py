"""Pilot CCS joint-4 center, using controller dimensions and SDK frame conventions."""
import math


def multiply(a, b):
    return [[sum(a[i][k]*b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def identity():
    return [[float(i == j) for j in range(4)] for i in range(4)]


def chain(joints, dimensions):
    if len(joints) != 7 or len(dimensions) != 5:
        raise ValueError('Invalid elbow geometry input')
    if not all(math.isfinite(v) for v in list(joints)+list(dimensions)):
        raise ValueError('Non-finite elbow geometry')
    l1, l2, l3, d, flange = dimensions
    rxp = [[1,0,0],[0,0,-1],[0,1,0]]
    rxn = [[1,0,0],[0,0,1],[0,-1,0]]
    transforms = [(None,(0,0,l1)),(rxp,(0,0,0)),(rxn,(0,0,0)),
                  (rxp,(d,0,l2)),(rxn,(-d,l3,0)),(rxp,(0,0,0)),
                  ([[0,0,1],[1,0,0],[0,1,0]],(0,0,0))]
    t = identity()
    for i, ((rotation, xyz), angle) in enumerate(zip(transforms, joints)):
        a = identity()
        if rotation is not None:
            for row in range(3): a[row][:3] = rotation[row]
        for row in range(3): a[row][3] = xyz[row]
        z = identity(); c = math.cos(math.radians(angle)); s = math.sin(math.radians(angle))
        z[0][:2] = [c,-s]; z[1][:2] = [s,c]
        t = multiply(multiply(t,a),z)
        if i == 3: elbow = [row[:] for row in t]
    f = [[0,0,1,flange],[0,-1,0,0],[1,0,0,0],[0,0,0,1]]
    return multiply(t,f), elbow


def center(joints, model):
    _, elbow = chain(joints, model['dimensions'])
    t = multiply(model['base'], elbow)
    return [t[i][3]*model['scale'] for i in range(3)]


def limit_y(arm, position2_y_m):
    if type(arm) is not int or arm not in (0, 1):
        raise ValueError('Invalid elbow arm')
    if isinstance(position2_y_m, bool) or not isinstance(position2_y_m, (int, float)) or not math.isfinite(position2_y_m):
        raise ValueError('Elbow constraint requires finite MQTT position2.y')
    return position2_y_m + (-.03 if arm == 0 else .03)


def constraint_reference(position2_y_m, constraint):
    if constraint is None:
        return position2_y_m
    if not isinstance(constraint, dict) or set(constraint) != {'mode', 'high_side_y_m'} or constraint['mode'] != 'a3_high_side':
        raise ValueError('Invalid Y constraint profile')
    y = constraint['high_side_y_m']
    limit_y(0, y)
    return y


def allowed(joints, model, arm, position2_y_m, constraint=None):
    y = center(joints, model)[1]
    bound = limit_y(arm, constraint_reference(position2_y_m, constraint))
    if constraint is not None:
        return y < bound if arm == 0 else y > bound
    return y <= bound+1e-9 if arm == 0 else y >= bound-1e-9


def validate_tool_offset(offset_m):
    if isinstance(offset_m, bool) or not isinstance(offset_m, (int, float)) or not math.isfinite(offset_m) or not -1. <= offset_m <= 1.:
        raise ValueError('Tool-tip constraint requires finite tool_tip_offset_z_m within [-1,1] m')


def tool_tip(joints, model, offset_m):
    validate_tool_offset(offset_m)
    flange, _ = chain(joints, model['dimensions'])
    body_flange = multiply(model['base'], flange)
    return [body_flange[i][3]*model['scale'] + body_flange[i][2]*offset_m for i in range(3)]


def geometry_points(joints, model, offset_m):
    """Compute elbow and tool tip together using one forward-kinematics chain."""
    validate_tool_offset(offset_m)
    flange, elbow = chain(joints, model['dimensions'])
    body_elbow = multiply(model['base'], elbow)
    body_flange = multiply(model['base'], flange)
    return ([body_elbow[i][3]*model['scale'] for i in range(3)],
            [body_flange[i][3]*model['scale'] + body_flange[i][2]*offset_m for i in range(3)])


def tip_limit_y(arm, position2_y_m, constraint=None):
    limit_y(arm, position2_y_m)  # Validate side and original MQTT coordinate.
    reference = constraint_reference(position2_y_m, constraint)
    margin = .02 if constraint is not None else 0.  # A1 stops at raw position2.y; A2 keeps high-side clearance.
    return reference + (margin if arm == 0 else -margin)


def tip_allowed(joints, model, arm, position2_y_m, offset_m, constraint=None):
    bound = tip_limit_y(arm, position2_y_m, constraint)
    y = tool_tip(joints, model, offset_m)[1]
    return y <= bound+1e-9 if arm == 0 else y >= bound-1e-9


def check_path(path, model, arm, position2_y_m, tool_tip_offset_z_m, constraint=None,
               samples=None, checkpoint=lambda: None):
    bound = limit_y(arm, constraint_reference(position2_y_m, constraint))
    tip_bound = tip_limit_y(arm, position2_y_m, constraint)
    validate_tool_offset(tool_tip_offset_z_m)
    elbow_operator = ("<" if arm == 0 else ">") if constraint is not None else ("<=" if arm == 0 else ">=")
    ys = []
    tip_ys = []
    last_elbow = last_tip = None
    for i, q in enumerate(path):
        if i % 32 == 0:
            checkpoint()
        elbow_point, tip_point = geometry_points(q, model, tool_tip_offset_z_m)
        ey, ty = elbow_point[1], tip_point[1]
        ys.append(ey)
        elbow_ok = ((ey < bound if arm == 0 else ey > bound) if constraint is not None
                    else (ey <= bound+1e-9 if arm == 0 else ey >= bound-1e-9))
        if not elbow_ok:
            raise ValueError(f'arm{arm} elbow Y constraint failed at point {i}: '
                             f'Y={ey:.6f} m; requires Y{elbow_operator}{bound:.6f} m')
        tip_ys.append(ty)
        if not (ty <= tip_bound+1e-9 if arm == 0 else ty >= tip_bound-1e-9):
            raise ValueError(f'arm{arm} tool-tip Y constraint failed at point {i}: '
                             f'Y={ty:.6f} m; '
                             + f'requires Y{"<=" if arm == 0 else ">="}{tip_bound:.6f} m')
        if samples is not None:
            samples.append((elbow_point, tip_point))
        last_elbow, last_tip = elbow_point, tip_point

    return {'constraint_profile': constraint, 'arm': arm, 'position2_y_m': position2_y_m, 'limit_y_m': bound,
            'min_y_m': min(ys) if ys else None, 'max_y_m': max(ys) if ys else None,
            'endpoint_m': last_elbow,
            'tool_tip': {'limit_y_m': tip_bound, 'offset_z_m': tool_tip_offset_z_m,
                         'min_y_m': min(tip_ys) if tip_ys else None,
                         'max_y_m': max(tip_ys) if tip_ys else None,
                         'endpoint_m': last_tip}}
