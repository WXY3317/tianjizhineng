"""Load the MQTT position2 rectangle used for A1/A2 routing in body_base metres."""
import math
from pathlib import Path

import yaml


def load_workpiece_range(filename):
    with Path(filename).expanduser().open(encoding='utf-8') as stream:
        bounds = yaml.safe_load(stream)
    keys = {'x_min', 'x_max', 'y_min', 'y_max'}
    if not isinstance(bounds, dict) or set(bounds) != keys:
        raise ValueError('workpiece range must contain x_min, x_max, y_min, y_max')
    if any(isinstance(value, bool) or not isinstance(value, (int, float)) or
           not math.isfinite(value) for value in bounds.values()):
        raise ValueError('workpiece range values must be finite numbers in metres')
    if bounds['x_min'] > bounds['x_max'] or bounds['y_min'] > bounds['y_max']:
        raise ValueError('workpiece range minimum must not exceed maximum')
    return bounds


def position2_in_range(position, bounds):
    """Return None for malformed positions, leaving existing rejection to tick()."""
    try:
        x, y = float(position['x']), float(position['y'])
    except (KeyError, TypeError, ValueError):
        return None
    if not math.isfinite(x) or not math.isfinite(y):
        return None
    return (bounds['x_min'] <= x <= bounds['x_max'] and
            bounds['y_min'] <= y <= bounds['y_max'])


def outside_y_a1(position, orientation, bounds, tilt_deg, threshold_deg=45., *,
                 positive_y_heading_min_deg=2., positive_y_heading_max_deg=178.):
    """Raw position2 only Y outside; original +Z heading, inclusive degree limits."""
    from .geometry import rotate_vector
    if isinstance(threshold_deg, bool) or not math.isfinite(threshold_deg) or not 0. < threshold_deg <= 90.:
        raise ValueError('outside_grasp_tilt_threshold_deg must be in (0,90]')
    if bounds is None:
        return False
    x, y = position[:2]
    if not (bounds['x_min'] <= x <= bounds['x_max']) or tilt_deg > threshold_deg+1e-9:
        return False
    nx, ny, _ = rotate_vector(orientation, (0., 0., 1.))
    if math.hypot(nx, ny) < 1e-8:
        return False
    heading = math.degrees(math.atan2(ny, nx)) % 360.
    # Reflect the negative-Y heading across body_base X before comparing.
    if y < 0 and y < bounds['y_min']:
        heading = -heading
    elif not (y > 0 and y > bounds['y_max']):
        return False

    # Start just below the lower bound to include roundoff at the endpoint.
    tolerance = 1e-9
    offset = (heading - positive_y_heading_min_deg + tolerance) % 360.
    span = positive_y_heading_max_deg - positive_y_heading_min_deg
    return offset <= span + 2. * tolerance
