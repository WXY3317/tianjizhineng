"""Load the permitted MQTT position1 rectangle in body_base metres."""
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


def position1_in_range(position, bounds):
    """Return None for malformed positions, leaving existing rejection to tick()."""
    try:
        x, y = float(position['x']), float(position['y'])
    except (KeyError, TypeError, ValueError):
        return None
    if not math.isfinite(x) or not math.isfinite(y):
        return None
    return (bounds['x_min'] <= x <= bounds['x_max'] and
            bounds['y_min'] <= y <= bounds['y_max'])
