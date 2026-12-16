"""Action magnitudes exposed in the ROS parameter YAML files."""
import math

# Fallbacks for direct node startup; normal launch loads the YAML values.
ACTION_PARAMETERS = {
    'place_left_offset_x_m': (0., -1., 1.),
    'place_left_offset_y_m': (0., -1., 1.),
    'place_left_offset_z_m': (0., -1., 1.),
    'place_right_offset_x_m': (0., -1., 1.),
    'place_right_offset_y_m': (0., -1., 1.),
    'place_right_offset_z_m': (0., -1., 1.),

    'central_grasp_y_min_m': (-.05, -10., 10.),
    'central_grasp_y_max_m': (.05, -10., 10.),
    'central_grasp_left_heading_min_deg': (0., 0., 360.),
    'central_grasp_left_heading_max_deg': (180., 0., 360.),
    'central_grasp_right_heading_min_deg': (180., 0., 360.),
    'central_grasp_right_heading_max_deg': (360., 0., 360.),
    'outside_a1_positive_y_heading_min_deg': (2., -180., 180.),
    'outside_a1_positive_y_heading_max_deg': (178., 0., 360.),
    'a1_grasp_opening_m': (.027, 0., .05),
    'a1_body_j4_clearance_rad': (.25, 0., math.pi),
    'a1_occluded_retreat_lift_m': (.06, 0., 1.),
    'a1_descent_max_retries': (4, 0, 24),
    'a2_hover_height_m': (.1, 0., 1.),
    'a2_lift_height_m': (.1, 0., 1.),
    'a2_forward_distance_m': (.04, 0., 1.),
    'a2_lower_distance_m': (.08, 0., 1.),
    'a2_return_distance_m': (.06, 0., 1.),
    'a2_exit_lift_m': (.1, 0., 1.),
    'a2_reset_opening_m': (0., 0., .05),
    'a3_front_diameter_m': (.162, .001, 1.),
    'a3_body_j6_turn_rad': (.5, 0., math.pi),
    'a3_approach_height_m': (.03, 0., 1.),
    'a3_j7_target_rad': (0., -math.pi, math.pi),
    'a3_opening_m': (0., 0., .05),
    'a3_reset_opening_m': (0., 0., .05),
}


def validate_action_parameter(name, value):
    default, low, high = ACTION_PARAMETERS[name]
    if (isinstance(value, bool) or not isinstance(value, (int, float))
            or not math.isfinite(value) or not low <= value <= high
            or (isinstance(default, int) and not isinstance(value, int))):
        raise ValueError(f'{name} must be finite and within [{low}, {high}]'
                         + (' (integer)' if isinstance(default, int) else ''))
    return value


def declare_actions(node):
    for name, (default, _, _) in ACTION_PARAMETERS.items():
        node.declare_parameter(name, default)
        setattr(node, name, validate_action_parameter(name, node.get_parameter(name).value))

    for lower, upper in (('central_grasp_y_min_m', 'central_grasp_y_max_m'),
                         ('central_grasp_left_heading_min_deg', 'central_grasp_left_heading_max_deg'),
                         ('central_grasp_right_heading_min_deg', 'central_grasp_right_heading_max_deg')):
        if getattr(node, lower) >= getattr(node, upper):
            raise ValueError(f'{lower} must be less than {upper}')

    heading_span = (node.outside_a1_positive_y_heading_max_deg
                    - node.outside_a1_positive_y_heading_min_deg)
    if not 0. < heading_span < 360.:
        raise ValueError('Positive-Y outside A1 heading span must be greater than 0 and less than 360 degrees')
