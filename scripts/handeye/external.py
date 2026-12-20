"""Checks specific to direct ROS 2 calibration with a fixed external camera."""
import math

import numpy as np

from geometry import angle, board_reference, fit, matrix, same_camera


def validate_setup(config, model):
    context, board = config['context'], config['board']
    mode = context['mode']
    if mode not in ('eye_in_hand', 'eye_to_hand'):
        raise ValueError('Unknown hand-eye mode')
    if not config['source_key']:
        raise ValueError('Identify the robot and camera setup with source_key')
    if (context['base_frame'], context['eef_frame']) != ('base_link', 'link6'):
        raise ValueError('The six-axis model requires base_link and link6')
    if board.get('kind', 'charuco') != 'charuco':
        raise ValueError('Automatic calibration requires a ChArUco board')
    if not 0 < board['marker_m'] < board['square_m'] or not math.isfinite(board['square_m']):
        raise ValueError('Invalid measured board dimensions')
    if mode == 'eye_in_hand':
        if ('/cameras/external/' in context['image_topic'] or
                context['sensor_frame'] == 'd435i_color_optical_frame'):
            raise ValueError('External D435i requires eye_to_hand')
        return
    if (context['image_topic'] != '/cameras/external/d435i/color/image_raw' or
            context['camera_info_topic'] != '/cameras/external/d435i/color/camera_info' or
            context['sensor_frame'] != 'd435i_color_optical_frame' or
            context['camera_body_frame'] != 'd435i_link' or
            context['joint_topic'] != '/robot_feedback/joint_states'):
        raise ValueError('Use the external D435i raw RGB, camera_info, frames and measured arm topic')
    # A site-specific restriction may only tighten URDF/firmware bounds.
    window = np.asarray(config['joint4_window_rad'], float)
    if (window.shape != (2,) or not np.isfinite(window).all() or
            not model.lower[3] <= window[0] < window[1] <= model.upper[3]):
        raise ValueError('Invalid joint4 calibration window')
    model.lower[3], model.upper[3] = window.tolist()
    reach = config['board_reach_m']
    diagonal = math.hypot(board['squares_x'], board['squares_y']) * board['square_m']
    if not math.isfinite(reach) or reach < diagonal / 2:
        raise ValueError('Check maximum distance from link6 to farthest board corner')


def arm_joints(capture):
    names = capture['joints']['names']
    positions = capture['joints']['positions']
    if len(names) != len(positions) or len(set(names)) != len(names):
        raise ValueError('Malformed joint feedback')
    q = [positions[names.index(f'joint{i}')] for i in range(1, 7)]
    if not np.isfinite(q).all():
        raise ValueError('Non-finite joint feedback')
    return q


def restrict_to_owner(model, status):
    # The owner has already applied a 0.01 rad inset. Do not add it twice.
    low, high = (np.asarray(status[k], float) for k in ('lower', 'upper'))
    if (low.shape != (6,) or high.shape != (6,) or not np.isfinite([low, high]).all() or
            np.any(low >= high)):
        raise ValueError('Invalid POS_VEL owner bounds')
    model.lower = np.maximum(model.lower, low - .01).tolist()
    model.upper = np.minimum(model.upper, high + .01).tolist()


def check_position(model, q):
    q = np.asarray(q, float)
    if (q.shape != (6,) or not np.isfinite(q).all() or
            np.any(q < np.array(model.lower) + .01) or np.any(q > np.array(model.upper) - .01)):
        raise RuntimeError('Arm outside inset calibration window; check position including joint4')


def check_capture(model, capture, status=None, requested=None):
    q = arm_joints(capture)
    check_position(model, q)
    fk, measured = model.fk(q), matrix(capture['robot'])
    if (np.linalg.norm(fk[:3, 3] - measured[:3, 3]) > .002 or
            angle(fk, measured) > math.radians(.5)):
        raise RuntimeError('Measured joints and image-time TF disagree')
    if status is not None:
        check_position(model, status['position'])
        if (status['mode'] != 0 or status['phase'] != 'hold' or status['enabled'] != 63 or
                np.max(np.abs(np.subtract(q, status['position']))) > .01):
            raise RuntimeError('Missing six-axis HOLD or ROS joint feedback disagrees with owner')
    if requested is not None and np.max(np.abs(np.subtract(q, requested))) > .03:
        raise RuntimeError('Arm drifted from the requested stopped pose')
    return q


def check_origin(saved, origin):
    # The origin is only an assertion. Never restore an arbitrary wrist posture
    # while a board is attached to the arm.
    if saved is None:
        return
    if saved.get('config') != origin['config']:
        raise ValueError('Saved external origin has a different configuration')
    previous, capture = saved['capture'], origin['capture']
    same_camera(previous, capture)
    if np.max(np.abs(np.subtract(arm_joints(previous), arm_joints(capture)))) > .01:
        raise ValueError('External calibration must start at the verified origin; no automatic move')
    check_rigid_board(saved, origin)


def check_rigid_board(origin, observation, eye=None):
    # Rotation magnitude is invariant under the unknown rigid frame changes.
    r0, r1 = (matrix(s['capture']['robot']) for s in (origin, observation))
    t0, t1 = (matrix(s['detection']['target']) for s in (origin, observation))
    arm, board = angle(r0, r1), angle(t0, t1)
    if abs(arm - board) > math.radians(4):
        raise RuntimeError('Board motion disagrees with link6; check rigid mounting and camera')
    if eye is None:
        reach = origin['config']['board_reach_m']
        bound = np.linalg.norm(r1[:3, 3] - r0[:3, 3]) + 2 * reach * math.sin(arm / 2)
        if np.linalg.norm(t1[:3, 3] - t0[:3, 3]) > bound + .02:
            raise RuntimeError('Unexpected board displacement; check camera and board')
        return
    mount = board_reference(r0, eye, t0, 'eye_to_hand')
    observed = board_reference(r1, eye, t1, 'eye_to_hand')
    if (angle(mount, observed) > math.radians(4) or
            np.linalg.norm(mount[:3, 3] - observed[:3, 3]) > .02):
        raise RuntimeError('Inconsistent external estimate or changed link6 board mount')


def planning_eye(samples, origin):
    """Fit from training data only and check that the current mount is consistent."""
    training = [s for s in samples if s['role'] == 'training']
    eye = fit(training, 'eye_to_hand')

    for sample in training:
        check_rigid_board(origin, sample, eye)
    return eye


class ExternalChecks:
    """Keep the last observed stop across the initial and full sampling stages."""

    def __init__(self, model, origin):
        self.model = model
        self.origin = origin
        self.last = origin['capture']

    def before_move(self, status, target):
        check_capture(self.model, self.last, status)
        check_position(self.model, target)

    def observed(self, capture, detection, status, requested, eye):
        check_capture(self.model, capture, status, requested)
        check_rigid_board(self.origin, dict(capture=capture, detection=detection), eye)
        self.last = capture
