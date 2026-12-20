"""ROS-independent calibration geometry; translations in metres, rotations in radians."""
import itertools
import math
import cv2
import numpy as np


def matrix(value):
    m = np.asarray(value, dtype=float).reshape(4, 4)
    if not np.isfinite(m).all() or not np.allclose(m[3], [0, 0, 0, 1]):
        raise ValueError('Invalid transform')
    if not np.allclose(m[:3, :3].T @ m[:3, :3], np.eye(3), atol=1e-5) or np.linalg.det(m[:3, :3]) < .999:
        raise ValueError('Invalid rotation')
    return m


def transform(r, t):
    m = np.eye(4); m[:3, :3] = r; m[:3, 3] = np.asarray(t).reshape(3)
    return m


def angle(a, b):
    return math.acos(float(np.clip((np.trace(a[:3, :3].T @ b[:3, :3])-1)/2, -1, 1)))


def margin(board, capture, target):
    w, h = board['squares_x']*board['square_m'], board['squares_y']*board['square_m']
    p = np.array([(w*u, v*h, 0) for u in np.linspace(0, 1, 21) for v in (0, 1)] +
                 [(v*w, h*u, 0) for u in np.linspace(0, 1, 21) for v in (0, 1)], float)
    if np.min((p @ target[:3, :3].T + target[:3, 3])[:, 2]) < .08:
        return -1.
    px = cv2.projectPoints(p, cv2.Rodrigues(target[:3, :3])[0], target[:3, 3],
                           np.array(capture['k'], float).reshape(3, 3),
                           np.array(capture['d'], float))[0].reshape(-1, 2)
    px /= [capture['width'], capture['height']]
    return float(min(px.min(), 1-px.max()))


def _charuco_corners(board, image, k, d):
    if not board.get('legacy_pattern', True):
        raise ValueError('Automatic calibration supports legacy ChArUco layout only')
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, board['dictionary']))
    nx, ny = board['squares_x'], board['squares_y']
    if hasattr(cv2.aruco, 'CharucoBoard_create'):  # Jetson / Ubuntu 22.04
        cb = cv2.aruco.CharucoBoard_create(nx, ny, board['square_m'], board['marker_m'], dictionary)
        corners, ids, _ = cv2.aruco.detectMarkers(image, dictionary)
        if ids is None:
            raise ValueError('No board markers')
        _, cc, ci = cv2.aruco.interpolateCornersCharuco(
            corners, ids, image, cb, cameraMatrix=k, distCoeffs=d)
        chessboard = cb.chessboardCorners
    else:
        cb = cv2.aruco.CharucoBoard((nx, ny), board['square_m'], board['marker_m'], dictionary)
        if hasattr(cb, 'setLegacyPattern'):
            cb.setLegacyPattern(True)
        elif ny % 2 == 0:
            raise ValueError('OpenCV lacks legacy ChArUco support for even row counts')
        params = cv2.aruco.CharucoParameters()
        params.cameraMatrix, params.distCoeffs = k, d
        cc, ci, _, ids = cv2.aruco.CharucoDetector(cb, params).detectBoard(image)
        if ids is None:
            raise ValueError('No board markers')
        chessboard = cb.getChessboardCorners()
        if ci is not None:
            # Preserve the OpenCV 4.5 bottom-left board frame and corner IDs.
            # setLegacyPattern restores the printed pattern only.
            row, col = np.divmod(ci, nx - 1)
            ci = (ny - 2 - row) * (nx - 1) + col
    if ci is None or len(ci) < 8:
        raise ValueError('Too few board corners')
    return cc, ci, chessboard[ci.flatten()]


def detect(board, capture, image):
    if capture['distortion_model'] not in ('plumb_bob', 'rational_polynomial', 'none'):
        raise ValueError('Unsupported camera distortion model')
    k, d = np.array(capture['k'], float).reshape(3, 3), np.array(capture['d'], float)
    cc, ci, points = _charuco_corners(board, image, k, d)
    ok, rv, tv = cv2.solvePnP(points, cc, k, d, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok or tv[2, 0] <= 0:
        raise ValueError('Board pose invalid')
    projected = cv2.projectPoints(points, rv, tv, k, d)[0]
    errors = np.linalg.norm(projected.reshape(-1, 2)-cc.reshape(-1, 2), axis=1)
    target = transform(cv2.Rodrigues(rv)[0], tv)
    result = dict(target=target.flatten().tolist(), corners=len(ci),
                  rms_px=float(np.sqrt(np.mean(errors**2))), max_px=float(errors.max()),
                  coverage=float(cv2.contourArea(cv2.convexHull(cc))/(image.shape[0]*image.shape[1])),
                  corner_ids=ci.flatten().tolist(), margin=margin(board, capture, target))
    annotated = image.copy()
    cv2.aruco.drawDetectedCornersCharuco(annotated, cc, ci)
    cv2.drawFrameAxes(annotated, k, d, rv, tv, board['square_m']*2)
    return result, annotated


def quality(board, d):
    if not all(math.isfinite(d[k]) for k in ('corners','coverage','margin','rms_px','max_px')):
        raise ValueError('Non-finite board quality')
    expected = (board['squares_x']-1)*(board['squares_y']-1)
    if d['corners'] < expected*.7 or d['coverage'] < .03 or d['margin'] < .025:
        raise ValueError('Board incomplete/occluded/too small/too close to image edge')
    if d['rms_px'] > .8 or d['max_px'] > 2.5:
        raise ValueError('Board reprojection error too high')


def _robot_transform(robot, mode):
    # The measured robot pose is always base <- link6. In the fixed-camera
    # setup it is the board that travels with link6, so swap the robot frames.
    if mode == 'eye_in_hand':
        return robot
    if mode == 'eye_to_hand':
        return np.linalg.inv(robot)
    raise ValueError(f'Unknown hand-eye mode: {mode}')


def board_reference(robot, eye, target, mode='eye_in_hand'):
    """Return the constant base <- board (wrist) or link6 <- board (external)."""
    return _robot_transform(robot, mode) @ eye @ target


def predict_target(robot, eye, reference, mode='eye_in_hand'):
    """Predict optical <- board for a candidate base <- link6 robot pose."""
    return np.linalg.inv(_robot_transform(robot, mode) @ eye) @ reference


def candidates(board, capture, detection, eye, mode='eye_in_hand'):
    origin = matrix(capture['robot'])
    reference = board_reference(origin, eye, matrix(detection['target']), mode)
    pool = []
    for axis in itertools.product((-1., 0., 1.), repeat=3):
        if not any(axis): continue
        for degrees in (10, 16, 22, 28):
            rv = np.array(axis)*math.radians(degrees)/np.linalg.norm(axis)
            pose = origin @ transform(cv2.Rodrigues(rv)[0], [0, 0, 0])
            m = margin(board, capture, predict_target(pose, eye, reference, mode))
            if m >= .05: pool.append(dict(robot=pose.flatten().tolist(), margin=m))
    chosen = [origin]; ordered = []
    while pool:
        scored = [(min(angle(matrix(c['robot']), p) for p in chosen)+.15*c['margin'], i)
                  for i, c in enumerate(pool)]
        _, i = max(scored); c = pool.pop(i); pose = matrix(c['robot'])
        if min(angle(pose, p) for p in chosen) < math.radians(5.5): continue
        chosen.append(pose); ordered.append(c)
    if len(ordered) < 30:
        raise ValueError(f'Only {len(ordered)} diverse whole-board candidates; need at least 30')
    return ordered


def fit(samples, mode='eye_in_hand'):
    """Fit link6 <- optical (wrist) or base <- optical (external)."""
    if len(samples) < 8: raise ValueError('At least eight training poses required')
    a = [_robot_transform(matrix(s['capture']['robot']), mode) for s in samples]
    b = [matrix(s['detection']['target']) for s in samples]
    # Reject nearly single-axis excitation before trusting the solver.
    rv = np.array([cv2.Rodrigues(a[0][:3, :3].T @ p[:3, :3])[0].ravel() for p in a[1:]])
    singular = np.linalg.svd(rv, compute_uv=False)
    if singular[1] < .1: raise ValueError('Insufficient rotation-axis diversity')
    r, t = cv2.calibrateHandEye([p[:3, :3] for p in a], [p[:3, 3] for p in a],
                              [p[:3, :3] for p in b], [p[:3, 3] for p in b], method=cv2.CALIB_HAND_EYE_PARK)
    return matrix(transform(r, t))


def _references(samples, eye, mode):
    return [board_reference(matrix(s['capture']['robot']), eye, matrix(s['detection']['target']), mode)
            for s in samples]


def evaluate(samples, eye, reference, mode='eye_in_hand'):
    poses = _references(samples, eye, mode)
    translation = [float(np.linalg.norm(p[:3, 3]-reference[:3, 3])) for p in poses]
    rotation = [math.degrees(angle(p, reference)) for p in poses]
    return dict(translation_max_m=max(translation), rotation_max_deg=max(rotation),
                translation_rms_m=float(np.sqrt(np.mean(np.square(translation)))),
                rotation_rms_deg=float(np.sqrt(np.mean(np.square(rotation)))),
                translation_m=translation, rotation_deg=rotation)


def solve(samples, mode='eye_in_hand'):
    training = [s for s in samples if s['role'] == 'training']
    validation = [s for s in samples if s['role'] == 'validation']
    if len(validation) < 3: raise ValueError('Independent validation missing')
    eye = fit(training, mode)
    poses = _references(training, eye, mode)
    u, _, vt = np.linalg.svd(sum(p[:3, :3] for p in poses))
    rotation = u @ np.diag([1, 1, np.linalg.det(u @ vt)]) @ vt
    reference = transform(rotation, np.mean([p[:3, 3] for p in poses], axis=0))
    result = dict(mode=mode, transform=eye.flatten().tolist(), reference=reference.flatten().tolist(),
                  training=evaluate(training, eye, reference, mode),
                  validation=evaluate(validation, eye, reference, mode))
    result['validated'] = all(result[k]['translation_max_m'] <= .005 and result[k]['rotation_max_deg'] <= 2 for k in ('training', 'validation'))
    return result


def validate_path(points, current, lower, upper, speed=.2):
    q = np.asarray([p['positions'] for p in points], float)
    ts = np.asarray([p['time'] for p in points], float)
    if q.ndim != 2 or q.shape[1] != 6 or len(q) < 2 or not np.isfinite(q).all() or not np.isfinite(ts).all():
        raise ValueError('Malformed six-axis trajectory')
    if ts[0] != 0 or np.any(np.diff(ts) <= 0) or ts[-1] > 180:
        raise ValueError('Invalid trajectory timing')
    if np.max(np.abs(q[0]-current)) > .02:
        raise ValueError('Trajectory start does not match measured position')
    if np.any(q < np.asarray(lower)-1e-7) or np.any(q > np.asarray(upper)+1e-7):
        raise ValueError('Trajectory outside joint limits')
    if np.max(np.abs(np.diff(q, axis=0))/np.diff(ts)[:, None]) > speed+1e-6:
        raise ValueError('Trajectory exceeds velocity cap')
    return q, ts


class ArmModel:
    def __init__(self, urdf):
        import xml.etree.ElementTree as ET
        root = ET.parse(urdf).getroot()
        self.origins=[]; self.axes=[]; self.lower=[]; self.upper=[]
        for i in range(1, 7):
            joint=root.find(f"joint[@name='joint{i}']")
            if joint is None or joint.find('parent').get('link') != ('base_link' if i == 1 else f'link{i-1}') or joint.find('child').get('link') != f'link{i}':
                raise ValueError('Unsupported six-axis kinematic chain')
            origin=joint.find('origin'); xyz=list(map(float, origin.get('xyz').split()))
            roll,pitch,yaw=map(float, origin.get('rpy').split())
            rx=cv2.Rodrigues(np.array([roll,0,0.]))[0]
            ry=cv2.Rodrigues(np.array([0,pitch,0.]))[0]
            rz=cv2.Rodrigues(np.array([0,0,yaw]))[0]
            self.origins.append(transform(rz@ry@rx, xyz))
            self.axes.append(np.array(list(map(float,joint.find('axis').get('xyz').split()))))
            self.lower.append(float(joint.find('limit').get('lower')))
            self.upper.append(float(joint.find('limit').get('upper')))

    def fk(self, q):
        result=np.eye(4)
        for origin, axis, value in zip(self.origins,self.axes,q):
            result=result@origin@transform(cv2.Rodrigues(axis*value)[0],[0,0,0])
        return result


def _visible_radius(board, capture, target):
    """Estimate free space around the observed board in camera coordinates."""
    # Without an external extrinsic we know the maximum displacement, not its
    # direction. Project all eight corners of the displacement box including
    # distortion. As with a known mount, visibility is rechecked after capture.
    low, high = 0., .20
    offsets = np.array(list(itertools.product((-1., 1.), repeat=3)))
    for _ in range(12):
        distance = (low + high) / 2
        if all(margin(board, capture, transform(np.eye(3), xyz) @ target) >= .05
               for xyz in offsets * distance):
            low = distance
        else:
            high = distance
    return low


def joint_candidates(model, start, board, capture, detection, eye, mode='eye_in_hand',
                     *, board_reach_m=None):
    origin = model.fk(start)
    measured = matrix(capture['robot'])
    if (np.linalg.norm(origin[:3, 3] - measured[:3, 3]) > .002 or
            angle(origin, measured) > math.radians(.5)):
        raise ValueError('URDF forward kinematics does not match acquisition-time TF')
    target = matrix(detection['target'])
    bootstrap = eye is None
    if bootstrap:
        if mode != 'eye_to_hand' or board_reach_m is None:
            raise ValueError('Only a fixed camera with a measured board reach can start without a seed')
        diagonal = math.hypot(board['squares_x'], board['squares_y']) * board['square_m']
        if not math.isfinite(board_reach_m) or board_reach_m < diagonal / 2:
            raise ValueError('Invalid bound on distance from link6 to farthest board corner')
        budget = _visible_radius(board, capture, target)
    else:
        reference = board_reference(measured, eye, target, mode)

    rng = np.random.default_rng(104)
    pool = []
    bounds = [.04, .04, .04, .16, .16, .16] if bootstrap else [.12, .12, .12, .35, .35, .35]
    for _ in range(3000):
        q = np.array(start) + rng.uniform(-1, 1, 6) * bounds
        if np.any(q < np.array(model.lower) + .01) or np.any(q > np.array(model.upper) - .01):
            continue
        pose = model.fk(q)
        shift = np.linalg.norm(pose[:3, 3] - origin[:3, 3])
        theta = angle(pose, origin)
        if bootstrap:
            # For any point rigidly mounted within radius r of link6,
            # displacement is bounded by |dt| + 2 r sin(theta/2).
            bound = float(shift + 2 * board_reach_m * math.sin(theta / 2))
            if shift <= .020 and theta <= math.radians(12) and bound <= budget:
                pool.append(dict(joints=q.tolist(), robot=pose.flatten().tolist(),
                                 displacement_bound_m=bound, view_budget_m=budget))
        elif shift <= .045 and theta <= math.radians(30):
            m = margin(board, capture, predict_target(pose, eye, reference, mode))
            if m >= .05:
                pool.append(dict(joints=q.tolist(), robot=pose.flatten().tolist(), margin=m))

    required = 10 if bootstrap else 30
    if len(pool) < required:
        raise ValueError('Insufficient whole-board candidates. Check start, reach and image margins')
    rotations = np.array([matrix(c['robot'])[:3, :3] for c in pool])

    def distances(rotation):
        return np.arccos(np.clip((np.einsum('nij,ij->n', rotations, rotation) - 1) / 2, -1, 1))

    minimum = distances(origin[:3, :3])
    margins = np.array([c.get('margin', 0.) for c in pool])
    ordered = []
    while len(ordered) < 80:
        scores = np.where(minimum >= math.radians(6), minimum + .1 * margins, -1)
        index = int(np.argmax(scores))
        if scores[index] < 0:
            break
        ordered.append(pool[index])
        minimum = np.minimum(minimum, distances(rotations[index]))
    if len(ordered) < required:
        raise ValueError(f'Only {len(ordered)} visible diverse joint poses; need {required}')
    return ordered


def joint_path(current, target, speed=.1):
    q0=np.asarray(current,float); q1=np.asarray(target,float)
    duration=max(2., float(np.max(np.abs(q1-q0)))*1.875/speed)
    # Smooth quintic stop-to-stop joint interpolation; dense 50 ms waypoints.
    times=np.linspace(0,duration,max(3,math.ceil(duration/.05)+1))
    u=times/duration; blend=10*u**3-15*u**4+6*u**5
    return [dict(time=float(t),positions=(q0+b*(q1-q0)).tolist()) for t,b in zip(times,blend)]


def same_camera(old, current):
    for key in ('width','height','sensor_frame','distortion_model'):
        if old[key]!=current[key]: raise ValueError('Camera changed: '+key)
    for key in ('k','d','body_to_sensor'):
        a,b=np.array(old[key],float),np.array(current[key],float)
        if a.shape!=b.shape or not np.isfinite(a).all() or not np.isfinite(b).all() or not np.allclose(a,b,rtol=0,atol=1e-9):
            raise ValueError('Camera changed: '+key)
