import sys
import os
from pathlib import Path
import unittest
import cv2
import numpy as np
sys.path.insert(0,str(Path(__file__).parent))
from geometry import (ArmModel, angle, board_reference, detect, fit, joint_candidates,
                      joint_path, margin, matrix, predict_target, quality,
                      same_camera, solve, transform, validate_path)


class GeometryTests(unittest.TestCase):
    def test_smooth_path_limits_and_start_guard(self):
        q=[0,-1,-1,0,0,0]; target=[.3,-1.2,-.8,.2,-.3,.5]
        points=joint_path(q,target)
        positions,times=validate_path(points,q,[-2]*6,[2]*6,.1)
        np.testing.assert_allclose(positions[-1],target)
        self.assertLess(np.max(np.abs(positions[1]-positions[0]))/times[1],.001)
        for broken in ([dict(time=0,positions=q),dict(time=0,positions=target)],
                       [dict(time=0,positions=q),dict(time=.01,positions=target)],
                       [dict(time=0,positions=[float('nan')]*6),dict(time=2,positions=target)]):
            with self.assertRaises(ValueError): validate_path(broken,q,[-2]*6,[2]*6)
        with self.assertRaises(ValueError): validate_path(points,[1]*6,[-2]*6,[2]*6)
        with self.assertRaises(ValueError): validate_path(points,q,[-.1]*6,[.1]*6)

    def test_exact_handeye_and_holdout(self):
        rng=np.random.default_rng(9)
        eye=transform(cv2.Rodrigues(np.array([.3,-.1,.2]))[0],[.04,-.02,.08])
        board=transform(np.eye(3),[.4,.1,.3]);samples=[]
        for i in range(30):
            robot=transform(cv2.Rodrigues(rng.uniform(-.7,.7,3))[0],rng.uniform(-.2,.2,3))
            target=np.linalg.inv(robot@eye)@board
            samples.append(dict(role='validation' if (i+1)%5==0 else 'training',capture={'robot':robot.flatten().tolist()},detection={'target':target.flatten().tolist()}))
        result=solve(samples);self.assertTrue(result['validated'])
        self.assertEqual(result['mode'], 'eye_in_hand')
        np.testing.assert_allclose(matrix(result['transform']),eye,atol=1e-8)
        samples[-1]['detection']['target'][3]+=.03
        self.assertFalse(solve(samples)['validated'])

    def test_fixed_camera_and_moving_board_with_independent_holdout(self):
        rng = np.random.default_rng(146)
        eye = transform(cv2.Rodrigues(np.array([.3, -.5, .4]))[0], [.45, -.21, .57])
        mount = transform(cv2.Rodrigues(np.array([.45, .2, -.25]))[0], [.05, .02, .1])
        samples = []
        for i in range(30):
            robot = transform(cv2.Rodrigues(rng.uniform(-.7, .7, 3))[0], rng.uniform(-.2, .2, 3))
            target = np.linalg.inv(eye) @ robot @ mount
            samples.append(dict(role='validation' if (i+1) % 5 == 0 else 'training',
                                capture={'robot': robot.ravel().tolist()},
                                detection={'target': target.ravel().tolist()}))
        result = solve(samples, 'eye_to_hand')
        self.assertTrue(result['validated'])
        self.assertEqual(result['mode'], 'eye_to_hand')
        np.testing.assert_allclose(matrix(result['transform']), eye, atol=1e-8)
        np.testing.assert_allclose(matrix(result['reference']), mount, atol=1e-8)
        # A corrupted holdout must not leak into the fit or the board reference.
        samples[-1]['detection']['target'][3] += .03
        changed = solve(samples, 'eye_to_hand')
        self.assertFalse(changed['validated'])
        self.assertAlmostEqual(changed['validation']['translation_max_m'], .03)
        np.testing.assert_allclose(changed['transform'], result['transform'])
        np.testing.assert_allclose(changed['reference'], result['reference'])
        with self.assertRaisesRegex(ValueError, 'mode'):
            solve(samples, 'unknown')

    def external_scene(self):
        root = Path(os.environ.get('HANDEYE_WORKSPACE', Path(__file__).resolve().parents[2]))
        model = ArmModel(root/'src/rebotarm_gazebo/urdf/rebotarm.urdf')
        start = [0., -1., -1., .2, .3, -.2]
        robot = model.fk(start)
        board = dict(squares_x=12, squares_y=9, square_m=.015)
        capture = dict(width=640, height=480, k=[515, 0, 320, 0, 515, 240, 0, 0, 1],
                       d=[0]*5, robot=robot.ravel().tolist())
        mount = transform(cv2.Rodrigues(np.array([-.4, .1, .2]))[0], [-.07, -.06, .1])
        target = transform(np.diag([1., -1., -1.]), [-.09, .0675, .40])
        eye = robot @ mount @ np.linalg.inv(target)
        detection = dict(target=target.ravel().tolist())
        return (model, start, board, capture, detection), eye, mount

    def test_external_visibility_follows_gripper_not_camera(self):
        args, eye, mount = self.external_scene()
        model, start, board, capture, detection = args
        robot, target = matrix(capture['robot']), matrix(detection['target'])
        mode = 'eye_to_hand'
        np.testing.assert_allclose(board_reference(robot, eye, target, mode), mount, atol=1e-9)
        goals = joint_candidates(model, start, board, capture, detection, eye, mode)
        self.assertGreaterEqual(len(goals), 30)
        for goal in goals:
            candidate = model.fk(goal['joints'])
            projected = np.linalg.inv(eye) @ candidate @ mount
            np.testing.assert_allclose(predict_target(candidate, eye, mount, mode), projected, atol=1e-9)
            self.assertAlmostEqual(goal['margin'], margin(board, capture, projected))
            self.assertGreaterEqual(goal['margin'], .05)
        with self.assertRaisesRegex(ValueError, 'mode'):
            predict_target(robot, eye, mount, 'unknown')

    def test_seedless_visibility_uses_measured_board_reach(self):
        args, eye, mount = self.external_scene()
        model, start, board, capture, _ = args
        robot = model.fk(start)
        for reach in (None, float('nan'), .10):
            with self.assertRaises(ValueError):
                joint_candidates(*args, None, 'eye_to_hand', board_reach_m=reach)
        with self.assertRaises(ValueError):
            joint_candidates(*args, None, 'eye_in_hand', board_reach_m=.3)
        goals = joint_candidates(*args, None, 'eye_to_hand', board_reach_m=.3)
        self.assertGreaterEqual(len(goals), 10)
        samples = []
        for goal in goals:
            pose = model.fk(goal['joints'])
            shift = np.linalg.norm(pose[:3, 3] - robot[:3, 3])
            rotation = angle(pose, robot)
            self.assertLessEqual(shift, .020)
            self.assertLessEqual(rotation, np.deg2rad(12))
            self.assertAlmostEqual(goal['displacement_bound_m'], shift + .6*np.sin(rotation/2))
            self.assertLessEqual(goal['displacement_bound_m'], goal['view_budget_m'])
            target = np.linalg.inv(eye) @ pose @ mount
            self.assertGreaterEqual(margin(board, capture, target), .05)
            samples.append(dict(capture={'robot': goal['robot']}, detection={'target': target}))
        np.testing.assert_allclose(fit(samples[:8], 'eye_to_hand'), eye, atol=1e-8)

    def test_legacy_charuco_board_frame(self):
        # A centered 12 x 8 legacy print. A modern top-left origin would invert
        # the Y/Z axes, making data incompatible with Jetson's OpenCV 4.5.
        board = dict(squares_x=12, squares_y=8, square_m=.015, marker_m=.01125,
                     dictionary='DICT_5X5_250', legacy_pattern=True)
        capture = dict(width=640, height=480, k=[515, 0, 320, 0, 515, 240, 0, 0, 1],
                       d=[0]*5, distortion_model='plumb_bob')
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_250)
        if hasattr(cv2.aruco, 'CharucoBoard_create'):
            cb = cv2.aruco.CharucoBoard_create(12, 8, .015, .01125, dictionary)
            gray = cb.draw((480, 320))
        else:
            cb = cv2.aruco.CharucoBoard((12, 8), .015, .01125, dictionary)
            cb.setLegacyPattern(True)
            gray = cb.generateImage((480, 320))
        image = cv2.cvtColor(np.pad(gray, 80, constant_values=255), cv2.COLOR_GRAY2BGR)
        detection, annotated = detect(board, capture, image)
        quality(board, detection)
        self.assertEqual(annotated.shape, image.shape)
        expected = transform(np.diag([1., -1., -1.]), [-.09, .06, 515*.015/40])
        np.testing.assert_allclose(matrix(detection['target']), expected, atol=.002)

    def test_weak_rotation_and_bad_image_rejected(self):
        samples=[dict(capture={'robot':np.eye(4).flatten().tolist()},detection={'target':np.eye(4).flatten().tolist()}) for _ in range(10)]
        with self.assertRaises(ValueError): fit(samples)
        board=dict(squares_x=12,squares_y=9)
        good=dict(corners=88,coverage=.1,margin=.05,rms_px=.2,max_px=.5)
        quality(board,good)
        for key,value in [('corners',30),('margin',-.01),('coverage',.001),('rms_px',2.),('rms_px',float('nan'))]:
            with self.assertRaises(ValueError): quality(board,dict(good,**{key:value}))

    def test_camera_roundoff_is_not_mount_change(self):
        old=dict(width=1280,height=800,sensor_frame='optical',distortion_model='plumb_bob',k=[800.]*9,d=[0.]*5,body_to_sensor=np.eye(4).flatten().tolist())
        new=dict(old,body_to_sensor=[v+1e-16 for v in old['body_to_sensor']])
        same_camera(old,new)
        new['body_to_sensor'][3]=.001
        with self.assertRaises(ValueError):same_camera(old,new)
        with self.assertRaises(ValueError):same_camera(old,dict(old,width=640))

    def test_urdf_chain_and_joint_limits(self):
        root=Path(os.environ.get('HANDEYE_WORKSPACE',Path(__file__).resolve().parents[2]))
        model=ArmModel(root/'src/rebotarm_gazebo/urdf/rebotarm.urdf')
        self.assertEqual(len(model.lower),6); self.assertEqual(model.upper[1],0)
        matrix(model.fk([0]*6))


if __name__=='__main__': unittest.main()
