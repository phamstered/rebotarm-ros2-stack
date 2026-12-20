"""Exercise the standalone runner with a rendered board and simulated joints."""
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import run
from geometry import ArmModel, matrix, transform


class ExternalRunnerTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.config = json.loads((HERE / 'd435i.json').read_text())
        self.urdf = HERE.parents[1] / 'src/rebotarm_gazebo/urdf/rebotarm.urdf'
        self.model = ArmModel(self.urdf)
        self.q = [0., -1., -1., .2, .3, -.2]
        self.start = self.q.copy()
        self.moves = []
        self.closed = False
        self.count = 0
        self.mount = transform(cv2.Rodrigues(np.array([-.4, .1, .2]))[0], [-.07, -.06, .1])
        self.target = transform(np.diag([1., -1., -1.]), [-.09, .0675, .40])
        self.eye = self.model.fk(self.q) @ self.mount @ np.linalg.inv(self.target)
        self.body = transform(cv2.Rodrigues(np.array([.5, -.4, 1.]))[0], [.02, .01, 0])
        self.k = np.array([[600., 0, 320], [0, 600., 240], [0, 0, 1]])
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_250)
        if hasattr(cv2.aruco, 'CharucoBoard_create'):
            board = cv2.aruco.CharucoBoard_create(12, 9, .015, .01125, dictionary)
            self.gray = board.draw((1344, 1008))
        else:
            board = cv2.aruco.CharucoBoard((12, 9), .015, .01125, dictionary)
            board.setLegacyPattern(True)
            self.gray = board.generateImage((1344, 1008))

    def status(self):
        return dict(position=self.q, mode=0, phase='hold', enabled=63,
                    lower=(np.array(self.model.lower) + .01).tolist(),
                    upper=(np.array(self.model.upper) - .01).tolist())

    def hold(self):
        pass

    def move(self, q, event):
        self.assertEqual(len(q), 6)
        self.assertLessEqual(abs(q[3]), 1.39)
        self.q = q
        self.moves.append(q)

    def close(self):
        self.closed = True

    def capture(self, context):
        self.count += 1
        robot = self.model.fk(self.q)
        target = np.linalg.inv(self.eye) @ robot @ self.mount
        # Project an independently rasterized board into a 640x480 D435i view.
        points = np.float32([[0, .135, 0], [.18, .135, 0], [.18, 0, 0], [0, 0, 0]])
        pixels = cv2.projectPoints(points, cv2.Rodrigues(target[:3, :3])[0],
                                   target[:3, 3], self.k, None)[0].reshape(-1, 2)
        source = np.float32([[0, 0], [1344, 0], [1344, 1008], [0, 1008]]) - .5
        warp = cv2.getPerspectiveTransform(source, pixels * 2 + .5)
        image = cv2.warpPerspective(self.gray, warp, (1280, 960), borderValue=255)
        image = cv2.resize(image, (640, 480), interpolation=cv2.INTER_AREA)
        joints = dict(names=[f'joint{i}' for i in range(1, 7)], positions=self.q)
        c = dict(stamp_ns=str(self.count), sensor_frame=context['sensor_frame'],
                 width=640, height=480, k=self.k.ravel().tolist(), d=[0.] * 5,
                 distortion_model='plumb_bob', body_to_sensor=self.body.ravel().tolist(),
                 robot=robot.ravel().tolist(), joints=joints)
        return c, cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)

    def invoke(self, output, *extra, armed=True):
        config = self.root / 'config.json'
        config.write_text(json.dumps(self.config))
        args = ['run.py', '--config', str(config), '--output', str(output), '--urdf', str(self.urdf)]
        args.extend(['--armed', '--owner-socket', 'mock'] if armed else ['--preflight'])
        with patch.object(sys, 'argv', args + list(extra)), redirect_stdout(io.StringIO()), \
                patch.object(run, 'Owner', return_value=self) as owner, \
                patch.object(run, 'capture', side_effect=self.capture):
            run.main()
            if not armed:
                owner.assert_not_called()

    def test_direct_seedless_run(self):
        check, out = self.root / 'check', self.root / 'run'
        self.invoke(check, armed=False)
        self.assertFalse(self.moves)
        self.assertTrue((check / 'limits.json').exists())
        self.assertIn('只读预检通过', (check / 'report.html').read_text())
        self.invoke(out, '--origin', str(check / 'origin.json'))
        self.assertTrue(self.closed)
        self.assertEqual(len(self.moves), 30)
        self.assertNotIn(self.start, self.moves)
        result = json.loads((out / 'result.json').read_text())
        self.assertTrue(result['validated'], result)
        self.assertEqual(result['parent_frame'], 'base_link')
        self.assertEqual(result['reference_frame'], 'link6')
        self.assertEqual(result['camera_body_frame'], 'd435i_link')
        self.assertEqual(len(result['training']['translation_m']), 24)
        self.assertEqual(len(result['validation']['translation_m']), 6)
        np.testing.assert_allclose(matrix(result['transform']), self.eye, atol=.01)
        np.testing.assert_allclose(matrix(result['body_transform']),
                                   self.eye @ np.linalg.inv(self.body), atol=.01)
        self.assertIn('base_link ← d435i_link', (out / 'report.html').read_text())
        self.assertEqual(len(list((out / 'images').glob('*.png'))), 60)
        with self.assertRaises(FileExistsError):
            self.invoke(out)

    def test_wrist_configuration_cannot_launch_external_camera_or_replay(self):
        self.config['context']['mode'] = 'eye_in_hand'
        with self.assertRaisesRegex(ValueError, 'eye_to_hand'):
            self.invoke(self.root / 'wrist')
        self.config['context']['mode'] = 'eye_to_hand'
        self.config['context']['image_topic'] = '/cameras/external/d435i/color/preview'
        with self.assertRaisesRegex(ValueError, 'raw RGB'):
            self.invoke(self.root / 'preview')
        self.assertFalse(self.moves)

    def test_wrong_origin_or_joint4_outside_window_never_moves(self):
        check = self.root / 'check'
        self.invoke(check, armed=False)
        self.q[3] += .03
        with self.assertRaisesRegex(ValueError, 'origin'):
            self.invoke(self.root / 'wrong', '--origin', str(check / 'origin.json'))
        self.assertTrue(self.closed)
        self.config['joint4_window_rad'] = [-1., .20]
        with self.assertRaisesRegex(RuntimeError, 'joint4'):
            self.invoke(self.root / 'bounds')
        self.assertFalse(self.moves)

    def test_lost_board_stops_without_another_move(self):
        original = self.capture

        def lost(context):
            capture, image = original(context)
            if self.moves:
                image.fill(255)
            return capture, image

        self.capture = lost
        with self.assertRaisesRegex(RuntimeError, 'board observation'):
            self.invoke(self.root / 'lost')
        self.assertTrue(self.closed)
        self.assertEqual(len(self.moves), 1)
        self.assertFalse((self.root / 'lost/result.json').exists())

    def test_pause_and_resume_reuses_only_verified_samples(self):
        partial, output = self.root / 'partial', self.root / 'new'
        original = self.capture

        def disconnect(context):
            if len(self.moves) == 11:
                raise RuntimeError('ROS feedback lost')
            return original(context)

        self.capture = disconnect
        with self.assertRaisesRegex(RuntimeError, 'ROS feedback lost'):
            self.invoke(partial)
        self.assertTrue(self.closed)
        self.capture = original
        self.q = self.start.copy()
        self.moves.clear()
        self.invoke(output, '--resume-samples', str(partial))
        self.assertEqual(len(self.moves), 20)
        self.assertFalse((output / 'bootstrap.json').exists())
        self.assertTrue(json.loads((output / 'result.json').read_text())['validated'])
        dataset = partial / 'dataset.json'
        data = json.loads(dataset.read_text())
        data['samples'][4]['capture'] = data['samples'][0]['capture']
        dataset.write_text(json.dumps(data))
        with self.assertRaisesRegex(ValueError, 'Duplicate'):
            self.invoke(self.root / 'rejected', '--resume-samples', str(partial))
        self.assertEqual(len(self.moves), 20)

    def test_preflight_camera_shift_and_owner_drift_stop_before_motion(self):
        check = self.root / 'check'
        self.invoke(check, armed=False)
        # A 60-pixel lateral shift at constant depth preserves board size.
        self.eye[:3, 3] += self.eye[:3, 0] * .04
        with self.assertRaisesRegex(RuntimeError, 'displacement'):
            self.invoke(self.root / 'shift', '--origin', str(check / 'origin.json'))
        self.eye[:3, 3] -= self.eye[:3, 0] * .04
        original = run.joint_candidates

        def drift(*args, **kwargs):
            plan = original(*args, **kwargs)
            self.q = [.03, *self.q[1:]]
            return plan

        with patch.object(run, 'joint_candidates', side_effect=drift):
            with self.assertRaisesRegex(RuntimeError, 'HOLD'):
                self.invoke(self.root / 'drift')
        self.assertFalse(self.moves)

    def test_external_seed_is_for_visibility_only(self):
        seed_dir = self.root / 'seed'
        self.invoke(seed_dir)
        self.q = self.start.copy()
        self.moves.clear()
        seed = seed_dir / 'dataset.json'
        check = self.root / 'check'
        self.invoke(check, '--seed-dataset', str(seed), armed=False)
        self.assertTrue((check / 'plan.json').exists())
        self.assertFalse((check / 'bootstrap.json').exists())
        self.assertEqual(json.loads((check / 'dataset.json').read_text())['samples'], [])
        self.config['source_key'] = 'another robot'
        with self.assertRaisesRegex(ValueError, 'Seed dataset'):
            self.invoke(self.root / 'other', '--seed-dataset', str(seed))
        self.assertFalse(self.moves)


if __name__ == '__main__':
    unittest.main()
