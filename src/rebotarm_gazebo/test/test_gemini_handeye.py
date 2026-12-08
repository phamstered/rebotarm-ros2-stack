"""Calibrated URDF edge must reproduce the held-out optical-frame solution."""
import hashlib
import json
import math
from pathlib import Path
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / 'config/calibration'


def multiply(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)]
            for i in range(4)]


class GeminiHandeyeTests(unittest.TestCase):
    def setUp(self):
        self.result = json.loads((CONFIG / 'gemini305-handeye-20261209.json').read_text())
        self.robot = ET.parse(ROOT / 'urdf/rebotarm.urdf').getroot()

    def test_urdf_body_composes_to_solved_optical_transform(self):
        joint = self.robot.find("joint[@name='gemini305_camera_mount_joint']")
        self.assertEqual(joint.get('type'), 'fixed')
        self.assertEqual(joint.find('parent').get('link'), self.result['parent_frame'])
        self.assertEqual(joint.find('child').get('link'), self.result['camera_body_frame'])
        origin = joint.find('origin')
        r, p, y = map(float, origin.get('rpy').split())
        cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
        xyz = list(map(float, origin.get('xyz').split()))
        body = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr, xyz[0]],
                [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr, xyz[1]],
                [-sp, cp*sr, cp*cr, xyz[2]], [0, 0, 0, 1]]
        optical = multiply(body, self.result['body_from_optical'])
        for actual, expected in [(body, self.result['link6_from_camera_body']),
                                 (optical, self.result['link6_from_optical'])]:
            for i in range(4):
                for j in range(4):
                    self.assertAlmostEqual(actual[i][j], expected[i][j], places=12)
        # Only the robot publisher owns body; only the camera driver owns optical.
        children = [j.find('child').get('link') for j in self.robot.findall('joint')]
        self.assertEqual(children.count(self.result['camera_body_frame']), 1)
        self.assertNotIn(self.result['optical_frame'], children)

    def test_provenance_and_independent_validation(self):
        raw = (CONFIG / 'gemini305-samples-20261209.json').read_bytes()
        self.assertEqual(hashlib.sha256(raw).hexdigest(), self.result['dataset_sha256'])
        samples = json.loads(raw)['samples']
        self.assertEqual(len(samples), 30)
        self.assertEqual(sum(s['role'] == 'training' for s in samples), 24)
        self.assertEqual(sum(s['role'] == 'validation' for s in samples), 6)
        self.assertTrue(self.result['validated'])
        for role in ('training', 'validation'):
            self.assertLessEqual(self.result[role]['translation_max_m'], 0.005)
            self.assertLessEqual(self.result[role]['rotation_max_deg'], 2.0)
        self.assertEqual(self.result['translation_unit'], 'm')


if __name__ == '__main__':
    unittest.main()
