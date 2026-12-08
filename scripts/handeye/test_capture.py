import sys
from pathlib import Path
import unittest
sys.path.insert(0,str(Path(__file__).parent))
from capture import stable_feedback,validate_config


class CaptureTests(unittest.TestCase):
    def rows(self):
        return [dict(stamp_ns=1_000_000_000+i*50_000_000,names=[f'joint{j}' for j in range(1,7)],positions=[0.]*6,velocities=[.007]*6) for i in range(9)]

    def test_stationary_quantized_feedback(self):
        self.assertIsNotNone(stable_feedback(self.rows(),1_400_000_000,1_450_000_000))

    def test_motion_missing_joint_gap_and_staleness(self):
        rows=self.rows();rows[4]['velocities'][1]=.03
        self.assertIsNone(stable_feedback(rows,1_400_000_000,1_450_000_000))
        rows=self.rows();rows[3]['positions'][2]=.003
        self.assertIsNone(stable_feedback(rows,1_400_000_000,1_450_000_000))
        rows=self.rows();rows[3]['names'][2]='missing'
        self.assertIsNone(stable_feedback(rows,1_400_000_000,1_450_000_000))
        rows=self.rows();del rows[2:5]
        self.assertIsNone(stable_feedback(rows,1_400_000_000,1_450_000_000))
        self.assertIsNone(stable_feedback(self.rows(),1_400_000_000,2_000_000_000))

    def test_invalid_frame(self):
        config=dict(image_topic='/camera/rgb',camera_info_topic='/camera/info',joint_topic='/states',base_frame='base_link',eef_frame='link6',sensor_frame='camera_optical',camera_body_frame='camera',mode='capture')
        validate_config(config)
        for field in ('image_topic','base_frame'):
            with self.assertRaises(ValueError):validate_config(dict(config,**{field:'bad;command'}))


if __name__=='__main__':unittest.main()
