import sys
import os
from pathlib import Path
import unittest
import cv2
import numpy as np
sys.path.insert(0,str(Path(__file__).parent))
from geometry import ArmModel, transform, fit, solve, joint_path, validate_path, quality, matrix, same_camera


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
        np.testing.assert_allclose(matrix(result['transform']),eye,atol=1e-8)
        samples[-1]['detection']['target'][3]+=.03
        self.assertFalse(solve(samples)['validated'])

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
