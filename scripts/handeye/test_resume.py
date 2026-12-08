import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).parent))
from run import import_samples


class ResumeTests(unittest.TestCase):
    def test_imports_only_accepted_data_and_blocks_context_or_path_change(self):
        config=dict(board={'squares_x':12,'squares_y':9},context={'mode':'eye_in_hand'},source_key='robot')
        sample=dict(role='training',capture={'robot':np.eye(4).flatten().tolist()},
                    detection=dict(target=np.eye(4).flatten().tolist(),corners=88,coverage=.1,margin=.05,rms_px=.2,max_px=.5),image='images/01.png',annotated='images/01-corners.png')
        data=dict(config,samples=[sample])
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp);old=root/'old';new=root/'new'
            (old/'images').mkdir(parents=True);(new/'images').mkdir(parents=True)
            for key in ('image','annotated'):(old/sample[key]).write_bytes(b'image')
            (old/'dataset.json').write_text(json.dumps(data))
            imported=import_samples(old,new,config)
            self.assertEqual(len(imported),1);self.assertTrue((new/'images/01.png').is_file())
            bad=copy.deepcopy(data);bad['samples'][0]['image']='../escape.png'
            (old/'dataset.json').write_text(json.dumps(bad))
            with self.assertRaises(ValueError):import_samples(old,new,config)
            bad=copy.deepcopy(data);bad['context']={'mode':'other'}
            (old/'dataset.json').write_text(json.dumps(bad))
            with self.assertRaises(ValueError):import_samples(old,new,config)
            bad=copy.deepcopy(data);bad['samples'][0]['role']='validation'
            (old/'dataset.json').write_text(json.dumps(bad))
            with self.assertRaises(ValueError):import_samples(old,new,config)


if __name__=='__main__':unittest.main()
