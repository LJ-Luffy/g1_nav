"""Checks for evaluation registration; no simulator or robot is launched."""
import json
from pathlib import Path
import sqlite3
import struct
import sys
import tempfile
import unittest
import zlib

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts/internal'))
from truth_reference import AnchorCapture,checked_transform,pose_matrix,registration_from_database


class TruthRegistrationTests(unittest.TestCase):
    def test_requires_time_bracket_and_does_not_extrapolate(self):
        with tempfile.TemporaryDirectory() as d:
            capture=AnchorCapture(d,'scene')
            capture.add_keyframe(1,1.01)
            capture.add_truth(1.,[2.,3.,0.],[0,0,0,1])
            self.assertFalse(capture.path.exists())
            capture.add_truth(1.02,[2.02,3.,0.],[0,0,0,1])
            point=json.loads(capture.path.read_text())['anchors'][0]
            self.assertAlmostEqual(point['world_position'][0],2.01)
            capture.add_keyframe(2,1.5)
            capture.add_truth(2.,[3.,3.,0.],[0,0,0,1])
            self.assertEqual(len(capture.anchors),1)

    def test_saved_keyframe_defines_fixed_se3_reference_without_fitting_future_path(self):
        with tempfile.TemporaryDirectory() as d:
            folder=Path(d);db=folder/'map.db'
            expected=pose_matrix([-2,3,.04],Rotation.from_euler('zyx',[.8,.01,-.02]).as_quat())
            world=pose_matrix([2,2,.01],Rotation.from_euler('xyz',[.02,-.01,.3]).as_quat())
            mapped=(expected@world)[:3].astype('<f4')
            def compressed(a,kind):
                return zlib.compress(a.tobytes())+struct.pack('<iii',a.shape[0],a.shape[1],kind)
            with sqlite3.connect(db) as c:
                c.execute('CREATE TABLE Admin(opt_ids BLOB,opt_poses BLOB)')
                c.execute('CREATE TABLE Node(id INTEGER,stamp REAL)')
                c.execute('INSERT INTO Admin VALUES (?,?)',(compressed(np.array([[1]],dtype='<i4'),4),compressed(mapped.reshape(1,12),5)))
                c.execute('INSERT INTO Node VALUES (1,1.01)')
            path=folder/'truth_anchors.json'
            path.write_text(json.dumps(dict(scene_signature='s',anchors=[dict(node_id=1,stamp=1.01,
                world_position=world[:3,3].tolist(),world_quaternion=Rotation.from_matrix(world[:3,:3]).as_quat().tolist(),bracket_s=.02)])))
            result=registration_from_database(db,path,'s')
            np.testing.assert_allclose(checked_transform(result),expected,atol=1e-6)
            # A later estimated error stays an error: the reference is fixed.
            actual_world=np.array([4.,2.,0.,1.]);actual_map=checked_transform(result)@actual_world
            self.assertAlmostEqual(np.linalg.norm((actual_map+[.15,0,0,0])[:2]-actual_map[:2]),.15)
            self.assertIsNone(registration_from_database(db,path,'another scene'))
            with sqlite3.connect(db) as c:c.execute('UPDATE Node SET stamp=2.')
            self.assertIsNone(registration_from_database(db,path,'s'))

    def test_invalid_or_reflected_transform_cannot_enable_truth_errors(self):
        self.assertIsNone(checked_transform(None))
        m=np.eye(4);m[0,0]=-1
        self.assertIsNone(checked_transform(dict(method='synchronized_mapping_keyframe',map_from_world=m.tolist())))


if __name__=='__main__':unittest.main()
