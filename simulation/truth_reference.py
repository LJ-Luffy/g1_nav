"""Evaluation-only world/map registration from synchronized mapping keyframes.

Fix the map's arbitrary origin with the first keyframe, never by fitting a
navigation trajectory. Subsequent localization and mapping drift remain visible.
"""
from bisect import bisect_left
from collections import deque
import json
import math
from pathlib import Path
import sqlite3

import numpy as np
from scipy.spatial.transform import Rotation


def pose_matrix(position, quaternion):
    p,q=np.asarray(position,dtype=float),np.asarray(quaternion,dtype=float)
    if p.shape!=(3,) or q.shape!=(4,) or not np.isfinite(p).all() or not np.isfinite(q).all() or not .99<np.linalg.norm(q)<1.01:
        raise ValueError('invalid truth anchor pose')
    result=np.eye(4);result[:3,:3]=Rotation.from_quat(q).as_matrix();result[:3,3]=p
    return result


def checked_transform(reference):
    if not isinstance(reference,dict) or reference.get('method')!='synchronized_mapping_keyframe':return None
    try:
        if (not 1<=int(reference['checked_pairs'])<=3 or int(reference['node_id'])<=0
                or not math.isfinite(float(reference['stamp']))
                or not 0<=float(reference['max_pair_gap_s'])<=.06
                or not 0<=float(reference['max_anchor_position_residual_m'])<=.05):return None
        m=np.asarray(reference['map_from_world'],dtype=float)
        if (m.shape!=(4,4) or not np.isfinite(m).all() or not np.allclose(m[3],[0,0,0,1],atol=1e-8)
                or not np.allclose(m[:3,:3].T@m[:3,:3],np.eye(3),atol=1e-5)
                or not math.isclose(np.linalg.det(m[:3,:3]),1.,abs_tol=1e-5)):
            return None
        return m
    except (KeyError,TypeError,ValueError):return None


class AnchorCapture:
    """Keep only the first three paired reference poses, with bounded history."""
    def __init__(self,cache,signature):
        self.path=Path(cache)/'truth_anchors.json';self.signature=signature
        self.truth=deque(maxlen=500);self.pending={};self.anchors={}

    def add_truth(self,stamp,position,quaternion):
        if len(self.anchors)>=3:return
        pose_matrix(position,quaternion)
        if not math.isfinite(stamp) or (self.truth and stamp<=self.truth[-1][0]):return
        self.truth.append((stamp,np.asarray(position),np.asarray(quaternion)));self.capture()

    def add_keyframe(self,node_id,stamp):
        if node_id<=0 or not math.isfinite(stamp) or len(self.anchors)>=3 or node_id in self.anchors:return
        if len(self.pending)<10:self.pending[int(node_id)]=float(stamp)
        self.capture()

    def capture(self):
        times=[v[0] for v in self.truth]
        changed=False
        for node_id,stamp in list(self.pending.items()):
            i=bisect_left(times,stamp)
            if i==len(times):continue
            if i==0 and abs(times[0]-stamp)>1e-6:
                del self.pending[node_id];continue
            a,b=self.truth[max(0,i-1)],self.truth[i]
            if b[0]-a[0]>.06:
                del self.pending[node_id];continue
            f=0. if a[0]==b[0] else (stamp-a[0])/(b[0]-a[0])
            q0,q1=a[2],b[2]
            if q0@q1<0:q1=-q1
            q=q0*(1-f)+q1*f;q=q/np.linalg.norm(q)
            self.anchors[node_id]=dict(node_id=node_id,stamp=stamp,
                world_position=(a[1]*(1-f)+b[1]*f).tolist(),world_quaternion=q.tolist(),
                bracket_s=b[0]-a[0])
            del self.pending[node_id];changed=True
            if len(self.anchors)>=3:break
        if changed:
            temporary=self.path.with_suffix('.tmp')
            temporary.write_text(json.dumps(dict(scene_signature=self.signature,anchors=list(self.anchors.values()))))
            temporary.replace(self.path)


def registration_from_database(database,capture_path,signature):
    """Anchor the saved optimized map using the same node's acquisition time."""
    if not Path(capture_path).is_file():return None
    # Imported here so normal mapping callbacks never load the export stack.
    import sys
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts/internal'))
    from export_map import decode_saved_matrix
    captured=json.loads(Path(capture_path).read_text())
    if captured.get('scene_signature')!=signature:return None
    with sqlite3.connect(Path(database).resolve().as_uri()+'?mode=ro',uri=True) as db:
        row=db.execute('SELECT opt_ids,opt_poses FROM Admin').fetchone()
        if row is None:return None
        ids=decode_saved_matrix(row[0],4,'<i4').ravel()
        matrices=decode_saved_matrix(row[1],5,'<f4').reshape(-1,3,4)
        if len(ids)!=len(matrices):return None
        poses=dict(zip(ids,matrices));references=[]
        for anchor in sorted(captured.get('anchors',[]),key=lambda a:a['node_id']):
            node_id=anchor['node_id'];stamp=db.execute('SELECT stamp FROM Node WHERE id=?',(node_id,)).fetchone()
            if node_id not in poses or stamp is None or abs(stamp[0]-anchor['stamp'])>.001:continue
            mapped=np.eye(4);mapped[:3]=poses[node_id]
            world=pose_matrix(anchor['world_position'],anchor['world_quaternion'])
            transform=mapped@np.linalg.inv(world)
            references.append((anchor,transform,mapped,world))
    if not references:return None
    first,transform,_,_=references[0]
    # Use the first pair only, not a best fit. Independent early pairs check
    # gross timestamp/frame mistakes without absorbing later SLAM drift.
    # Check at the measured reference pose, not at the world coordinate origin.
    # Comparing transform translations amplifies small heading differences by
    # distance from that arbitrary origin (e.g. 20 m in a scanned laboratory).
    errors=[np.linalg.inv(mapped)@(transform@world) for _,_,mapped,world in references]
    residuals=[(np.linalg.norm(error[:3,3]),Rotation.from_matrix(error[:3,:3]).magnitude())
               for error in errors]
    if any(distance>.05 or angle>.03 for distance,angle in residuals):return None
    result=dict(method='synchronized_mapping_keyframe',map_from_world=transform.tolist(),
        node_id=first['node_id'],stamp=first['stamp'],checked_pairs=len(references),
        max_pair_gap_s=max(a['bracket_s'] for a,_,_,_ in references),
        max_anchor_position_residual_m=max(v[0] for v in residuals))
    return result if checked_transform(result) is not None else None
