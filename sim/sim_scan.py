"""Range sensing and voxel accumulation run outside the 60 Hz camera interpreter."""

import math
from pathlib import Path
import sys

import numpy as np

_SIM_DIR = str(Path(__file__).resolve().parent)
if _SIM_DIR not in sys.path:
    sys.path.insert(0, _SIM_DIR)

from sim_world import Warehouse


_world=None
_voxels={}
_last_map_pose=None


def capture_scan(pose):
    global _world,_last_map_pose
    if _world is None:
        _world=Warehouse()
    body,world=_world.scan(*pose)
    changed=(_last_map_pose is None or math.dist(pose[:2],_last_map_pose[:2])>.13 or
             abs(pose[2]-_last_map_pose[2])>.08)
    packed=None
    if changed:
        _last_map_pose=pose
        ijk=np.floor(world[:,:3]/.16).astype(np.int32)
        ids=(ijk[:,0]+128)*512*64+(ijk[:,1]+128)*64+ijk[:,2]
        unique,first=np.unique(ids,return_index=True)
        samples=np.ascontiguousarray(world[first],dtype="<f4").view("V16").ravel()
        for key,sample in zip(unique.tolist(),samples.tolist()):
            _voxels.setdefault(key,sample)
        packed=b"".join(_voxels.values())
    return body.tobytes(),packed
