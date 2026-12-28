"""Jetson EGL/GLES warehouse renderer, two hardware H.264 encoders and JPEG preview."""

import ctypes as C
import os
from pathlib import Path

import numpy as np
from PIL import Image

from sim_camera import COLORS, label_texture
from sim_world import CAM_Z, Box


NATIVE = Path(__file__).resolve().parents[1] / "native"
_CANONICAL_LIB = Path.home() / "fielddeck-runtime/native/libfielddeck_camera.so"
_LEGACY_LIB = Path.home() / "robot-console-runtime/native/libfielddeck_camera.so"
DEFAULT_LIB = _CANONICAL_LIB if _CANONICAL_LIB.exists() or not _LEGACY_LIB.exists() else _LEGACY_LIB
MATERIAL = {"floor":0,"ceiling":1,"wall":2,"carton":3,"crate":4,"pallet":5,"steel":6,
            "beam":7,"guard":8,"bollard":8,"shutter":9,"tag":10,"dock":10,"light":11,"girder":12}


def scene_geometry(boxes):
    vertices, labels, slots = [], [], {}
    planes = [Box((-6,-10,0),(22,10,0),"floor"), Box((-6,-10,5.25),(22,10,5.25),"ceiling")]
    for box in [*boxes, *planes]:
        mat = MATERIAL[box.material]
        slot = 0
        if mat == 10:
            key = (box.material, box.variation)
            if key not in slots:
                slots[key] = len(labels)
                label = Image.fromarray(label_texture(*key)).resize((256,64),Image.Resampling.LANCZOS
                          if hasattr(Image,"Resampling") else Image.LANCZOS)
                labels.append(np.asarray(label))
            slot = slots[key]
        rgb = (144,150,149) if mat==0 else (193,201,200) if mat==1 else COLORS[box.material]
        if mat==3:
            rgb = tuple(v + box.variation%26-13 for v in rgb)
        for axis in range(3):
            if mat<2 and axis!=2:
                continue
            a,b = [i for i in range(3) if i!=axis]
            for sign in (-1,1):
                if mat<2 and sign!=(1 if mat==0 else -1):
                    continue
                for u,v in ((0,0),(1,0),(1,1),(0,0),(1,1),(0,1)):
                    pos = list(box.lo)
                    pos[axis] = (box.lo,box.hi)[sign>0][axis]
                    pos[a] = (box.lo,box.hi)[u][a]
                    pos[b] = (box.lo,box.hi)[v][b]
                    flip = mat==10 and ((axis==0 and sign<0) or (axis==1 and sign>0))
                    vertices.append((*pos,1-u if flip else u,v,*rgb,mat,sign*(axis+1),slot))
    return np.asarray(vertices,dtype="f4"),np.ascontiguousarray(np.concatenate(labels,axis=0))


class GpuCamera:
    """Create, draw and close on one thread. Encoded samples can be pulled separately."""
    def __init__(self, world):
        self.lib = C.CDLL(os.environ.get("FIELDDECK_CAMERA_LIB",str(DEFAULT_LIB)))
        p = C.c_void_p
        self.lib.fd_camera_open.argtypes = [p,C.c_int,p,C.c_int,C.c_char_p,C.c_char_p,C.c_float]
        self.lib.fd_camera_open.restype = p
        self.lib.fd_camera_error.restype = C.c_char_p
        self.lib.fd_camera_close.argtypes = [p]
        self.lib.fd_camera_draw.argtypes = [p,C.c_float,C.c_float,C.c_float,C.c_uint64,C.c_int,p]
        self.lib.fd_camera_pull.argtypes = [p,C.c_int,C.POINTER(C.c_uint64),C.POINTER(p),C.c_int]
        self.lib.fd_camera_pull.restype = C.c_size_t
        self.lib.fd_camera_free.argtypes = [p]
        mesh,atlas = scene_geometry(world.boxes)
        self.handle = self.lib.fd_camera_open(mesh.ctypes.data,len(mesh),atlas.ctypes.data,
            atlas.shape[0]//64,(NATIVE/"warehouse.vert").read_bytes(),(NATIVE/"warehouse.frag").read_bytes(),CAM_Z)
        if not self.handle:
            raise RuntimeError(self.lib.fd_camera_error().decode())
        self.preview = np.empty((360,640,4),dtype=np.uint8)

    def draw(self, pose, stamp_ns, *, lan, wan, jpeg=False, finish=False):
        ok = self.lib.fd_camera_draw(self.handle,*pose,stamp_ns,int(lan)+2*int(wan)+4*int(finish),
                                     self.preview.ctypes.data if jpeg else None)
        if not ok:
            raise RuntimeError(self.lib.fd_camera_error().decode())
        return Image.fromarray(self.preview).convert('RGB') if jpeg else None

    def pull(self, profile, timeout_ms=0):
        ptr = C.c_void_p()
        stamp = C.c_uint64()
        size = self.lib.fd_camera_pull(self.handle,profile,C.byref(stamp),C.byref(ptr),timeout_ms)
        if not size:
            return None
        try:
            return stamp.value,C.string_at(ptr,size)
        finally:
            self.lib.fd_camera_free(ptr)

    def close(self):
        if self.handle:
            self.lib.fd_camera_close(self.handle)
            self.handle=None
