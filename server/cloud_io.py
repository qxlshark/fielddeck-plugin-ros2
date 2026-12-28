"""Read organized, mixed-field ROS clouds and write packed little-endian XYZI."""

import math
from array import array

import numpy as np
from sensor_msgs.msg import PointCloud2, PointField


FIELD_DTYPES = {1: 'i1', 2: 'u1', 3: 'i2', 4: 'u2', 5: 'i4', 6: 'u4', 7: 'f4', 8: 'f8'}


def read_xyzi(msg, limit):
    count = msg.width * msg.height
    if not count:
        return np.empty((0, 4), dtype=np.float64)
    step = max(1, math.ceil(count / limit))
    index = np.arange(0, count, step, dtype=np.int64)
    rows, cols = np.divmod(index, msg.width)
    fields = {field.name: field for field in msg.fields}
    result = np.zeros((len(index), 4), dtype=np.float64)
    for col, name in enumerate(('x', 'y', 'z', 'intensity')):
        if name == 'intensity' and name not in fields:
            continue
        field = fields[name]
        dtype = np.dtype(('>' if msg.is_bigendian else '<') + FIELD_DTYPES[field.datatype])
        matrix = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                            offset=field.offset, strides=(msg.row_step, msg.point_step))
        result[:, col] = matrix[rows, cols]
    result = result[np.isfinite(result[:, :3]).all(axis=1)]
    result[~np.isfinite(result[:, 3]), 3] = 0
    return result


def point_cloud(points, frame):
    msg = PointCloud2()
    msg.header.frame_id = frame
    msg.height, msg.width = 1, len(points)
    msg.fields = [PointField(name=name, offset=4*k, datatype=PointField.FLOAT32, count=1)
                  for k, name in enumerate(("x", "y", "z", "intensity"))]
    msg.is_bigendian = False
    msg.is_dense = True
    msg.point_step, msg.row_step = 16, 16*len(points)
    msg.data = array("B", np.ascontiguousarray(points, dtype="<f4").tobytes())
    return msg
