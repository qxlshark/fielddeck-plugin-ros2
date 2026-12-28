"""Compare the two ROS wire formats using actual messages, without a ROS graph."""
from array import array
import json
from pathlib import Path
import sys

import numpy as np
from nav_msgs.msg import OccupancyGrid

PLUGIN_ROOT = Path(__file__).resolve().parents[1]
if str(PLUGIN_ROOT) not in sys.path:
    sys.path.insert(0, str(PLUGIN_ROOT))
from server.cloud_io import point_cloud
from server.ros_data import packed_sample, sample


def equivalent(key, msg):
    for compact in (False, True):
        reference = sample(key, msg, compact)
        meta, raw = packed_sample(key, msg, compact)
        # Must serialize without numpy scalars or NaNs in the packet header.
        assert json.loads(json.dumps(meta, allow_nan=False)) == meta
        assert meta.pop('key') == key
        encoding = meta.pop('encoding')
        if encoding == 'grid-i8':
            cells = np.frombuffer(raw, dtype='i1')
            assert len(cells) == meta['height'] * meta['width']
            assert cells.tolist() == reference.pop('cells')
        else:
            count = meta.pop('count')
            dtype, scale = {'xyzi-milli-i32': ('<i4', 1000), 'xyzi-f64': ('<f8', 1)}[encoding]
            cloud = np.frombuffer(raw, dtype=dtype).reshape(4, count).T / scale
            assert cloud.tolist() == reference.pop('points')
        assert meta == reference
    return encoding


rng = np.random.default_rng(7759)
points = rng.normal(0, 1000, size=(24001, 4))
points[0, 0] = np.nan
points[31, 3] = np.inf
for topic in ('map3d', 'lidar'):
    for cloud in (points, points[:24000], points[30:32], points[:0], points[:1]):
        assert equivalent(topic, point_cloud(cloud, 'map')) == 'xyzi-milli-i32'
    assert equivalent(topic, point_cloud([[4e6, -5e6, 0, 100.125]], 'utm')) == 'xyzi-f64'
for width, height in ((3, 1), (600, 600), (260, 700), (701, 755)):
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.header.stamp.nanosec = 1234
    msg.info.width, msg.info.height = width, height
    msg.info.resolution = .1
    msg.info.origin.orientation.w = 1.
    msg.data = array('b', rng.integers(-1, 101, size=width*height, dtype=np.int8).tobytes())
    msg.data[:3] = array('b', [-1, 0, 100])
    for topic in ('localCost', 'globalCost'):
        assert equivalent(topic, msg) == 'grid-i8'
print('PASS LAN + WAN point and grid payloads match JSON, including empty, signed and large coordinates')
