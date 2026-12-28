"""ROS message types and browser wire representations for the console panels."""

import base64
import math

import numpy as np
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import CompressedImage, NavSatFix, PointCloud2

from .cloud_io import read_xyzi


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def cloud(msg, limit):
    points = read_xyzi(msg, limit)
    return {"points": np.round(points, 3).tolist(), "total": msg.width * msg.height}


def occupancy(msg, limit=600, *, packed=False):
    info = msg.info
    p = info.origin.position
    grid = np.frombuffer(msg.data, dtype=np.int8).reshape(info.height, info.width)
    stride = max(1, math.ceil(max(info.height, info.width) / limit))
    if stride > 1:
        # Preserve high-cost obstacles when reducing a large map for the display.
        grid = np.maximum.reduceat(grid, np.arange(0, info.height, stride), axis=0)
        grid = np.maximum.reduceat(grid, np.arange(0, info.width, stride), axis=1)
    meta = {"width": grid.shape[1], "height": grid.shape[0], "resolution": info.resolution * stride,
            "origin": [p.x, p.y, yaw(info.origin.orientation)]}
    if packed:
        return dict(meta, encoding='grid-i8'), grid.tobytes()
    return dict(meta, cells=grid.ravel().tolist())


def camera(msg):
    if 'png' in msg.format.lower():
        mime = 'image/png'
    elif 'jpeg' in msg.format.lower() or 'jpg' in msg.format.lower():
        mime = 'image/jpeg'
    else:
        raise ValueError('camera topic must carry JPEG or PNG compressed images')
    encoded = base64.b64encode(msg.data).decode('ascii')
    return {"src": f'data:{mime};base64,{encoded}'}


def gps(msg):
    def optional(value):
        return value if math.isfinite(value) else None
    return {"lat": optional(msg.latitude), "lon": optional(msg.longitude), "alt": optional(msg.altitude),
            "status": msg.status.status}


def odometry(msg):
    p = msg.pose.pose
    v = msg.twist.twist
    return {"x": p.position.x, "y": p.position.y, "z": p.position.z, "yaw": yaw(p.orientation),
            "vx": v.linear.x, "vy": v.linear.y, "w": v.angular.z}


SENSORS = {
    'lidar': ('/lidar/points', PointCloud2, lambda msg: cloud(msg, 9000)),
    'map3d': ('/map/points', PointCloud2, lambda msg: cloud(msg, 24000)),
    'globalCost': ('/global_costmap/costmap', OccupancyGrid, occupancy),
    'localCost': ('/local_costmap/costmap', OccupancyGrid, occupancy),
    'camera': ('/camera/front/image_raw/compressed', CompressedImage, camera),
    'gps': ('/fix', NavSatFix, gps),
    'odom': ('/odom', Odometry, odometry),
}


def sample(key, msg, compact=False):
    if compact and key in ('map3d','lidar'):
        body = cloud(msg, 3200 if key=='map3d' else 1600)
    elif compact and key in ('globalCost','localCost'):
        body = occupancy(msg, 180)
    else:
        body = SENSORS[key][2](msg)
    body['frame'] = msg.header.frame_id
    body['stamp'] = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    return body


def packed_sample(key, msg, compact=False):
    """Preserve the JSON path's three decimals without per-point Python objects.

    Column-major coordinates improve WebSocket compression. Never wrap or clamp
    distant map coordinates to make them fit a 32-bit integer.
    """
    if key in ('lidar', 'map3d'):
        limit = (3200 if compact else 24000) if key == 'map3d' else (1600 if compact else 9000)
        points = read_xyzi(msg, limit)
        scaled = np.rint(points * 1000)
        if scaled.size == 0 or (scaled.min() >= -2147483648 and scaled.max() <= 2147483647):
            encoding, data = 'xyzi-milli-i32', np.ascontiguousarray(scaled.T, dtype='<i4')
        else:
            encoding, data = 'xyzi-f64', np.ascontiguousarray(np.round(points, 3).T, dtype='<f8')
        meta = dict(encoding=encoding, count=len(points), total=msg.width * msg.height)
        payload = memoryview(data).cast('B') if data.size else b''
    elif key in ('globalCost', 'localCost'):
        meta, payload = occupancy(msg, 180 if compact else 600, packed=True)
    else:
        raise ValueError('Unsupported binary ROS sample')
    meta.update(key=key, frame=msg.header.frame_id,
                stamp=msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
    return meta, payload
