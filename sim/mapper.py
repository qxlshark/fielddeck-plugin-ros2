#!/usr/bin/env python3
"""Accumulate registered PointCloud2 scans in a bounded fixed-frame voxel map.

Example (after sourcing ROS 2):
    python3 sim/mapper.py --ros-args -p fixed_frame:=map \
        -p voxel_size:=0.16 -r /lidar/points:=/velodyne_points
"""

import math
from pathlib import Path
import sys
import time
from collections import OrderedDict, deque

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformException, TransformListener

_SERVER_DIR = str(Path(__file__).resolve().parents[1] / "server")
if _SERVER_DIR not in sys.path:
    sys.path.insert(0, _SERVER_DIR)

from cloud_io import point_cloud, read_xyzi


def apply_transform(points, tf):
    q = tf.rotation
    quat = np.array((q.x, q.y, q.z, q.w), dtype=np.float64)
    norm = np.linalg.norm(quat)
    offset = np.array((tf.translation.x, tf.translation.y, tf.translation.z))
    if not math.isfinite(norm) or norm < 1e-12 or not np.isfinite(offset).all():
        raise ValueError("non-finite or degenerate transform")
    x,y,z,w = quat/norm
    rotation = np.array([
        [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
        [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
        [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
    ])
    points[:, :3] = points[:, :3] @ rotation.T + offset


class VoxelMapper(Node):
    def __init__(self):
        super().__init__("console_voxel_mapper")
        self.frame = self.declare_parameter("fixed_frame", "map").value
        self.size = self.declare_parameter("voxel_size", .16).value
        self.capacity = self.declare_parameter("max_voxels", 120000).value
        self.scan_limit = self.declare_parameter("max_points_per_scan", 30000).value
        self.tf_wait = self.declare_parameter("tf_wait_sec", .45).value
        hz = self.declare_parameter("publish_hz", 1.).value
        if (not self.frame or not all(math.isfinite(v) and v > 0 for v in
                                      (self.size, self.capacity, self.scan_limit, self.tf_wait, hz))):
            raise ValueError("Mapper requires a fixed frame and positive finite limits")

        self.voxels = OrderedDict()
        self.pending = deque(maxlen=12)
        self.map_stamp = None
        self.last_warning = -math.inf
        self.buffer = Buffer(cache_time=Duration(seconds=10))
        self.listener = TransformListener(self.buffer, self)
        self.publisher = self.create_publisher(PointCloud2, "/map/points", 1)
        self.create_subscription(PointCloud2, "/lidar/points", self.enqueue, qos_profile_sensor_data)
        self.create_timer(.04, self.process_pending)
        self.create_timer(1/hz, self.publish_map)

    def warn(self, message):
        now = time.monotonic()
        if now-self.last_warning > 5.:
            self.get_logger().warning(message)
            self.last_warning = now

    def enqueue(self, msg):
        if not msg.header.frame_id or not (msg.header.stamp.sec or msg.header.stamp.nanosec):
            self.warn("Skipped unstamped scan or scan with missing frame_id")
            return
        if len(self.pending) == self.pending.maxlen:
            self.warn("TF queue full; oldest pending scan dropped")
        self.pending.append((time.monotonic(), msg))

    def integrate(self, msg, transform):
        points = read_xyzi(msg, self.scan_limit)
        if transform is not None:
            apply_transform(points, transform)
        # Exclude coordinates unrepresentable by signed 64-bit voxel indices.
        coords = points[:, :3]/self.size
        valid = np.isfinite(coords).all(axis=1) & (np.abs(coords) < 2**62).all(axis=1)
        if not valid.any():
            return
        cells = np.floor(coords[valid]).astype("<i8")
        keys = cells.reshape(-1, 3).view("V24").ravel()
        unique, first = np.unique(keys, return_index=True)
        # Store compact bytes rather than array views which retain whole scans.
        samples = np.ascontiguousarray(points[valid][first], dtype="<f4").view("V16").ravel()
        for key, sample in zip(unique.tolist(), samples.tolist()):
            self.voxels[key] = sample
            self.voxels.move_to_end(key)
        while len(self.voxels) > self.capacity:
            self.voxels.popitem(last=False)
        stamp = msg.header.stamp
        prev = self.map_stamp
        if prev is None or (stamp.sec,stamp.nanosec) >= (prev.sec,prev.nanosec):
            self.map_stamp = stamp

    def process_pending(self):
        # Nonblocking queries allow TF callbacks to arrive after the sensor callback.
        for _ in range(len(self.pending)):
            queued, msg = self.pending.popleft()
            transform = None
            try:
                if msg.header.frame_id != self.frame:
                    transform = self.buffer.lookup_transform(
                        self.frame, msg.header.frame_id, Time.from_msg(msg.header.stamp)).transform
                self.integrate(msg, transform)
            except TransformException as exc:
                if time.monotonic()-queued < self.tf_wait:
                    self.pending.append((queued, msg))
                else:
                    self.warn(f"Skipped scan without time-matched TF {self.frame} <- {msg.header.frame_id}: {exc}")
            except (ValueError, KeyError, TypeError, OverflowError) as exc:
                self.warn(f"Skipped malformed scan: {exc}")

    def publish_map(self):
        if self.map_stamp is None:
            return
        points = np.frombuffer(b"".join(self.voxels.values()), dtype="<f4").reshape(-1, 4)
        msg = point_cloud(points, self.frame)
        msg.header.stamp = self.map_stamp
        self.publisher.publish(msg)


def main():
    rclpy.init()
    node = VoxelMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
