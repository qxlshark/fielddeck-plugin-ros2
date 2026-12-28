"""Check the optional TF mapper against the local warehouse lidar, without driving."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2


def main():
    if (os.environ.get("ROS_DOMAIN_ID"), os.environ.get("ROS_LOCALHOST_ONLY")) != ("72", "1"):
        raise RuntimeError("Use the local simulation ROS domain 72")
    rclpy.init()
    node = Node("fielddeck_mapping_check")
    received = []
    topic = "/fielddeck/check/map_" + str(os.getpid())
    node.create_subscription(PointCloud2, topic, received.append, qos_profile_sensor_data)
    script = Path(__file__).resolve().parents[1] / "sim" / "mapper.py"
    proc = subprocess.Popen([sys.executable, "-B", str(script), "--ros-args",
                             "-r", "/map/points:=" + topic,
                             "-p", "max_voxels:=1800", "-p", "publish_hz:=2.0"])
    try:
        end = time.monotonic() + 15
        while not received and time.monotonic() < end and proc.poll() is None:
            rclpy.spin_once(node, timeout_sec=.2)
        if not received:
            raise RuntimeError("No registered PointCloud2 received")
        msg = received[0]
        if (msg.header.frame_id != "map" or msg.header.stamp.sec <= 0 or
                msg.width != 1800 or len(msg.data) != msg.row_step * msg.height):
            raise RuntimeError("Invalid fixed frame, voxel capacity, timestamp, or data size")
        print(f"PASS /lidar/points + timestamped TF -> {msg.width} map-frame voxels on an isolated output topic")
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
        proc.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
