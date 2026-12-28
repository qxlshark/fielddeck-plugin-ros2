"""Rotate only the isolated test simulator and log its ROS frames and web TCP counters."""
import argparse
import csv
import os
import re
import subprocess
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


def monitor_sockets(path, port, stop):
    previous = {}
    total = 0
    with open(path, "w", buffering=1) as stream:
        out = csv.writer(stream)
        out.writerow(("server_ms", "tls_bytes_sent", "connections"))
        while not stop.is_set():
            result = subprocess.check_output(
                ["ss", "-tinH", "state", "established", "sport", "=", ":" + str(port)], text=True)
            current = {}
            peer = None
            for line in result.splitlines():
                if not line[:1].isspace():
                    peer = line.split()[-1]
                elif peer:
                    match = re.search(r"\bbytes_sent:(\d+)", line)
                    if match:
                        current[peer] = int(match.group(1))
            for peer, count in current.items():
                total += count - previous.get(peer, 0)
            previous = current
            out.writerow((time.time_ns() / 1e6, total, len(current)))
            stop.wait(.25)


def main():
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("output")
    args.add_argument("topic")
    args.add_argument("--seconds", type=int, default=120)
    args.add_argument("--port", type=int, default=18765)
    opts = args.parse_args()
    if os.getenv("ROS_DOMAIN_ID") != "78" or os.getenv("ROS_LOCALHOST_ONLY") != "1":
        raise SystemExit("Fixture requires the isolated loopback ROS domain 78")
    rclpy.init()
    node = rclpy.create_node("fielddeck_video_measurement")
    command = node.create_publisher(Twist, "/cmd_vel", 1)
    stop = threading.Event()
    sock = threading.Thread(target=monitor_sockets, args=(opts.output + ".tcp.csv", opts.port, stop))
    motion = Twist()
    motion.angular.z = .6
    try:
        deadline = time.monotonic() + 20
        while True:
            consumers = node.get_subscriptions_info_by_topic("/cmd_vel")
            ready = consumers and all(c.node_name == "warehouse_sim" for c in consumers)
            if ready or time.monotonic() >= deadline:
                break
            time.sleep(.1)
        if not ready:
            raise SystemExit("Expected only warehouse_sim to consume fixture commands")
        with open(opts.output + ".ros.csv", "w", buffering=1) as stream:
            out = csv.writer(stream)
            out.writerow(("topic", "capture_ms", "ros_subscriber_ms", "bytes_or_yaw_speed"))
            def observe(msg, topic, value):
                stamp = msg.header.stamp
                out.writerow((topic, stamp.sec * 1000 + stamp.nanosec / 1e6,
                              time.time_ns() / 1e6, value))
            node.create_subscription(CompressedImage, opts.topic,
                                     lambda m: observe(m, opts.topic, len(m.data)), qos_profile_sensor_data)
            node.create_subscription(Odometry, "/odom",
                                     lambda m: observe(m, "/odom", m.twist.twist.angular.z), qos_profile_sensor_data)
            node.create_timer(.05, lambda: command.publish(motion))
            sock.start()
            print("ready", flush=True)
            deadline = time.monotonic() + opts.seconds
            while time.monotonic() < deadline and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=.1)
    finally:
        if rclpy.ok():
            command.publish(Twist())
        stop.set()
        if sock.is_alive():
            sock.join()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
