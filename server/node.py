"""ROS resources are imported only when the plugin starts."""

import logging
import threading
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import PoseStamped, Twist
from sensor_msgs.msg import CompressedImage

from kernel import RequestError
from .ros_data import SENSORS
from .media import MediaHub

LEASE = 0.45
LOG = logging.getLogger('fielddeck.ros2')


class Robot(Node):
    def __init__(self):
        super().__init__('robot_web_console')
        self.lock = threading.Lock()
        self.owner = None
        self.deadline = 0
        self.fault = False
        self.latest = {}
        self.counts = {}
        self.topics = {}
        self.video = MediaHub()
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for key, (name, kind, _) in SENSORS.items():
            subscription = self.create_subscription(kind, name, lambda msg, k=key: self.receive(k, msg), qos)
            self.topics[key] = subscription.topic_name
        self.video.topics['image'] = self.topics['camera']
        self.video_qos = QoSProfile(depth=8, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.video_subscriptions = {}
        for profile, topic in [('lan', '/camera/front/h264'), ('wan', '/camera/front/h264/wan')]:
            self.video.topics[profile] = self.resolve_topic_name(topic)
        self.create_timer(0.2, self.sync_video_subscriptions, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.velocity = self.create_publisher(Twist, '/cmd_vel', 1)
        self.goal = self.create_publisher(PoseStamped, '/goal_pose', 1)
        self.topics.update(cmd=self.velocity.topic_name, goal=self.goal.topic_name)
        self.create_timer(0.05, self.watchdog, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def receive(self, key, msg):
        if key == 'camera':
            self.video.ingest('image', msg)
        with self.lock:
            count = self.counts.get(key, 0) + 1
            self.counts[key] = count
            self.latest[key] = (count, time.monotonic(), msg)

    def sync_video_subscriptions(self):
        with self.video.condition:
            image_ready = self.video.channels['image'].fresh()
            wanted = {profile for profile, codec in self.video.requests.values() if codec=='h264' or not image_ready}
        if 'wan' in wanted and not image_ready and self.count_publishers(self.video.topics['wan']) == 0:
            wanted.add('lan')  # A single native H.264 camera can be transcoded to WAN or JPEG.
        for profile in wanted-self.video_subscriptions.keys():
            self.video_subscriptions[profile] = self.create_subscription(CompressedImage, self.video.topics[profile],
                lambda msg, source=profile: self.video.ingest(source, msg), self.video_qos)
        for profile in self.video_subscriptions.keys()-wanted:
            self.destroy_subscription(self.video_subscriptions.pop(profile))

    def drive(self, owner, x, y, w):
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = x, y, w
        with self.lock:
            if not (x or y or w):
                if self.owner is owner:
                    self.stop_locked()
                return
            if self.fault:
                raise RequestError('unavailable', 'ROS 2 执行器已停止，驾驶已禁用')
            if self.owner is not None and self.owner is not owner and time.monotonic() < self.deadline:
                raise RequestError('busy', '另一客户端正在控制运动')
            self.velocity.publish(msg)
            self.owner = owner
            self.deadline = time.monotonic() + LEASE

    def stop_locked(self):
        self.velocity.publish(Twist())
        self.owner = None

    def stop(self, owner=None):
        with self.lock:
            if owner is None or self.owner is owner:
                self.stop_locked()

    def disable(self):
        # A failed executor no longer runs the steady-clock lease timer.
        # Disable new commands before attempting the final zero publication.
        with self.lock:
            self.fault = True
            try:
                self.stop_locked()
            except Exception:
                LOG.exception('Unable to publish final zero velocity')

    def watchdog(self):
        with self.lock:
            if self.owner is not None and time.monotonic() >= self.deadline:
                self.stop_locked()

    def publish_goal(self, owner, x, y):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = x, y
        msg.pose.orientation.w = 1.
        with self.lock:
            if self.fault:
                raise RequestError('unavailable', 'ROS 2 执行器已停止，导航已禁用')
            if self.owner is not None and self.owner is not owner:
                raise RequestError('busy', '另一客户端正在控制运动')
            if self.owner is owner:
                self.stop_locked()
            self.goal.publish(msg)


class Runtime:
    """Own the ROS context and one executor, independent of browser lifetimes."""

    def __init__(self, extra, on_fault):
        rclpy.init(args=extra, signal_handler_options=SignalHandlerOptions.NO)
        self.closing = False
        self.on_fault = on_fault
        self.robot = self.executor = None
        try:
            self.robot = Robot()
            self.executor = SingleThreadedExecutor()
            self.executor.add_node(self.robot)
            self.thread = threading.Thread(target=self.spin, name='ros2', daemon=True)
            self.thread.start()
        except Exception:
            if self.executor:
                self.executor.shutdown()
            if self.robot:
                self.robot.destroy_node()
            rclpy.shutdown()
            raise

    def spin(self):
        try:
            self.executor.spin()
        except Exception:
            LOG.exception('ROS 2 executor failed')
        finally:
            if not self.closing:
                self.robot.disable()
                self.on_fault()

    async def shutdown(self):
        self.closing = True
        self.robot.disable()
        try:
            await self.robot.video.shutdown()
        finally:
            self.executor.shutdown()
            self.thread.join()
            self.robot.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
