"""Pose-synchronous 60 Hz capture. H.264 access units stay binary in ROS."""

import io
import os
import threading
import time
from array import array
from concurrent.futures import ThreadPoolExecutor

import rclpy
from builtin_interfaces.msg import Time
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import UInt64MultiArray

from gpu_camera import GpuCamera
from sim_camera import FrontCamera


def message(payload, codec, capture_ns):
    msg=CompressedImage()
    msg.header.frame_id="camera_front_optical_frame"
    sec,ns=divmod(capture_ns,1_000_000_000)
    msg.header.stamp=Time(sec=sec,nanosec=ns)
    msg.format=codec
    # ROS sequence setters can validate ordinary bytes one Python integer at a time.
    msg.data=array("B",payload)
    return msg


def encode_preview(image):
    buf=io.BytesIO()
    image.save(buf,format="JPEG",quality=82,subsampling=1)
    return buf.getvalue()


class SimVideo:
    def __init__(self,node,world,advance):
        self.node,self.world,self.advance=node,world,advance
        self.uncapped=os.environ.get("FIELDDECK_BENCH_UNCAPPED")=="1"
        if self.uncapped:
            if os.environ.get("ROS_DOMAIN_ID","0") in ("0","72") or os.environ.get("ROS_LOCALHOST_ONLY")!="1":
                raise ValueError("Uncapped capture requires a separate localhost-only benchmark ROS domain")
            node.get_logger().info("Benchmark: LAN camera capture is unpaced while a LAN subscriber is connected")
        self.bench_stats=(node.create_publisher(UInt64MultiArray,"/camera/front/bench_stats",1)
                          if self.uncapped else None)
        self.lan_draws=self.lan_published=self.lan_bytes=0
        self.stop=threading.Event()
        qos=QoSProfile(depth=2,reliability=ReliabilityPolicy.BEST_EFFORT)
        self.video=[node.create_publisher(CompressedImage,topic,qos)
                    for topic in ("/camera/front/h264","/camera/front/h264/wan")]
        self.jpeg=node.create_publisher(CompressedImage,"/camera/front/image_raw/compressed",1)
        self.thread=threading.Thread(target=self.run,name="warehouse-camera",daemon=True)
        self.thread.start()

    def publish_encoded(self,camera,profile,encoder_stop):
        while not self.stop.is_set() and not encoder_stop.is_set() and rclpy.ok():
            packet=camera.pull(profile,40)
            if packet and rclpy.ok() and not self.stop.is_set():
                stamp,data=packet
                self.video[profile].publish(message(data,"h264",stamp))
                if self.uncapped and profile==0:
                    self.lan_published+=1
                    self.lan_bytes+=len(data)

    def run(self):
        gpu=None
        threads=[]
        encoder_stop=threading.Event()
        cpu=None
        preview_job=None
        jpeg_bytes=None
        preview_pose=None
        wanted=(False,False,False)
        cycle=0
        try:
            try:
                gpu=GpuCamera(self.world)
                for profile in (0,1):
                    t=threading.Thread(target=self.publish_encoded,args=(gpu,profile,encoder_stop),
                                       name=f"nvenc-output-{profile}",daemon=True)
                    t.start()
                    threads.append(t)
            except (OSError,RuntimeError) as exc:
                self.node.get_logger().warning(f"GPU camera unavailable; JPEG compatibility mode: {exc}")
            with ThreadPoolExecutor(max_workers=1,thread_name_prefix="jpeg-camera") as worker:
                deadline=time.monotonic()
                demand_due=wan_due=jpeg_due=stats_due=deadline
                while not self.stop.is_set() and rclpy.ok():
                    # One actual dynamics update, one capture pose, one ROS/TF stamp.
                    pose,stamp=self.advance()
                    now=time.monotonic()
                    if now>=demand_due:
                        wanted=tuple(p.get_subscription_count()>0 for p in (*self.video,self.jpeg))
                        demand_due=now+.2
                    if self.bench_stats is not None and now>=stats_due:
                        stats=UInt64MultiArray()
                        stats.data=[time.monotonic_ns(),self.lan_draws,self.lan_published,self.lan_bytes]
                        self.bench_stats.publish(stats)
                        stats_due=now+.5
                    lan,wan,jpeg=wanted
                    # The auxiliary profiles keep independent wall-clock rates under test load.
                    wan=wan and (now>=wan_due if self.uncapped else cycle%2==0)
                    jpeg=jpeg and (now>=jpeg_due if self.uncapped else cycle%12==0)
                    if wan:wan_due=max(wan_due+1/30,now)
                    if jpeg:jpeg_due=max(jpeg_due+.2,now)
                    if preview_job is not None and preview_job.done():
                        jpeg_bytes=preview_job.result()
                        preview_pose,preview_stamp=request
                        preview_job=None
                        self.jpeg.publish(message(jpeg_bytes,"jpeg",preview_stamp))
                    if gpu is not None:
                        fresh=jpeg and pose!=preview_pose and preview_job is None
                        if lan or wan or fresh:
                            try:
                                preview=gpu.draw(pose,stamp,lan=lan,wan=wan,jpeg=fresh)
                                if self.uncapped and lan:self.lan_draws+=1
                                if preview is not None:
                                    request=pose,stamp
                                    preview_job=worker.submit(encode_preview,preview)
                            except RuntimeError as exc:
                                self.node.get_logger().error(f"GPU encoding stopped; switching to JPEG: {exc}")
                                encoder_stop.set()
                                for t in threads:t.join()
                                threads.clear()
                                gpu.close()
                                gpu=None
                    if jpeg:
                        if pose==preview_pose and jpeg_bytes:
                            self.jpeg.publish(message(jpeg_bytes,"jpeg",stamp))
                        elif gpu is None and preview_job is None:
                            if cpu is None:cpu=FrontCamera(self.world)
                            request=pose,stamp
                            preview_job=worker.submit(cpu.jpeg,*pose)
                    cycle+=1
                    if self.uncapped and gpu is not None and lan:
                        deadline=time.monotonic()
                        continue
                    deadline+=1/60
                    now=time.monotonic()
                    if now-deadline>.1:deadline=now
                    self.stop.wait(max(0.,deadline-now))
        except Exception as exc:
            if rclpy.ok() and not self.stop.is_set():
                self.node.get_logger().error(f"Simulation pose/camera clock stopped: {exc}")
        finally:
            encoder_stop.set()
            for t in threads:t.join()
            if gpu:gpu.close()

    def close(self):
        self.stop.set()
        self.thread.join()
