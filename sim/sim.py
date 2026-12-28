#!/usr/bin/env python3
"""ROS 2 warehouse simulation. Run with the ROS environment sourced."""

import math
import multiprocessing
import os
from pathlib import Path
import sys
import threading
import time
from array import array
from concurrent.futures import ProcessPoolExecutor

_SIM_DIR = Path(__file__).resolve().parent
_SERVER_DIR = _SIM_DIR.parent / "server"
for _p in (str(_SIM_DIR), str(_SERVER_DIR)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

os.environ.setdefault("ROS_DOMAIN_ID","72")

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix, NavSatStatus, PointCloud2
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from cloud_io import point_cloud
from sim_scan import capture_scan
from sim_video import SimVideo
from sim_world import CAM_Z, HEIGHT, LAT0, LON0, RES, WIDTH, X0, Y0, Warehouse


def yaw_components(yaw):
    return math.sin(yaw/2),math.cos(yaw/2)


def occupancy(values,x0,y0):
    msg=OccupancyGrid()
    msg.header.frame_id="map"
    msg.info.resolution=RES
    msg.info.height,msg.info.width=values.shape
    msg.info.origin.position.x=float(x0)
    msg.info.origin.position.y=float(y0)
    msg.info.origin.orientation.w=1.
    # ROS Humble's int8[] setter accepts array('b'), including unknown cells (-1).
    msg.data=array("b",values.tobytes())
    return msg


class WarehouseNode(Node):
    def __init__(self):
        super().__init__("warehouse_sim")
        self.world=Warehouse()
        self.control_lock=threading.Lock()
        self.x,self.y,self.yaw=0.,0.,0.
        self.pose=(self.x,self.y,self.yaw)
        self.observation=None
        self.vx,self.vy,self.w=0.,0.,0.
        self.command=(0.,0.,0.)
        self.last_command=-math.inf
        self.last_tick=time.monotonic()
        self.waypoints=[]
        self.scan_pose=None
        self.lidar_frame=None
        self.map_frame=None
        self.scan_job=None
        self.scan_worker=ProcessPoolExecutor(max_workers=1,mp_context=multiprocessing.get_context("spawn"))
        self.global_grid=occupancy(self.world.cost,X0,Y0)

        self.lidar_pub=self.create_publisher(PointCloud2,"/lidar/points",1)
        self.map_pub=self.create_publisher(PointCloud2,"/map/points",1)
        self.global_pub=self.create_publisher(OccupancyGrid,"/global_costmap/costmap",1)
        self.local_pub=self.create_publisher(OccupancyGrid,"/local_costmap/costmap",1)
        self.odom_pub=self.create_publisher(Odometry,"/odom",3)
        self.gps_pub=self.create_publisher(NavSatFix,"/fix",1)
        self.transforms=TransformBroadcaster(self)
        self.camera_transform=StaticTransformBroadcaster(self)
        optical=TransformStamped()
        optical.header.stamp=self.get_clock().now().to_msg()
        optical.header.frame_id="base_link"
        optical.child_frame_id="camera_front_optical_frame"
        optical.transform.translation.z=CAM_Z
        q=optical.transform.rotation
        q.x,q.y,q.z,q.w=-.5,.5,-.5,.5
        self.camera_transform.sendTransform(optical)
        self.create_subscription(Twist,"/cmd_vel",self.on_twist,5)
        self.create_subscription(PoseStamped,"/goal_pose",self.on_goal,3)
        self.create_timer(.20,self.scan)
        self.create_timer(.5,self.publish_local)
        self.create_timer(1.,self.publish_maps)
        self.create_timer(.5,self.publish_fix)
        self.video=SimVideo(self,self.world,self.tick)
        self.get_logger().info("Warehouse simulation ready. World frame map; +x east, +y north.")

    def on_twist(self,msg):
        cmd=(msg.linear.x,msg.linear.y,msg.angular.z)
        if not all(math.isfinite(v) for v in cmd):
            return
        with self.control_lock:
            self.waypoints.clear()
            self.command=tuple(max(-cap,min(cap,v)) for v,cap in zip(cmd,(6,6,5)))
            self.last_command=time.monotonic()

    def on_goal(self,msg):
        dest=(msg.pose.position.x,msg.pose.position.y)
        if msg.header.frame_id not in ("","map") or not all(math.isfinite(v) for v in dest):
            return
        route=self.world.route(self.pose[:2],dest)
        with self.control_lock:
            self.command=(0.,0.,0.)
            self.last_command=-math.inf
            self.waypoints=route
        if not route:
            self.get_logger().info("Navigation goal is occupied, outside the grid or unreachable.")

    def tick(self):
        now=time.monotonic()
        dt=min(now-self.last_tick,.12)
        self.last_tick=now
        c,s=math.cos(self.yaw),math.sin(self.yaw)
        with self.control_lock:
            vx,vy,w=self.command if now-self.last_command<.45 else (0.,0.,0.)
            if self.waypoints:
                tx,ty=self.waypoints[0]
                dx,dy=tx-self.x,ty-self.y
                dist=math.hypot(dx,dy)
                if dist<.07:
                    self.waypoints.pop(0)
                else:
                    scale=min(.82,dist*2.8)/dist
                    vx,vy=scale*(dx*c+dy*s),scale*(-dx*s+dy*c)
                    err=(math.atan2(dy,dx)-self.yaw+math.pi)%(2*math.pi)-math.pi
                    w=max(-1.4,min(1.4,err*2.0))
        dx,dy=(vx*c-vy*s)*dt,(vx*s+vy*c)*dt
        steps=max(1,math.ceil(math.hypot(dx,dy)/.065))
        x0,y0=self.x,self.y
        for _ in range(steps):
            if self.world.clear(self.x+dx/steps,self.y):
                self.x+=dx/steps
            if self.world.clear(self.x,self.y+dy/steps):
                self.y+=dy/steps
        self.yaw=(self.yaw+w*dt+math.pi)%(2*math.pi)-math.pi
        ax,ay=(self.x-x0)/max(dt,1e-5),(self.y-y0)/max(dt,1e-5)
        self.vx,self.vy,self.w=ax*c+ay*s,-ax*s+ay*c,w
        self.pose=(self.x,self.y,self.yaw)
        stamp=self.get_clock().now()
        self.observation=(self.pose,stamp.to_msg())
        self.publish_odometry(stamp)
        return self.pose,stamp.nanoseconds

    def publish_odometry(self,stamp):
        msg=Odometry()
        msg.header.stamp=stamp.to_msg()
        msg.header.frame_id,msg.child_frame_id="map","base_link"
        pose=msg.pose.pose
        pose.position.x,pose.position.y=self.x,self.y
        pose.orientation.z,pose.orientation.w=yaw_components(self.yaw)
        twist=msg.twist.twist
        twist.linear.x,twist.linear.y,twist.angular.z=self.vx,self.vy,self.w
        self.odom_pub.publish(msg)
        tf=TransformStamped()
        tf.header=msg.header
        tf.child_frame_id="base_link"
        tf.transform.translation.x,tf.transform.translation.y=self.x,self.y
        tf.transform.rotation=pose.orientation
        self.transforms.sendTransform(tf)

    def scan(self):
        observation=self.observation
        if observation is None:return
        pose,stamp=observation
        completed=self.scan_job is not None and self.scan_job.done()
        if completed:
            body,world=self.scan_job.result()
            self.scan_job=None
            self.scan_pose,capture_stamp=self.scan_request
            self.lidar_frame=point_cloud(np.frombuffer(body,"<f4").reshape(-1,4),"base_link")
            self.lidar_frame.header.stamp=capture_stamp
            if world is not None:self.map_frame=point_cloud(np.frombuffer(world,"<f4").reshape(-1,4),"map")
        if self.scan_job is None and pose!=self.scan_pose:
            self.scan_request=observation
            self.scan_job=self.scan_worker.submit(capture_scan,pose)
        if pose==self.scan_pose:
            self.lidar_frame.header.stamp=stamp
        if self.lidar_frame is not None and (completed or pose==self.scan_pose):
            self.lidar_pub.publish(self.lidar_frame)

    def publish_maps(self):
        stamp=self.get_clock().now().to_msg()
        self.global_grid.header.stamp=stamp
        self.global_pub.publish(self.global_grid)
        if self.map_frame is not None:
            self.map_frame.header.stamp=stamp
            self.map_pub.publish(self.map_frame)

    def publish_local(self):
        # A rolling, map-aligned 8 m cost window, padded with unknown outside the grid.
        i,j=self.world.cell(*self.pose[:2])
        side=80
        x0,y0=i-side//2,j-side//2
        xs,xe=max(0,x0),min(WIDTH,x0+side)
        ys,ye=max(0,y0),min(HEIGHT,y0+side)
        values=np.full((side,side),-1,dtype=np.int8)
        values[ys-y0:ye-y0,xs-x0:xe-x0]=self.world.cost[ys:ye,xs:xe]
        grid=occupancy(values,X0+x0*RES,Y0+y0*RES)
        grid.header.stamp=self.get_clock().now().to_msg()
        self.local_pub.publish(grid)

    def publish_fix(self):
        fix=NavSatFix()
        fix.header.frame_id="base_link"
        fix.header.stamp=self.get_clock().now().to_msg()
        x,y,_=self.pose
        fix.latitude=LAT0+math.degrees(y/6378137)
        fix.longitude=LON0+math.degrees(x/(6378137*math.cos(math.radians(LAT0))))
        fix.altitude=5.
        fix.status.status=NavSatStatus.STATUS_FIX
        fix.status.service=NavSatStatus.SERVICE_GPS
        fix.position_covariance=[.04,0.,0.,0.,.04,0.,0.,0.,.12]
        fix.position_covariance_type=NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.gps_pub.publish(fix)

    def destroy_node(self):
        self.video.close()
        self.scan_worker.shutdown(wait=True,cancel_futures=True)
        return super().destroy_node()


def main():
    rclpy.init()
    node=WarehouseNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=="__main__":
    main()
