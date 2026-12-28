#!/usr/bin/env python3
"""Timed GPU/NVENC bench with continuously moving poses, independent of any ROS domain."""
import argparse
import json
import math
import os
import signal
import statistics
import subprocess
import sys
import time
import uuid
from pathlib import Path

PLUGIN_ROOT = Path(__file__).resolve().parents[1]
for _p in (str(PLUGIN_ROOT / "sim"), str(PLUGIN_ROOT / "server")):
    if _p not in sys.path:
        sys.path.insert(0, _p)
from gpu_camera import GpuCamera
from sim_world import Warehouse


def ros_bench(args):
    """Start a separate local simulation. Motion is remapped to a per-run private topic."""
    domain=int(os.environ.get("ROS_DOMAIN_ID","96"))
    if domain in (0,72) or os.environ.get("ROS_LOCALHOST_ONLY","1")!="1":
        raise SystemExit("The capture bench requires a separate loopback-only simulation domain")
    os.environ.update(ROS_DOMAIN_ID=str(domain),ROS_LOCALHOST_ONLY="1")
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import UInt64MultiArray
    from rclpy.qos import qos_profile_sensor_data
    ns="/fielddeck_bench_"+uuid.uuid4().hex[:10]
    channels={"lan":"/camera/front/h264","wan":"/camera/front/h264/wan",
              "jpeg":"/camera/front/image_raw/compressed","odom":"/odom"}
    uncapped=os.environ.get("FIELDDECK_BENCH_UNCAPPED")=="1"
    if uncapped:channels={k:channels[k] for k in ("lan","odom")}
    remaps=["--ros-args","-r","/cmd_vel:="+ns+"/twist","-r","/goal_pose:="+ns+"/goal"]
    for key,topic in channels.items():remaps+=["-r",topic+":="+ns+"/"+key]
    remaps+=["-r","/camera/front/bench_stats:="+ns+"/stats"]
    rclpy.init()
    node=rclpy.create_node("source_capture_bench")
    data={key:[] for key in channels}
    counters=[]
    keyframes={"lan":[],"wan":[]}
    clip=[]
    save_after=None
    first_stamp=None
    motion=node.create_publisher(Twist,ns+"/twist",1)
    def ingest(key,msg):
        nonlocal first_stamp
        stamp=msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        arrival=time.time_ns()
        if key=="odom":
            value=msg.pose.pose.position.x
        else:
            value=len(msg.data)
            if key in keyframes:
                packet=msg.data.tobytes()
                units=[]
                i=packet.find(b"\0\0\1")
                while i>=0 and i+3<len(packet):
                    units.append(packet[i+3]&31)
                    i=packet.find(b"\0\0\1",i+4)
                if 5 in units:
                    if not {7,8}.issubset(units):
                        raise RuntimeError("IDR is missing the SPS/PPS needed for late join")
                    keyframes[key].append(stamp)
                if key=="lan" and args.annex_b and save_after is not None and stamp>=save_after:
                    if first_stamp is None and 5 in units:first_stamp=stamp
                    if first_stamp is not None and stamp-first_stamp<3_000_000_000:clip.append(packet)
        data[key].append((stamp,arrival,value))
    subscriptions=[node.create_subscription(Odometry if k=="odom" else CompressedImage,ns+"/"+k,
                   lambda msg,key=k:ingest(key,msg),qos_profile_sensor_data) for k in channels]
    if uncapped:
        subscriptions.append(node.create_subscription(UInt64MultiArray,ns+"/stats",
                             lambda msg:counters.append((time.time_ns(),list(msg.data))),1))
    proc=subprocess.Popen([sys.executable,str(PLUGIN_ROOT/"sim/sim.py"),*remaps])
    try:
        timeout=time.monotonic()+20
        while min(map(len,data.values()))<4:
            if proc.poll() is not None or time.monotonic()>timeout:
                raise RuntimeError("Timed out waiting for the isolated camera streams")
            rclpy.spin_once(node,timeout_sec=.05)
        start=time.monotonic()
        next_cmd=start
        warm=3.
        save_after=time.time_ns()+1_000_000_000
        while time.monotonic()-start<args.seconds+warm:
            t=time.monotonic()
            if t>=next_cmd:
                cmd=Twist()
                cmd.linear.x=.22
                cmd.angular.z=.13*math.cos((t-start)*.4)
                motion.publish(cmd)
                next_cmd=t+.1
            rclpy.spin_once(node,timeout_sec=.01)
        end=time.time_ns()
        begin=end-int(args.seconds*1e9)
        samples={k:[s for s in seq if begin<=s[1]<end] for k,seq in data.items()}
        pose_times={p[0]//1000 for p in data["odom"]}
        summary={"mode":"ros-uncapped" if uncapped else "ros-60hz","seconds":args.seconds,"streams":{}}
        for k,seq in samples.items():
            if not seq:raise RuntimeError(f"No samples from {k}")
            delays=sorted((s[1]-s[0])/1e6 for s in seq)
            hz=(len(seq)-1)*1e9/(seq[-1][0]-seq[0][0])
            gaps=sorted((b[0]-a[0])/1e6 for a,b in zip(seq,seq[1:]))
            buckets=[sum(begin+i*1e9<=s[1]<begin+(i+1)*1e9 for s in seq) for i in range(int(args.seconds))]
            measured={"frames":len(seq),"capture_hz":hz,"arrival_hz":len(seq)/args.seconds,
                      "max_one_second_hz":max(buckets),"gap_p50_ms":statistics.median(gaps),
                      "gap_p95_ms":gaps[int(.95*len(gaps))],"latency_p50_ms":statistics.median(delays),
                      "latency_p95_ms":delays[int(.95*len(delays))]}
            summary["streams"][k]=measured
            print(f"{k}: {len(seq)} samples, capture {hz:.2f} Hz, arrival {len(seq)/args.seconds:.2f} Hz, "
                  f"capture gap p95 {gaps[int(.95*len(gaps))]:.2f} ms, "
                  f"latency median {statistics.median(delays):.2f} / p95 {delays[int(.95*len(delays))]:.2f} ms")
            if k in keyframes:
                hits=sum(s[0]//1000 in pose_times for s in seq)
                idrs=sum(seq[0][0]<=stamp<=seq[-1][0] for stamp in keyframes[k])
                measured["mbps"]=8*sum(s[2] for s in seq)/args.seconds/1e6
                print(f"  pose stamps matched {hits}/{len(seq)}; IDR+SPS/PPS={idrs}; "
                      f"bitrate={8*sum(s[2] for s in seq)/args.seconds/1e6:.2f} Mbps")
                if hits<.96*len(seq) or not keyframes[k]:raise RuntimeError("Video capture/pose contract failed")
        odom=samples["odom"]
        summary["distinct_poses"]=len(set(s[2] for s in odom))
        print(f"distinct measured robot positions {len(set(s[2] for s in odom))}/{len(odom)}, "
              f"displacement along x={odom[-1][2]-odom[0][2]:.3f} m")
        if len(set(s[2] for s in odom))<.95*len(odom):raise RuntimeError("Camera bench trajectory is stationary")
        if uncapped:
            steady=[c for arrival,c in counters if begin<=arrival<end]
            if len(steady)<3:raise RuntimeError("Missing source-side benchmark counters")
            a,b=steady[0],steady[-1]
            dt=(b[0]-a[0])*1e-9
            summary["publisher"]={"seconds":dt,"submitted_frames":b[1]-a[1],
                "published_frames":b[2]-a[2],"render_submit_hz":(b[1]-a[1])/dt,
                "actual_publish_hz":(b[2]-a[2])/dt,"mbps":8*(b[3]-a[3])/dt/1e6}
            print("Unpaced source counters:",json.dumps(summary["publisher"]))
        if args.summary:args.summary.write_text(json.dumps(summary,indent=2),encoding="utf-8")
        if args.annex_b:
            if len(clip)<150:raise RuntimeError("Missing full three-second H.264 recording")
            args.annex_b.write_bytes(b"".join(clip))
            print(f"Saved {len(clip)} consecutive 1080p AUs starting at an IDR to {args.annex_b}")
    finally:
        motion.publish(Twist())
        proc.send_signal(signal.SIGINT)
        try:proc.wait(timeout=5)
        except subprocess.TimeoutExpired:proc.kill();proc.wait()
        node.destroy_node()
        rclpy.shutdown()


def render_only(args):
    if os.environ.get("FIELDDECK_BENCH_UNCAPPED")!="1":
        raise SystemExit("--render-only requires FIELDDECK_BENCH_UNCAPPED=1")
    camera=GpuCamera(Warehouse())
    samples=[]
    warm=2.
    start=time.perf_counter()
    try:
        while True:
            before=time.perf_counter()
            t=before-start
            if t>=warm+args.seconds:break
            pose=(1.4+1.3*math.sin(t*.62),.38*math.sin(t*.8),.27*math.sin(t*1.2))
            camera.draw(pose,time.time_ns(),lan=False,wan=False,finish=True)
            after=time.perf_counter()
            if t>=warm:samples.append((after-start-warm,(after-before)*1000))
    finally:camera.close()
    gaps=sorted(gap for _,gap in samples)
    buckets=[sum(i<=t<i+1 for t,_ in samples) for i in range(int(args.seconds))]
    result={"mode":"gpu-completed-uncapped","width":1920,"height":1080,"seconds":args.seconds,
            "frames":len(samples),"hz":len(samples)/args.seconds,"max_one_second_hz":max(buckets),
            "draw_finish_ms_p50":statistics.median(gaps),"draw_finish_ms_p95":gaps[int(.95*len(gaps))]}
    print(json.dumps(result))
    if args.summary:args.summary.write_text(json.dumps(result,indent=2),encoding="utf-8")


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--seconds",type=float,default=12)
    cli.add_argument("--preview",type=Path)
    cli.add_argument("--ros",action="store_true",help="launch and measure an isolated ROS simulator")
    cli.add_argument("--annex-b",type=Path,help="save a three-second moving LAN bitstream during --ros")
    cli.add_argument("--render-only",action="store_true",help="time completed GPU draws without readback or encoding")
    cli.add_argument("--summary",type=Path,help="save structured metrics for --ros or --render-only")
    args=cli.parse_args()
    if not math.isfinite(args.seconds) or args.seconds<3:
        cli.error("--seconds must be at least three finite seconds")
    if args.annex_b and not args.ros:cli.error("--annex-b requires --ros")
    if args.render_only:
        if args.ros:cli.error("--render-only and --ros are independent measurements")
        render_only(args)
        return
    if args.ros:
        ros_bench(args)
        return
    camera=GpuCamera(Warehouse())
    t0=time.perf_counter()
    start_stamp=time.time_ns()
    times=[]
    stamps=[[],[]]
    sizes=[0,0]
    misses=0
    captures={}
    delays=[[],[]]
    def drain():
        for profile in (0,1):
            while True:
                pkt=camera.pull(profile)
                if pkt is None:break
                stamp,data=pkt
                stamps[profile].append(stamp)
                sizes[profile]+=len(data)
                source=captures.get(stamp//1000)
                if source is not None: delays[profile].append(1000*(time.perf_counter()-source))
    try:
        frame=0
        while True:
            now=time.perf_counter()
            elapsed=now-t0
            if elapsed>=args.seconds:break
            due=t0+(frame+1)/60
            stamp=start_stamp+round(elapsed*1e9)
            pose=(1.4+1.3*math.sin(elapsed*.62),.38*math.sin(elapsed*.8),.27*math.sin(elapsed*1.2))
            captures[stamp//1000]=now
            preview=camera.draw(pose,stamp,lan=True,wan=frame%2==0,jpeg=frame==0 and bool(args.preview))
            times.append(1000*(time.perf_counter()-now))
            if preview is not None:preview.save(args.preview)
            drain()
            frame+=1
            if due>time.perf_counter():time.sleep(due-time.perf_counter())
            else:misses+=1
        deadline=time.monotonic()+.5
        while time.monotonic()<deadline:
            drain();time.sleep(.003)
    finally:camera.close()
    timing=sorted(times)
    print(f"dynamic poses={len(times)}, actual source={len(times)/args.seconds:.2f} Hz, "
          f"draw/readback/push median={statistics.median(times):.2f} ms p95={timing[int(len(times)*.95)]:.2f} ms")
    for i,name in enumerate(("LAN","WAN")):
        pts=stamps[i]
        print(f"{name}: {len(pts)} access units / {args.seconds}s; distinct capture stamps={len(set(pts))}; "
              f"bitrate={8*sizes[i]/args.seconds/1e6:.2f} Mbps; "
              f"first offset from capture clock={(pts[0]-start_stamp) if pts else None} ns; "
              f"capture-to-pull median={statistics.median(delays[i]) if delays[i] else None} ms")
    if not all(stamps):raise SystemExit("Missing hardware-encoded output")


if __name__=="__main__":main()
