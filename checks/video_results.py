"""Join the PC render timestamps to the independent ROS/TCP probes from the same run."""
import argparse
import csv
import json
import statistics
from pathlib import Path


def rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def quantiles(values):
    if not values:
        return {}
    ordered = sorted(values)
    def percentile(q):
        index = q * (len(ordered)-1)
        low = int(index)
        return round(ordered[low] + (index-low)*(ordered[min(low+1,len(ordered)-1)]-ordered[low]),2)
    return {name:percentile(q) for name,q in (("p50", .5), ("p95", .95), ("p99", .99), ("max", 1))}


def summarize(root, name):
    data = json.loads((root / (name + ".json")).read_text())
    probe = "before" if name.startswith("before-") else name
    ros, tcp = [rows(root / (probe + suffix)) for suffix in (".ros.csv", ".tcp.csv")]
    frames = data["frames"]
    duration, offset = data["duration"], data["offset"]
    start, end = data["start"] + offset, data["end"] + offset
    assert frames and data["panes"] == 4 and not data["errors"]
    in_window = [r for r in ros if start <= float(r["ros_subscriber_ms"]) < end]
    yaw = [float(r["bytes_or_yaw_speed"]) for r in in_window if r["topic"] == "/odom"]
    assert yaw and min(yaw) > .59 and max(yaw) < .61, "Test motion was interrupted"
    camera = [r for r in in_window if r["topic"] != "/odom"]
    stamps = {round(float(r["capture_ms"]) * 100):float(r["ros_subscriber_ms"])
              for r in ros if r["topic"] != "/odom"}
    matched = [(f, stamps[round(f["captureMs"] * 100)]) for f in frames
               if round(f["captureMs"] * 100) in stamps]
    pairs = [(float(r["server_ms"]), int(r["tls_bytes_sent"])) for r in tcp]
    selected = [(t,b) for t,b in pairs if start <= t <= end]
    assert selected and all(b >= a for (_,a),(_,b) in zip(selected,selected[1:])), "TCP socket set changed"
    t0, b0 = selected[0]
    t1, b1 = selected[-1]
    assert (t1-t0)/1000 > duration-.8, "Incomplete TCP sampling window"
    mbps = 8 / 1e6 / duration
    f = frames[0]
    return {
        "size": [f["width"],f["height"]], "codec": sorted({r["codec"] for r in frames}),
        "profiles": sorted({r.get("profile","original") for r in frames}),
        "seconds": round(duration,3), "painted":len(frames), "received":len(data["rx"]),
        "ros_fps":round(len(camera)/duration,2), "received_fps":round(len(data["rx"])/duration,2),
        "decoded_fps":round(len(data["decoded"])/duration,2) if "decoded" in data else None,
        "painted_fps":round(len(frames)/duration,2),
        "ros_payload_mbps":round(sum(int(r["bytes_or_yaw_speed"]) for r in camera)*mbps,3),
        "camera_wire_message_mbps":round(sum(b for _,b in data["rx"])*mbps,3),
        "total_tls_mbps":round((b1-b0)*8/(t1-t0)/1000,3),
        "capture_to_ros_ms":quantiles([float(r["ros_subscriber_ms"])-float(r["capture_ms"]) for r in camera]),
        "capture_to_gateway_ms":quantiles([r["gatewayIngressMs"]-r["captureMs"] for r in frames if "gatewayIngressMs" in r]),
        "matched_ros_to_browser_receive_ms":quantiles([r["receiveMs"]+offset-t for r,t in matched]),
        "matched_ros_frames":len(matched),
        "browser_receive_to_submit_ms":quantiles([r["presentMs"]-r["receiveMs"] for r in frames]),
        "capture_to_browser_submit_ms":quantiles([r["presentMs"]+offset-r["captureMs"] for r in frames]),
        "present_gap_ms":quantiles([b["presentMs"]-a["presentMs"] for a,b in zip(frames,frames[1:])]),
        "video_ws_roundtrip_ms":quantiles([r["networkRttMs"] for r in frames if r.get("networkRttMs") is not None]),
        "calibration_min_rtt_ms":[round(data[k][0]["rtt"],3) for k in ("calibrationStart","calibrationEnd")],
        "offset_start_end_ms":[round(data[k][0]["offset"],3) for k in ("calibrationStart","calibrationEnd")],
        "median_speed_rad_s": statistics.median(yaw),
    }


if __name__ == "__main__":
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument("directory",type=Path)
    cli.add_argument("runs",nargs="+")
    args=cli.parse_args()
    result={name:summarize(args.directory,name) for name in args.runs}
    print(json.dumps(result,indent=2))
