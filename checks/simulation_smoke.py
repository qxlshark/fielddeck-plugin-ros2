#!/usr/bin/env python3
"""Exercise a running local Fielddeck warehouse simulation over its HTTPS API."""

import argparse
import asyncio
import base64
import getpass
import math
import os
import ssl
import sys
import time
from pathlib import Path

import aiohttp

_FIELDDECK_DIR = os.environ.get("FIELDDECK_DIR")
if _FIELDDECK_DIR:
    _fd_checks = str(Path(_FIELDDECK_DIR).resolve() / "checks")
    if _fd_checks not in sys.path:
        sys.path.insert(0, _fd_checks)
try:
    from session import login
except ImportError:
    async def login(client, base, password):
        origin = base.rstrip('/')
        headers = {'Origin': origin, 'X-Fielddeck': '1'}
        async with client.post(origin + '/api/login', headers=headers,
                               json={'username': 'bench', 'password': password}) as r:
            assert r.status == 200, f'login HTTP {r.status}'
            assert not (await r.json())['changeRequired']
            cookie = r.cookies['__Host-fielddeck']
            return {**headers, 'Cookie': '__Host-fielddeck=' + cookie.value}


SENSORS = {"lidar", "map3d", "globalCost", "localCost", "camera", "gps", "odom"}


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def check_simulation(info, domain):
    ros = info.get("extensions", {}).get("ros2", {})
    require(ros.get("mode") == "simulation" and ros.get("domain") == domain and not ros.get("fault"),
            f"Aborted: a healthy simulation on ROS_DOMAIN_ID {domain} is required")
    require("ros2.drive" in info.get("plugins", {}).get("ros2", []),
            "Aborted: the temporary test account needs ros2.drive")


async def receive(ws, predicate, timeout=5):
    async def matching():
        while True:
            msg = await ws.receive_json()
            if predicate(msg):
                return msg
            if msg.get("op") == "error":
                raise RuntimeError(f"{msg.get('request')} failed: {msg.get('code')}")
    return await asyncio.wait_for(matching(), timeout)


async def op(ws, name, **fields):
    await ws.send_json({"op": name, **fields})


async def expect(ws, name):
    return await receive(ws, lambda msg: msg.get("op") == name)


async def odom(ws, test=lambda _: True, timeout=5):
    def match(msg):
        return msg.get("op") == "sample" and msg.get("key") == "odom" and test(msg["data"])
    return (await receive(ws, match, timeout))["data"]


async def samples(ws):
    await op(ws, "subscribe", keys=sorted(SENSORS))
    seen = {}
    deadline = time.monotonic() + 25
    while seen.keys() != SENSORS:
        msg = await receive(ws, lambda m: m.get("op") == "sample",
                            max(.1, deadline-time.monotonic()))
        seen[msg["key"]] = msg["data"]
    for name, data in seen.items():
        require(data.get("frame") and data.get("stamp", 0) > 0, f"{name} lacks header")
    for name in ("lidar", "map3d"):
        data = seen[name]
        require(data["total"] >= len(data["points"]) > 0 and
                all(len(p) == 4 and all(math.isfinite(v) for v in p) for p in data["points"]),
                f"Malformed {name}")
    for name in ("globalCost", "localCost"):
        data = seen[name]
        require(len(data["cells"]) == data["width"] * data["height"] > 0 and data["resolution"] > 0
                and all(-1 <= v <= 100 for v in data["cells"]), f"Malformed {name}")
    prefix, body = seen["camera"]["src"].split(",", 1)
    jpeg = base64.b64decode(body, validate=True)
    require(prefix == "data:image/jpeg;base64" and jpeg[:2] == b"\xff\xd8" and jpeg[-2:] == b"\xff\xd9",
            "Camera did not produce a JPEG")
    fix = seen["gps"]
    require(fix["status"] >= 0 and abs(fix["lat"]) <= 90 and abs(fix["lon"]) <= 180, "Invalid GNSS fix")
    await op(ws, "subscribe", keys=["odom"])
    print("PASS seven ROS sensor streams, including both clouds, both grids, JPEG, GNSS and odometry")
    return seen["globalCost"]


async def files_and_bash(ws):
    dirs = ["/"]
    chosen = None
    for _ in range(20):
        require(dirs, "No supported text file in configured file root")
        path = dirs.pop(0)
        await op(ws, "files", path=path, id="smoke-files")
        listing = await expect(ws, "files")
        for entry in listing["entries"]:
            if entry["type"] == "dir" and not entry["name"].startswith("."):
                dirs.append(entry["path"])
            if (entry["type"] == "file" and entry["name"].lower().endswith((".md",".txt",".py",".yaml"))
                    and entry["size"] > 0):
                chosen = entry["path"]
                break
        if chosen:
            break
    require(chosen, "No previewable text file found")
    await op(ws, "read", path=chosen, id="smoke-preview")
    data = await expect(ws, "read")
    require(data["path"] == chosen and len(data["text"]) > 0, "File preview returned no text")

    terminal = "smoke-bash"
    await op(ws, "pty-open", id=terminal, rows=20, cols=80)
    await expect(ws, "pty-open")
    await op(ws, "pty-resize", id=terminal, rows=30, cols=96)
    # The expected expanded strings do not occur in the echoed command.
    await op(ws, "pty-input", id=terminal, data="printf 'SHELL_RESULT_%d\\n' \"$((6 * 7))\"; stty size; exit 0\r")
    output = ""
    deadline = time.monotonic() + 10
    while True:
        msg = await receive(ws, lambda m: m.get("id") == terminal and
                            m.get("op") in ("pty-data","pty-exit"), max(.1, deadline-time.monotonic()))
        if msg["op"] == "pty-exit":
            require(msg["code"] == 0, "Bash exited unsuccessfully")
            break
        output += msg["data"]
    require("SHELL_RESULT_42" in output and "30 96" in output, "Bash command or PTY resize failed")
    print("PASS file listing, UTF-8 preview, interactive Bash arithmetic, terminal resize and exit")


def clear_direction(grid, start):
    x0,y0,angle = grid["origin"]
    res = grid["resolution"]
    width,height = grid["width"],grid["height"]
    for turn in (0, math.pi/2, -math.pi/2, math.pi):
        angle_world = start["yaw"] + turn
        dx,dy = math.cos(angle_world),math.sin(angle_world)
        for step in range(1, 16):
            x = start["x"] + dx*step*.04-x0
            y = start["y"] + dy*step*.04-y0
            i = math.floor((x*math.cos(angle)+y*math.sin(angle))/res)
            j = math.floor((-x*math.sin(angle)+y*math.cos(angle))/res)
            if not (0 <= i < width and 0 <= j < height and 0 <= grid["cells"][j*width+i] < 35):
                break
        else:
            return dx,dy
    raise RuntimeError("No clear 0.6 m test segment beside starting pose")


async def drive(ws, wx, wy, yaw, w=0.):
    c,s = math.cos(yaw),math.sin(yaw)
    await op(ws, "cmd", x=wx*c+wy*s, y=-wx*s+wy*c, w=w)


def position(pose):
    return pose["x"],pose["y"]


async def restore(ws, start):
    deadline = time.monotonic() + 10
    while time.monotonic() < deadline:
        pose = await odom(ws)
        dx,dy = start["x"]-pose["x"],start["y"]-pose["y"]
        da = (start["yaw"]-pose["yaw"]+math.pi)%(2*math.pi)-math.pi
        dist = math.hypot(dx,dy)
        if dist < .015 and abs(da) < .018:
            await drive(ws,0,0,0)
            return
        gain = min(3, .5/max(.001,dist))
        await drive(ws,gain*dx,gain*dy,pose["yaw"],max(-1.8,min(1.8,3*da)))
    raise RuntimeError("Could not return simulator to its original pose")


async def motion(first, second, grid):
    start = await odom(first, lambda p: abs(p["vx"])+abs(p["vy"])+abs(p["w"]) < .015)
    dx,dy = clear_direction(grid, start)
    await drive(first,dx*.30,dy*.30,start["yaw"])
    await odom(first,lambda p: math.hypot(p["vx"],p["vy"]) > .22)
    # This second operator asks for the same direction while the first lease is active.
    await drive(first,dx*.30,dy*.30,start["yaw"])
    await drive(second,dx*.20,dy*.20,start["yaw"])
    busy = await expect(second, "error")
    require(busy.get("code") == "busy" and busy.get("request") == "cmd", "Motion lease was not exclusive")
    moved = await odom(first, lambda p: math.dist(position(start),position(p)) > .025)
    stopped = await odom(first, lambda p: p["stamp"] > moved["stamp"] and math.hypot(p["vx"],p["vy"]) < .005)
    stable = await odom(first, lambda p: p["stamp"] > stopped["stamp"]+.22)
    require(math.dist(position(stopped),position(stable)) < .01, "Motion persisted after timeout")
    await drive(second,dx*.20,dy*.20,start["yaw"])
    await odom(first, lambda p: p["stamp"] > stable["stamp"] and math.hypot(p["vx"],p["vy"]) > .15)
    await drive(second,0,0,0)
    await odom(first,lambda p: math.hypot(p["vx"],p["vy"]) < .005)
    print(f"PASS cmd_vel -> odometry ({math.dist(position(start),position(stopped)):.3f} m), "
          "exclusive control, timeout stop and lease transfer")

    goal = (start["x"]+dx*.45, start["y"]+dy*.45)
    await op(first, "goal", x=goal[0], y=goal[1])
    await expect(first, "goal")
    arrived = await odom(first, lambda p: math.dist(position(p),goal) < .08, timeout=8)
    await op(first,"stop")
    await expect(first,"stop")
    await restore(first, start)
    print(f"PASS goal_pose -> odometry (goal error {math.dist(position(arrived),goal):.3f} m); "
          "original pose restored")


async def run(port, cert, password, domain):
    origin = f"https://127.0.0.1:{port}"
    tls = ssl.create_default_context(cafile=str(cert.expanduser()))
    async with aiohttp.ClientSession(connector=aiohttp.TCPConnector(ssl=tls),
                                     cookie_jar=aiohttp.DummyCookieJar()) as session:
        async with session.get(origin+"/api/health", timeout=8) as response:
            require(response.status == 401, "Unauthenticated health request was not rejected")
        headers = await login(session, origin, password)
        async with session.get(origin+"/api/health", headers=headers, timeout=8) as response:
            response.raise_for_status()
            health = await response.json()
            require(health.get("ok") is True,"Health endpoint reported failure")
            check_simulation(health, domain)
        connect = lambda: session.ws_connect(origin+"/ws", headers=headers, max_msg_size=8*1024*1024)
        async with connect() as first, connect() as second:
            for ws in (first,second):
                check_simulation(await expect(ws,"hello"), domain)
            print("PASS simulation/domain guard, unauthenticated access rejection and both authenticated clients")
            grid = await samples(first)
            plugins = health["plugins"]
            if "files.read" in plugins.get("files", ()) and "terminal.run" in plugins.get("terminal", ()):
                await files_and_bash(second)
            else:
                print("SKIP combined file/Bash check: optional plugins unavailable to this test account")
            try:
                await motion(first,second,grid)
            finally:
                await op(first,"stop")
                await expect(first,"stop")


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--port", type=int, default=8765)
    cli.add_argument("--domain", type=int, default=os.getenv("ROS_DOMAIN_ID", "72"),
                     help="Expected simulation domain (default: ROS_DOMAIN_ID or 72)")
    default_cert = Path.home()/".config/fielddeck/server.crt"
    legacy_cert = Path.home()/".config/robot-console/server.crt"
    cli.add_argument("--cert", type=Path, default=default_cert if default_cert.exists() or not legacy_cert.exists() else legacy_cert)
    cli.add_argument("--password-file", type=Path, help="Temporary bench password (default: stdin or FIELDDECK_BENCH_PASSWORD)")
    args = cli.parse_args()
    if args.password_file:
        password = args.password_file.expanduser().read_text().rstrip("\r\n")
    else:
        password = os.getenv("FIELDDECK_BENCH_PASSWORD") or (
            getpass.getpass("Temporary bench password: ") if sys.stdin.isatty() else sys.stdin.readline().rstrip("\r\n"))
    require(password, "No temporary bench password provided")
    asyncio.run(run(args.port, args.cert, password, args.domain))
