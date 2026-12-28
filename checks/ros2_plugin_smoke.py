"""Local ROS plugin integration. Uses an in-memory executor and no ROS installation.

Run with python checks/ros2_plugin_smoke.py [--browser]. The optional test also
uses Node and headless Chrome to drive only this loopback fixture.
"""

import argparse
import asyncio
from collections import Counter
import json
import os
from pathlib import Path
import secrets
import struct
import sys
import tempfile
import threading
import time
from types import SimpleNamespace as Obj
from unittest.mock import patch

from aiohttp import ClientSession, DummyCookieJar, WSMsgType
from aiohttp.test_utils import TestServer

PLUGIN_ROOT = Path(__file__).resolve().parents[1]
if str(PLUGIN_ROOT) not in sys.path:
    sys.path.insert(0, str(PLUGIN_ROOT))
_FIELDDECK_DIR = os.environ.get('FIELDDECK_DIR')
if _FIELDDECK_DIR:
    _fd_server = str(Path(_FIELDDECK_DIR).resolve() / 'server')
    if _fd_server not in sys.path:
        sys.path.insert(0, _fd_server)
try:
    import bridge
    from bridge import Gateway
    import identity
    from kernel import Kernel
except ImportError as exc:
    raise SystemExit(
        'ros2_plugin_smoke.py requires Fielddeck core server/ on PYTHONPATH or FIELDDECK_DIR set'
    ) from exc
FIELDDECK_ROOT = Path(bridge.__file__).resolve().parents[1]


class Publisher:
    def __init__(self, topic):
        self.topic_name = '/fixture' + topic
        self.messages = []

    def publish(self, msg):
        self.messages.append(msg)


class Node:
    def __init__(self, name):
        self.timers = {}
        self.destroyed = False

    def create_subscription(self, kind, topic, callback, qos):
        return Obj(topic_name=topic)

    def create_publisher(self, kind, topic, qos):
        return Publisher(topic)

    def create_timer(self, period, callback, clock):
        assert clock.clock_type == 'steady'
        self.timers[period] = callback

    def resolve_topic_name(self, topic):
        return topic

    def get_clock(self):
        return Obj(now=lambda: Obj(to_msg=lambda: 123))

    def destroy_node(self):
        self.destroyed = True


class Executor:
    def __init__(self):
        self.quit = threading.Event()

    def add_node(self, node):
        self.node = node

    def spin(self):
        while not self.quit.wait(.05):
            self.node.timers[.05]()

    def shutdown(self):
        self.quit.set()


def fixtures(counts):
    def sample(key, msg, compact):
        counts[key, compact] += 1
        return dict(msg, compact=compact)

    def packed_sample(key, msg, compact):
        counts[key, compact, 'packed'] += 1
        meta = dict(msg, key=key, stamp=123)
        if 'cells' in meta:
            payload = bytes(c & 255 for c in meta.pop('cells'))
            return dict(meta, encoding='grid-i8'), payload
        points = meta.pop('points')
        payload = b''.join(struct.pack('<i', round(v * 1000)) for col in zip(*points) for v in col)
        return dict(meta, encoding='xyzi-milli-i32', count=len(points)), payload

    sensors = {k: ('/' + k, object, None) for k in
               ('lidar', 'map3d', 'globalCost', 'localCost', 'camera', 'gps', 'odom')}
    return {
        'rclpy': Obj(init=lambda **opts: counts.update([tuple(opts['args'])]), ok=lambda: True,
                     shutdown=lambda: counts.update(['shutdown'])),
        'rclpy.clock': Obj(Clock=Obj, ClockType=Obj(STEADY_TIME='steady')),
        'rclpy.executors': Obj(SingleThreadedExecutor=Executor),
        'rclpy.node': Obj(Node=Node),
        'rclpy.qos': Obj(QoSProfile=Obj, ReliabilityPolicy=Obj(BEST_EFFORT='best')),
        'rclpy.signals': Obj(SignalHandlerOptions=Obj(NO='none')),
        'geometry_msgs.msg': Obj(Twist=lambda: Obj(linear=Obj(x=0, y=0), angular=Obj(z=0)),
                                 PoseStamped=lambda: Obj(header=Obj(), pose=Obj(position=Obj(), orientation=Obj()))),
        'sensor_msgs.msg': Obj(CompressedImage=object),
        'fielddeck_ext_plugins.ros2.ros_data': Obj(SENSORS=sensors, sample=sample, packed_sample=packed_sample),
    }


async def until(test):
    for _ in range(100):
        if test():
            return
        await asyncio.sleep(.02)
    raise AssertionError('fixture timeout')


async def check_api(server, gateway, robot, password, counts):
    from server.media import HEADER
    url = server.make_url
    base = {'Origin': str(url('/').origin()), 'X-Fielddeck': '1'}
    async with ClientSession(cookie_jar=DummyCookieJar()) as client:
        async def auth(role):
            key, _, _ = await asyncio.to_thread(identity.sign_in, role, password, False)
            return dict(base, Cookie=identity.COOKIE + '=' + key)

        async def socket(headers):
            ws = await client.ws_connect(url('/ws'), headers=headers)
            hello = await ws.receive_json(timeout=3)
            ext = hello['extensions']['ros2']
            assert ext['packed'] is True
            assert ext['mode'] == 'simulation' and ext['domain'] == 167 and not ext['fault']
            assert ext['topics']['cmd'] == '/fixture/cmd_vel' and ext['video']['path'] == '/video'
            return ws

        async def reply(ws, op, **fields):
            await ws.send_json(dict(fields, op=op, id='qa'))
            result = await ws.receive_json(timeout=2)
            assert result['id'] == 'qa', result
            return result

        assert (await client.get(url('/video'), headers=base)).status == 401
        viewer, operator, admin = [await auth(role) for role in identity.ROLES]
        watch, first, second = [await socket(hdr) for hdr in (viewer, operator, admin)]
        for op in ('cmd', 'goal', 'stop'):
            assert (await reply(watch, op, x=1, y=0, w=0))['code'] == 'forbidden'
        assert not robot.velocity.messages and not robot.goal.messages
        assert (await reply(watch, 'subscribe', keys=['missing']))['code'] == 'invalid'
        assert (await reply(watch, 'subscribe', keys=['map3d'], profile='invalid'))['code'] == 'invalid'
        assert (await reply(watch, 'subscribe', keys=['map3d'], packed='yes'))['code'] == 'invalid'

        cloud = dict(frame='map', points=[[1, 2, 3, 4]], total=1)
        robot.receive('map3d', cloud)
        for ws in (watch, first):
            await ws.send_json({'op': 'subscribe', 'keys': ['map3d']})
            sample = await ws.receive_json(timeout=2)
            assert sample['key'] == 'map3d' and sample['data'] == dict(cloud, compact=False)
        assert counts['map3d', False] == 1
        for ws in (watch, first):
            await ws.send_json({'op': 'subscribe', 'keys': ['map3d'], 'packed': True})
            raw = await ws.receive_bytes(timeout=2)
            magic, size = struct.unpack_from('<4sI', raw)
            header = json.loads(raw[8:8+size])
            assert magic == b'FDP1' and header['plugin'] == 'ros2' and header['meta']['key'] == 'map3d'
            assert struct.unpack('<4i', raw[8+size+(-size % 8):]) == (1000, 2000, 3000, 4000)
        assert counts['map3d', False, 'packed'] == 1
        await first.send_json({'op': 'subscribe', 'keys': ['map3d']})
        assert (await first.receive_json(timeout=2))['data'] == dict(cloud, compact=False)
        await watch.send_json({'op': 'subscribe', 'profile': 'wan', 'keys': ['map3d']})
        assert (await watch.receive_json(timeout=2))['data']['compact']
        for ws in (watch, first):
            assert (await reply(ws, 'subscribe', keys=[]))['op'] == 'subscribe'
        robot.receive('map3d', cloud)
        await asyncio.sleep(.1)
        assert counts['map3d', False] == 1

        stream = await client.ws_connect(url('/video?codec=jpeg&profile=lan'), headers=viewer)
        assert (await stream.receive_json(timeout=2))['op'] == 'video'
        jpeg = b'\xff\xd8fixture\xff\xd9'
        now = time.time() * 1000
        robot.video.publish('image', jpeg, now, now)
        assert (await stream.receive_json(timeout=2))['topic'] == '/camera'
        packet = await stream.receive_bytes(timeout=2)
        assert HEADER.unpack_from(packet)[:4] == (b'FDV1', 2, 1, HEADER.size)
        assert packet[HEADER.size:] == jpeg
        stats = await (await client.get(url('/api/health'), headers=viewer)).json()
        ros = stats['extensions']['ros2']
        assert ros['sensors']['map3d']['count'] == 2 and ros['media']['clients'] == 1
        assert len(gateway.streams) == 4

        async def close_client(ws):
            msg = await ws.receive(timeout=3)
            assert msg.type == WSMsgType.CLOSE and msg.data == 4001, msg

        async def logout():
            assert (await client.post(url('/api/logout'), headers=viewer, json={})).status == 200
        await asyncio.gather(logout(), close_client(watch), close_client(stream))
        await until(lambda: not robot.video.clients)

        for x in (False, 11, '1', 10**400):
            assert (await reply(first, 'cmd', x=x, y=0, w=0))['code'] == 'invalid'
        assert (await reply(first, 'cmd', x=.4, y=-.1, w=.2))['op'] == 'cmd'
        assert robot.velocity.messages[-1].linear.x == .4
        assert (await reply(second, 'cmd', x=.2, y=0, w=0))['code'] == 'busy'
        assert (await reply(second, 'goal', x=2, y=3))['code'] == 'busy'
        await until(lambda: robot.owner is None)
        assert robot.velocity.messages[-1].linear.x == 0
        assert (await reply(second, 'cmd', x=1, y=0, w=0))['op'] == 'cmd'
        assert (await reply(second, 'goal', x=2, y=3))['op'] == 'goal'
        assert robot.goal.messages[-1].header.frame_id == 'map' and robot.owner is None
        assert (await reply(second, 'stop'))['op'] == 'stop'
        assert (await reply(first, 'cmd', x=1, y=0, w=0))['op'] == 'cmd'
        await first.close()
        await until(lambda: robot.owner is None)
        assert robot.velocity.messages[-1].linear.x == 0
        await second.close()
        print('PASS ROS 2 roles, subscriptions, shared encoding, WAN profile, binary frame, logout, drive lease and goal')


async def check_browser(server, robot, password):
    from fielddeck_ext_plugins.ros2.ros_data import SENSORS
    robot.video.channels['image'].frames.clear()
    for key in SENSORS:
        if key == 'camera':
            continue
        if key in ('globalCost', 'localCost'):
            robot.receive(key, dict(frame='map', cells=[0, 1, 2, 3], origin=[0, 0, 0], resolution=1, width=2, height=2))
        elif key == 'odom':
            robot.receive(key, dict(frame='map', x=0, y=0, yaw=0))
        elif key == 'gps':
            robot.receive(key, dict(lat=31.22222, lon=121.45322, alt=1, status=1))
        else:
            robot.receive(key, dict(frame='map', points=[[0, 0, 0, 1], [1, 1, 2, 3]], total=2))
    env = dict(os.environ, FIELDDECK_DIR=str(FIELDDECK_ROOT))
    proc = await asyncio.create_subprocess_exec('node', str(PLUGIN_ROOT/'checks/ros2_plugin_browser.mjs'),
                                                str(server.make_url('/')), stdin=asyncio.subprocess.PIPE, env=env)
    await proc.communicate(password.encode())
    assert proc.returncode == 0


async def run(root, password, browser):
    counts = Counter()
    kernel = Kernel(Obj(root=root, mode='simulation', extra=['--ros-args']))
    assert not kernel.streams and 'fielddeck_ext_plugins.ros2' not in sys.modules
    ordered = kernel.install_all(['ros2'], extra_dirs=(PLUGIN_ROOT,))
    assert [m.id for m in ordered] == ['ros2']
    assert 'fielddeck_ext_plugins.ros2.node' not in sys.modules and 'rclpy' not in sys.modules
    gateway = Gateway(kernel)
    with patch.dict(sys.modules, fixtures(counts)), patch.dict(os.environ, ROS_DOMAIN_ID='167'):
        async with TestServer(gateway.create_app(), host='127.0.0.1') as server:
            service = kernel.ops['cmd'].handler.__self__
            robot = service.robot
            assert counts[('--ros-args',)] == 1
            await check_api(server, gateway, robot, password, counts)
            if browser:
                await check_browser(server, robot, password)
            service.runtime.executor.shutdown()
            await until(lambda: robot.fault)
            try:
                robot.drive(object(), 1., 0., 0.)
            except Exception as exc:
                assert getattr(exc, 'code', None) == 'unavailable'
            else:
                raise AssertionError('executor failure left drive enabled')
        assert counts['shutdown'] == 1 and robot.destroyed and not service.runtime.thread.is_alive()
        assert not service.clients and not robot.video.clients
        print('PASS deferred ROS imports, executor fault isolation, shutdown and resource release')


if __name__ == '__main__':
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--browser', action='store_true')
    args = cli.parse_args()
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        identity.configure(folder/'identity')
        secret = secrets.token_urlsafe(24)
        for role in identity.ROLES:
            identity.create_user(role, secret, role)
        asyncio.run(run(folder, secret, args.browser))
