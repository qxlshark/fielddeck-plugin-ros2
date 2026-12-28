"""ROS 2 telemetry, video and drive operations for Fielddeck Plugin API 2."""

import asyncio
import json
import logging
import math
import os
import time


LOG = logging.getLogger('fielddeck.ros2')
READ, DRIVE = 'ros2.read', 'ros2.drive'
WAN_INTERVALS = {'map3d': 2.0, 'globalCost': 2.0, 'localCost': 1.0, 'lidar': 0.5, 'camera': 0.25}
PACKED = frozenset(('map3d', 'lidar', 'globalCost', 'localCost'))


def setup(api):
    service = ROS2(api.args, api.packet)
    api.capability(READ, roles=('viewer', 'operator'))
    api.capability(DRIVE, roles=('operator',))
    api.operation('subscribe', READ, service.subscribe)
    api.operation('cmd', DRIVE, service.cmd)
    api.operation('stop', DRIVE, service.stop)
    api.operation('goal', DRIVE, service.goal)
    api.stream('/video', READ, service.video)
    api.metadata(hello=service.hello, health=service.health)
    for event in ('startup', 'shutdown', 'connect', 'disconnect'):
        api.on(event, getattr(service, event))


def number(request, key, limit):
    from kernel import RequestError
    value = request.get(key)
    if type(value) not in (int, float) or abs(value) > limit or not math.isfinite(value):
        raise RequestError('invalid', f'{key} 超出范围')
    return float(value)


class ROS2:
    def __init__(self, args, packet):
        self.args = args
        self.packet = packet
        self.mode = getattr(args, 'mode', None) or os.environ.get('FIELDDECK_MODE', 'simulation')
        self.clients = set()
        self.encoded = {}
        self.encode_locks = {}

    async def startup(self):
        self.mode = getattr(self.args, 'mode', None) or os.environ.get('FIELDDECK_MODE', 'simulation')
        if self.mode not in ('simulation', 'robot'):
            raise ValueError('ROS 2 模式只能是 simulation 或 robot')
        self.domain = int(os.environ.setdefault('ROS_DOMAIN_ID', '72'))
        # The kernel, account tools and other plugins need no ROS installation.
        from .node import Runtime
        from .ros_data import SENSORS, sample, packed_sample
        self.sensors, self.sample, self.packed_sample = SENSORS, sample, packed_sample
        loop = asyncio.get_running_loop()
        extra = list(getattr(self.args, 'extra', None) or ())
        self.runtime = Runtime(extra, lambda: loop.call_soon_threadsafe(self.fault))
        self.robot = self.runtime.robot

    async def shutdown(self):
        await self.runtime.shutdown()
        self.encoded.clear()
        self.encode_locks.clear()
        self.clients.clear()

    def fault(self):
        for peer in self.clients:
            if not peer.ws.closed:
                peer.spawn(peer.send({'op': 'ros2.fault'}))

    async def connect(self, peer):
        self.clients.add(peer)
        state = peer.state['ros2'] = Subscription(self)
        peer.spawn(state.run(peer))

    async def disconnect(self, peer):
        self.clients.discard(peer)
        peer.state.pop('ros2', None)
        self.robot.stop(peer)

    def hello(self):
        return {'mode': self.mode, 'domain': self.domain, 'topics': self.robot.topics, 'packed': True,
                'fault': self.robot.fault, 'video': {'path': '/video', 'topics': self.robot.video.topics}}

    def health(self):
        with self.robot.lock:
            now = time.monotonic()
            sensors = {key: {'count': row[0], 'age': round(now - row[1], 3)}
                       for key, row in self.robot.latest.items()}
        video = self.robot.video
        with video.condition:
            now = time.monotonic()
            stats = {k: {'count': ch.seq, 'age': round(now - ch.frames[-1].received, 3)}
                     for k, ch in video.channels.items() if ch.frames}
        return {'sensors': sensors, 'media': {'clients': len(video.clients), 'streams': stats}}

    async def video(self, request):
        return await self.robot.video.socket(request)

    async def subscribe(self, peer, req):
        peer.state['ros2'].replace(req)
        return {} if 'id' in req else None

    async def cmd(self, peer, req):
        self.robot.drive(peer, *(number(req, k, 10) for k in ('x', 'y', 'w')))
        return {} if 'id' in req else None

    async def stop(self, peer, req):
        self.robot.stop()
        return {}

    async def goal(self, peer, req):
        x, y = number(req, 'x', 1e6), number(req, 'y', 1e6)
        self.robot.publish_goal(peer, x, y)
        return {'x': x, 'y': y}

    async def payload(self, key, sequence, profile, packed=False):
        # Share each immutable packet across peers with the same representation.
        with self.robot.lock:
            current = self.robot.latest.get(key)
        if current is None or current[0] == sequence:
            return sequence, None
        count, _, msg = current
        packed = packed and key in PACKED
        cache_key = (profile, key, packed)
        lock = self.encode_locks.setdefault(cache_key, asyncio.Lock())
        async with lock:
            cached = self.encoded.get(cache_key)
            if cached and cached[0] >= count:
                return cached

            def encode():
                if packed:
                    return self.packet(*self.packed_sample(key, msg, compact=profile == 'wan'))
                data = self.sample(key, msg, compact=profile == 'wan')
                return json.dumps({'op': 'sample', 'key': key, 'data': data}, separators=(',', ':'), allow_nan=False)
            try:
                wire = await asyncio.to_thread(encode) if key not in ('gps', 'odom') else encode()
            except (ValueError, KeyError, TypeError, OverflowError) as exc:
                LOG.warning('Skipped malformed %s sample: %s', key, exc)
                wire = None
            self.encoded[cache_key] = count, wire
            return count, wire


class Subscription:
    """Per-peer cursors. In-flight encodes cannot escape a layout or profile change."""

    def __init__(self, service):
        self.service = service
        self.profile = 'lan'
        self.packed = False
        self.sequences = {}
        self.sent = {}
        self.active = asyncio.Event()

    def replace(self, req):
        keys = req.get('keys')
        if not isinstance(keys, list) or not all(isinstance(k, str) and k in self.service.sensors for k in keys):
            raise ValueError('订阅中包含未知数据源')
        profile = req.get('profile', self.profile)
        if profile not in ('lan', 'wan'):
            raise ValueError('无效的遥测档位')
        packed = req.get('packed', False)
        if type(packed) is not bool:
            raise ValueError('packed 必须是布尔值')
        if profile != self.profile or packed != self.packed:
            self.profile, self.packed = profile, packed
            self.sequences = {}
        self.sent = {k: self.sent[k] for k in keys if k in self.sequences and k in self.sent}
        self.sequences = {key: self.sequences.get(key, -1) for key in keys}
        if keys:
            self.active.set()
        else:
            self.active.clear()

    async def run(self, peer):
        try:
            while not peer.ws.closed:
                await self.active.wait()
                if self.service.robot.fault:
                    return
                cursors = self.sequences
                for key in cursors:
                    if self.profile == 'wan' and time.monotonic() - self.sent.get(key, 0) < WAN_INTERVALS.get(key, .1):
                        continue
                    count, wire = await self.service.payload(key, cursors[key], self.profile, self.packed)
                    if cursors is not self.sequences:
                        break
                    cursors[key] = count
                    if wire:
                        if isinstance(wire, bytes):
                            await peer.send_packet(wire)
                        else:
                            await peer.send_text(wire)
                        if cursors is not self.sequences:
                            break
                        self.sent[key] = time.monotonic()
                await asyncio.sleep(.045)
        except (ConnectionError, asyncio.TimeoutError):
            await peer.ws.close()
