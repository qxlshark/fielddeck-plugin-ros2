"""Time-stamped binary video over an independent WebSocket; one AU per message."""

import asyncio
from collections import deque
from dataclasses import dataclass
import json
import logging
import math
import struct
import threading
import time

from aiohttp import web, WSMsgType


LOG = logging.getLogger('fielddeck.ros2.video')
HEADER = struct.Struct('!4sBBHIddd')
PROFILES = {'lan': (60, 12000000), 'wan': (30, 1500000)}


@dataclass(frozen=True)
class Frame:
    seq: int
    capture: float
    ingress: float
    received: float
    data: bytes
    key: bool
    avc: str


class Channel:
    """Small shared history allows a busy subscriber to recover without replaying stale video."""

    def __init__(self, codec):
        self.codec = codec
        self.frames = deque(maxlen=12)
        self.seq = 0
        self.sps = self.pps = b''
        self.avc = ''

    def append(self, data, capture, ingress):
        key = True
        if self.codec == 'h264':
            key = has_sps = has_pps = picture = False
            start = data.find(b'\0\0\1')
            while start >= 0 and start + 3 < len(data):
                pos = start + 3
                end = data.find(b'\0\0\1', pos + 1)
                kind = data[pos] & 31
                if kind in (1, 5):
                    picture = True
                    key |= kind == 5
                elif kind in (7, 8):
                    nal = data[pos:end if end != -1 else None].rstrip(b'\0')
                    if kind == 7 and len(nal) >= 4:
                        self.sps = b'\0\0\0\1' + nal
                        self.avc = 'avc1.' + nal[1:4].hex()
                        has_sps = True
                    elif kind == 8:
                        self.pps = b'\0\0\0\1' + nal
                        has_pps = True
                start = end
            if not picture:
                return False
            if key:
                if not (self.sps and self.pps):
                    return False
                if not (has_sps and has_pps):
                    data = self.sps + self.pps + data
        self.seq += 1
        self.frames.append(Frame(self.seq, capture, ingress, time.monotonic(), data, key, self.avc))
        return True

    def fresh(self):
        return bool(self.frames and time.monotonic() - self.frames[-1].received < 2.0)

    def next(self, previous, key_needed):
        if not self.fresh() or self.seq == previous:
            return None
        if self.codec == 'jpeg' or self.codec == 'image':
            return self.frames[-1]
        if key_needed or self.seq - previous > len(self.frames):
            # An older IDR followed by a long queued GOP is worse than waiting for a fresh one.
            return next((f for f in reversed(self.frames) if f.seq > previous and f.key
                         and time.monotonic() - f.received < 0.18), None)
        return self.frames[previous + 1 - self.frames[0].seq]


class MediaHub:
    def __init__(self):
        self.condition = threading.Condition()
        self.channels = {k: Channel('h264') for k in ('lan', 'wan')}
        self.channels['image'] = Channel('image')
        self.topics = {}
        self.workers = {}
        self.clients = set()
        self.requests = {}
        self.native_since = {}
        self.loop = self.pulse = None

    def ingest(self, source, msg):
        if not msg.data or len(msg.data) > 16 * 1024 * 1024:
            return
        stamp = msg.header.stamp
        self.publish(source, bytes(msg.data), stamp.sec * 1000 + stamp.nanosec / 1e6, time.time_ns() / 1e6)

    def publish(self, source, data, capture, ingress, expected=None):
        with self.condition:
            channel = self.channels[source]
            if expected is not None and channel is not expected:
                return
            if not channel.append(data, capture, ingress):
                return
            self.condition.notify_all()
            loop = self.loop
        if loop and self.clients:
            loop.call_soon_threadsafe(self.wake)

    def wake(self):
        if self.pulse is not None:
            self.pulse.set()
            self.pulse.clear()

    def choose(self, profile, codec):
        with self.condition:
            if codec == 'h264' and self.channels[profile].fresh():
                return profile, codec, self.topics[profile], None
            if codec == 'h264' and time.monotonic()-self.native_since.get(profile,0)<0.65:
                return None  # Allow a demand-driven ROS camera to send its first IDR.
            image = self.channels['image']
            if image.fresh():
                source = 'image'
            elif self.channels['lan'].fresh():
                source = 'lan'
            elif self.channels['wan'].fresh():
                source = 'wan'
            else:
                return None
            if source == 'image' and codec == 'jpeg' and profile == 'lan' and image.frames[-1].data.startswith(b'\xff\xd8'):
                return 'image', codec, self.topics[source], None
        key = (source, profile, codec)
        worker = self.workers.get(key)
        if worker is None or (worker.failed and time.monotonic() - worker.failed_at > 20):
            from .media_convert import Converter
            channel_name = '-'.join(key)
            with self.condition:
                self.channels[channel_name] = Channel(codec)
            worker = Converter(self, source, profile, codec, channel_name)
            self.workers[key] = worker
            worker.start()
        worker.last_use = time.monotonic()
        if worker.failed:
            if codec == 'h264':
                return self.choose(profile, 'jpeg')
            return None
        return worker.output, codec, self.topics[source], worker

    def retire(self):
        for key, worker in list(self.workers.items()):
            if time.monotonic() - worker.last_use > 2 or not self.clients:
                worker.stop_event.set()
                del self.workers[key]

    async def socket(self, request):
        profile = request.query.get('profile', 'lan')
        codec = request.query.get('codec', 'h264')
        if profile not in PROFILES or codec not in ('h264', 'jpeg'):
            raise web.HTTPBadRequest(text='无效的视频档位')
        ws = web.WebSocketResponse(heartbeat=12, max_msg_size=2048, compress=False)
        await ws.prepare(request)
        request['track'](ws)
        transport = request.transport
        if transport:
            transport.set_write_buffer_limits(high=96000, low=24000)
        if self.loop is None:
            self.loop = asyncio.get_running_loop()
            self.pulse = asyncio.Event()
        self.clients.add(ws)
        with self.condition:
            if codec == 'h264' and (profile,codec) not in self.requests.values():
                self.native_since[profile] = time.monotonic()
            self.requests[ws] = (profile,codec)
        stream = Viewer(self, ws, profile, codec)
        try:
            await stream.run()
        finally:
            self.clients.discard(ws)
            with self.condition:
                self.requests.pop(ws, None)
            self.retire()
        return ws

    async def shutdown(self):
        await asyncio.gather(*(ws.close(code=1001) for ws in tuple(self.clients)), return_exceptions=True)
        for worker in self.workers.values():
            worker.stop_event.set()
        self.loop = None


class Viewer:
    def __init__(self, hub, ws, profile, codec):
        self.hub, self.ws, self.profile, self.codec = hub, ws, profile, codec
        self.source = None
        self.previous = self.sequence = 0
        self.needs_key = True
        self.avc = ''
        self.inflight = deque()

    async def announce(self, codec, topic):
        fps, bps = PROFILES[self.profile]
        if codec == 'jpeg':
            fps = 10 if self.profile == 'wan' else min(fps, 30)
        await self.ws.send_json({'op': 'video', 'profile': self.profile, 'codec': codec,
                                 'topic': topic, 'fps': fps, 'targetBps': bps})

    async def run(self):
        await self.announce(self.codec, self.hub.topics.get(self.profile if self.codec == 'h264' else 'image', ''))
        sender = asyncio.create_task(self.send_frames())
        try:
            async for message in self.ws:
                received = time.time_ns() / 1e6
                if message.type != WSMsgType.TEXT:
                    continue
                try:
                    cmd = json.loads(message.data)
                except ValueError:
                    continue
                if not isinstance(cmd, dict):
                    continue
                if cmd.get('op') == 'ping':
                    c0 = cmd.get('c0')
                    if isinstance(c0, (float, int)) and math.isfinite(c0):
                        await self.ws.send_json({'op':'pong', 'c0':c0, 's1':received, 's2':time.time_ns()/1e6})
                elif cmd.get('op') == 'keyframe':
                    self.needs_key = True
                    self.hub.wake()
                elif cmd.get('op') == 'ack' and type(cmd.get('seq')) is int:
                    ack = cmd['seq']
                    if self.inflight and ack <= self.sequence:
                        while self.inflight and self.inflight[0][0] <= ack:
                            self.inflight.popleft()
                        self.hub.wake()
        finally:
            sender.cancel()
            await asyncio.gather(sender, return_exceptions=True)

    async def send_frames(self):
        next_jpeg = 0
        try:
            while not self.ws.closed:
                self.hub.retire()
                chosen = self.hub.choose(self.profile, self.codec)
                if chosen:
                    source, codec, topic, _ = chosen
                    if source != self.source:
                        self.source = source
                        self.previous = 0
                        self.needs_key = True
                        self.avc = ''
                        await self.announce(codec, topic)
                    # Bound both the number of undecoded pictures and queued bytes per viewer.
                    capacity = len(self.inflight) < 8 and sum(size for _, size in self.inflight) < 320000
                    with self.hub.condition:
                        frame = self.hub.channels[source].next(self.previous, self.needs_key) if capacity else None
                    if frame and codec == 'jpeg' and time.monotonic() < next_jpeg:
                        self.previous = frame.seq
                        frame = None
                    if frame:
                        if frame.avc and frame.avc != self.avc:
                            self.avc = frame.avc
                            await self.ws.send_json({'op':'config','codec':frame.avc})
                        self.sequence += max(1, frame.seq - self.previous) if self.previous else 1
                        self.previous = frame.seq
                        self.needs_key = False
                        if codec == 'jpeg':
                            # JPEG quality alone does not bound bitrate on textured scenes.
                            fps = 10 if self.profile == 'wan' else 30
                            next_jpeg = time.monotonic() + max(0.90/fps, len(frame.data)*8/PROFILES[self.profile][1])
                        header = HEADER.pack(b'FDV1', 1 if codec=='h264' else 2, int(frame.key), HEADER.size,
                                             self.sequence, frame.capture, frame.ingress, time.time_ns()/1e6)
                        self.inflight.append((self.sequence, len(frame.data)))
                        await asyncio.wait_for(self.ws.send_bytes(header + frame.data), 1.5)
                        continue
                try:
                    await asyncio.wait_for(self.hub.pulse.wait(), 0.2)
                except asyncio.TimeoutError:
                    pass
        except (ConnectionError, asyncio.TimeoutError):
            await self.ws.close()
        except Exception:
            LOG.exception('video stream failed')
            await self.ws.close(code=1011)
