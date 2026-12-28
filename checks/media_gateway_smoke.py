"""Jetson loopback integration smoke: isolated ROS topics, no drive commands or actuator access."""

import asyncio
import json
import os
from pathlib import Path
import sys
import threading
import time

from aiohttp import ClientSession, web, WSMsgType
import gi
gi.require_version('Gst', '1.0')
from gi.repository import Gst
import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import CompressedImage

PLUGIN_ROOT = Path(__file__).resolve().parents[1]
if str(PLUGIN_ROOT) not in sys.path:
    sys.path.insert(0, str(PLUGIN_ROOT))
_FIELDDECK_DIR = os.environ.get('FIELDDECK_DIR')
if _FIELDDECK_DIR:
    _fd_server = str(Path(_FIELDDECK_DIR).resolve() / 'server')
    if _fd_server not in sys.path:
        sys.path.insert(0, _fd_server)
from server.node import Robot
from server.media import HEADER


def encoded_cycle():
    Gst.init(None)
    pipeline = Gst.parse_launch('videotestsrc num-buffers=30 pattern=ball ! '
        'video/x-raw,width=320,height=180,format=I420,framerate=60/1 ! '
        'x264enc speed-preset=ultrafast tune=zerolatency key-int-max=30 bframes=0 ! '
        'h264parse config-interval=-1 ! video/x-h264,stream-format=byte-stream,alignment=au ! '
        'appsink name=sink sync=false')
    sink = pipeline.get_by_name('sink')
    try:
        pipeline.set_state(Gst.State.PLAYING)
        packets = []
        for _ in range(30):
            sample = sink.emit('try-pull-sample', 2*Gst.SECOND)
            assert sample is not None, 'GStreamer test camera timed out'
            buf = sample.get_buffer()
            packets.append(buf.extract_dup(0, buf.get_size()))
        return packets
    finally:
        pipeline.set_state(Gst.State.NULL)


async def check(node, pub, packets):
    tracked = []

    async def stream(request):
        # Stand in for the authenticated gateway in this isolated ROS test.
        request['track'] = tracked.append
        return await node.video.socket(request)

    app = web.Application()
    app.router.add_get('/video', stream)
    runner = web.AppRunner(app)
    await runner.setup()
    site = web.TCPSite(runner, '127.0.0.1', 0)
    await site.start()
    port = runner.addresses[0][1]

    async def camera():
        index = 0
        while True:
            if pub.get_subscription_count():
                msg = CompressedImage()
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.format = 'h264'
                msg.data = packets[index % len(packets)]
                pub.publish(msg)
                index += 1
            await asyncio.sleep(1/60)

    producer = asyncio.create_task(camera())
    try:
        assert pub.get_subscription_count() == 0
        async with ClientSession() as client, client.ws_connect(f'http://127.0.0.1:{port}/video') as ws:
            control = []

            async def next_au():
                while True:
                    message = await ws.receive(timeout=3)
                    if message.type == WSMsgType.TEXT:
                        control.append(json.loads(message.data))
                        continue
                    assert message.type == WSMsgType.BINARY
                    magic, codec, key, header, seq, capture, ingress, sent = HEADER.unpack_from(message.data)
                    assert (magic,codec,header) == (b'FDV1',1,36)
                    assert capture <= ingress <= sent <= time.time()*1000+0.2
                    return key, seq

            await ws.send_json({'op':'ping','c0':time.time()*1000})
            key, seq = await next_au()
            assert len(tracked) == 1 and tracked[0] in node.video.clients
            assert key and any(m['op']=='config' and m['codec'].startswith('avc1.') for m in control)
            assert any(m['op']=='pong' and m['s2']>=m['s1'] for m in control)
            await ws.send_json({'op':'ack','seq':seq})
            # No acknowledgements: at most eight frames enter this client's TCP stream.
            for _ in range(8):
                _, seq = await next_au()
            try:
                await ws.receive(timeout=0.35)
            except asyncio.TimeoutError:
                pass
            else:
                raise AssertionError('slow client exceeded its inflight budget')
            await ws.send_json({'op':'ack','seq':seq})
            key, new_seq = await next_au()
            assert key and new_seq > seq + 1, 'stream failed to resume from an IDR after dropping stale frames'
        for _ in range(50):
            if not pub.get_subscription_count():
                break
            await asyncio.sleep(0.05)
        assert not pub.get_subscription_count(), 'closed viewer retained the ROS encoder subscription'
        assert tracked[0].closed
    finally:
        producer.cancel()
        await asyncio.gather(producer, return_exceptions=True)
        await node.video.shutdown()
        await runner.cleanup()


def main():
    packets = encoded_cycle()
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    os.environ['ROS_DOMAIN_ID'] = '169'
    name = '/fielddeck_video_smoke_' + str(os.getpid())
    remaps = ['--ros-args', '-r', '/camera/front/h264:='+name+'/h264', '-r', '/cmd_vel:='+name+'/twist',
              '-r', '/goal_pose:='+name+'/goal']
    rclpy.init(args=remaps)
    node = Robot()
    pub = node.create_publisher(CompressedImage, '/camera/front/h264', 8)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    worker = threading.Thread(target=executor.spin)
    worker.start()
    try:
        asyncio.run(check(node, pub, packets))
        print('PASS native ROS H.264, lazy subscriptions, NTP pong, bounded inflight AUs and IDR recovery')
    finally:
        executor.shutdown()
        worker.join()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
