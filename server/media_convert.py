"""On-demand, shared ROS camera conversion when a native stream is unavailable."""

from collections import OrderedDict
import io
import logging
import threading
import time


LOG = logging.getLogger('fielddeck.ros2.video')


class Converter(threading.Thread):
    def __init__(self, hub, source, profile, codec, output):
        super().__init__(name=f'video-{output}', daemon=True)
        self.hub, self.source, self.profile, self.codec, self.output = hub, source, profile, codec, output
        self.stop_event = threading.Event()
        self.last_use = time.monotonic()
        self.failed = False
        self.failed_at = 0

    def run(self):
        # An old worker may finish after its last client closes. Keep its channel identity.
        with self.hub.condition:
            self.channel = self.hub.channels[self.output]
        try:
            import gi
            gi.require_version('Gst', '1.0')
            from gi.repository import Gst
            Gst.init(None)
            for hardware in (True, False):
                if hardware and (self.codec != 'h264' or not Gst.ElementFactory.find('nvv4l2h264enc')):
                    continue
                try:
                    self.pipeline(Gst, hardware)
                    return
                except Exception as exc:
                    if self.stop_event.is_set():
                        return
                    if not hardware:
                        raise
                    LOG.warning('hardware conversion %s: %s; trying CPU', self.output, exc)
        except Exception as exc:
            if self.codec == 'jpeg' and self.source == 'image':
                LOG.info('using Pillow JPEG fallback for %s', self.output)
                try:
                    self.jpeg_fallback()
                    return
                except Exception as fallback_error:
                    LOG.warning('JPEG fallback %s: %s', self.output, fallback_error)
            self.failed_at = time.monotonic()
            self.failed = True
            LOG.warning('conversion unavailable for %s: %s', self.output, exc)

    def incoming(self, previous, key_needed=False):
        with self.hub.condition:
            channel = self.hub.channels[self.source]
            while not self.stop_event.is_set():
                frame = channel.next(previous, key_needed or previous == 0)
                if frame:
                    return frame
                self.hub.condition.wait(0.1)
        return None

    def limits(self):
        if self.profile == 'wan':
            return (640, 360, 10) if self.codec == 'jpeg' else (960, 540, 30)
        return (1920, 1080, 30 if self.codec == 'jpeg' else 60)

    def publish(self, data, frame):
        if not self.stop_event.is_set():
            self.hub.publish(self.output, data, frame.capture, frame.ingress, self.channel)

    def jpeg_fallback(self):
        from PIL import Image
        width, height, fps = self.limits()
        previous, last = 0, 0
        while frame := self.incoming(previous):
            previous = frame.seq
            if frame.received - last < 0.9 / fps:
                continue
            last = frame.received
            with Image.open(io.BytesIO(frame.data)) as image:
                image.draft('RGB', (width, height))
                image.thumbnail((width, height))
                output = io.BytesIO()
                image.convert('RGB').save(output, 'JPEG', quality=47 if self.profile=='wan' else 76)
            self.publish(output.getvalue(), frame)

    def pipeline(self, Gst, hardware):
        first = self.incoming(0)
        if first is None:
            return
        width, height, fps = self.limits()
        if self.source == 'image':
            from PIL import Image
            with Image.open(io.BytesIO(first.data)) as image:
                ratio = min(1, width/image.width, height/image.height)
                width, height = max(2, round(image.width*ratio/2)*2), max(2, round(image.height*ratio/2)*2)
            png = first.data.startswith(b'\x89PNG')
            caps = 'image/png' if png else 'image/jpeg'
            decode = 'pngdec ! videoconvert' if png else 'jpegdec'
        else:
            caps = 'video/x-h264,stream-format=byte-stream,alignment=au'
            decode = 'h264parse ! nvv4l2decoder' if hardware else 'h264parse ! avdec_h264 max-threads=2'
            if hardware:
                # A real camera can have a different display aspect ratio. Apply
                # borders in system memory before the hardware upload/encode.
                decode += (f' ! nvvidconv ! video/x-raw,format=I420 ! videoscale add-borders=true '
                           f'! video/x-raw,width={width},height={height},pixel-aspect-ratio=1/1')
        from .media import PROFILES
        bitrate = PROFILES[self.profile][1]
        raw = f'width={width},height={height},pixel-aspect-ratio=1/1'
        if hardware:
            encode = (f'nvvidconv ! video/x-raw(memory:NVMM),format=NV12,{raw} ! nvv4l2h264enc '
                      f'control-rate=1 bitrate={bitrate} preset-level=1 profile=0 insert-sps-pps=true '
                      f'num-B-Frames=0 num-Ref-Frames=1 poc-type=2 insert-vui=true '
                      f'iframeinterval={fps} idrinterval={fps} maxperf-enable=true')
        else:
            encode = f'videoconvert ! videoscale add-borders=true ! video/x-raw,format=I420,{raw} ! '
            if self.codec == 'h264':
                encode += (f'x264enc tune=zerolatency speed-preset=ultrafast bitrate={bitrate//1000} '
                           f'key-int-max={fps} bframes=0 byte-stream=true threads=2')
            else:
                encode += f'jpegenc quality={47 if self.profile=="wan" else 76}'
        if self.codec == 'h264':
            encode += ' ! h264parse config-interval=-1 ! video/x-h264,stream-format=byte-stream,alignment=au'
        # Only feed the latest JPEG. For inter-coded input, drop at the decoded raw pad.
        pipeline = Gst.parse_launch(f'appsrc name=input is-live=true format=time block=false caps="{caps},framerate={fps}/1" '
                                    f'! {decode} ! identity name=pace ! {encode} ! appsink name=output '
                                    'emit-signals=true sync=false max-buffers=2 drop=true')
        src, sink = pipeline.get_by_name('input'), pipeline.get_by_name('output')
        mapping = OrderedDict()
        index_lock = threading.Lock()
        last_raw = -10**10

        def pace(_, info):
            nonlocal last_raw
            pts = info.get_buffer().pts
            if pts-last_raw < 0.90 * Gst.SECOND/fps:
                return Gst.PadProbeReturn.DROP
            last_raw = pts
            return Gst.PadProbeReturn.OK

        def output(element):
            sample = element.emit('pull-sample')
            buf = sample.get_buffer()
            running = sample.get_segment().to_running_time(Gst.Format.TIME, buf.pts)
            with index_lock:
                original = mapping.get(running) or mapping.get(buf.pts)
            if original:
                self.publish(buf.extract_dup(0, buf.get_size()), original)
            return Gst.FlowReturn.OK

        pipeline.get_by_name('pace').get_static_pad('src').add_probe(Gst.PadProbeType.BUFFER, pace)
        sink.connect('new-sample', output)
        bus = pipeline.get_bus()
        try:
            if pipeline.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
                raise RuntimeError('GStreamer failed to start')
            frame = first
            last_push = -1.
            while frame is not None:
                msg = bus.pop_filtered(Gst.MessageType.ERROR)
                if msg:
                    raise RuntimeError(str(msg.parse_error()[0]))
                # Keep appsrc bounded. JPEGs are independent. On a compressed input gap
                # resume at an IDR, so a streaming decoder never consumes an orphan P-frame.
                backlog = src.get_property('current-level-buffers')
                if backlog >= 3 and self.source != 'image':
                    frame = self.incoming(frame.seq, key_needed=True)
                    continue
                if backlog < 3 and (self.source!='image' or frame.received-last_push >= .90/fps):
                    pts = round((frame.received-first.received)*Gst.SECOND)
                    with index_lock:
                        mapping[pts] = frame
                        while len(mapping) > 96:
                            mapping.popitem(last=False)
                    buf = Gst.Buffer.new_allocate(None, len(frame.data), None)
                    buf.fill(0, frame.data)
                    buf.pts = buf.dts = pts
                    buf.duration = Gst.SECOND // fps
                    if src.emit('push-buffer', buf) != Gst.FlowReturn.OK:
                        raise RuntimeError('GStreamer rejected the input frame')
                    last_push = frame.received
                frame = self.incoming(frame.seq)
        finally:
            pipeline.set_state(Gst.State.NULL)
