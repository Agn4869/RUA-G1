"""Display-only streams. Unitree owns RGB. Request only the D435i depth sensor."""
import io
import mmap
import os
import socket
import struct
import subprocess
import sys
import tempfile
import queue
import threading
import time
import warnings
import numpy as np

SDP = b"""v=0
o=- 0 0 IN IP4 127.0.0.1
s=Unitree G1 head camera
c=IN IP4 230.1.1.1/1
t=0 0
m=video 1720 RTP/AVP 96
a=rtpmap:96 H264/90000
"""


def retry(stop, source, callback):
    while not stop.is_set():
        try:
            source(stop, callback)
        except Exception as exc:
            warnings.warn(f"{source.__name__}: {exc}", RuntimeWarning)
        stop.wait(2)


# Keep RTP off the interpreter handling DDS callbacks. One shared slot, with
# ownership transferred over a private socket. No frame queue or extra JPEG.
_CAPACITY = 1920 * 1080 * 3
_META = struct.Struct("!QqII")


def rgb_stream(stop, image):
    with tempfile.TemporaryFile() as fd:
        fd.truncate(_CAPACITY)
        host, child = socket.socketpair(type=socket.SOCK_DGRAM)
        with host, child, mmap.mmap(fd.fileno(), _CAPACITY) as pixels:
            host.settimeout(.2)
            env = {k:v for k,v in os.environ.items() if not k.startswith("RUA_")}
            env["OPENBLAS_NUM_THREADS"] = "1"
            proc = subprocess.Popen([sys.executable, "-B", __file__, str(fd.fileno()),
                                     str(child.fileno())], env=env, stdin=subprocess.DEVNULL,
                                    pass_fds=(fd.fileno(), child.fileno()))
            child.close()
            try:
                deadline = time.monotonic()+8
                while not stop.is_set():
                    try:
                        meta = host.recv(_META.size)
                    except socket.timeout:
                        if proc.poll() is not None or time.monotonic() > deadline:
                            raise RuntimeError("RGB worker stopped or timed out")
                        continue
                    arrival, pts, h, w = _META.unpack(meta)
                    rgb = np.ndarray((h,w,3), np.uint8, buffer=pixels).copy()
                    host.send(b"1")
                    deadline = time.monotonic()+3
                    if time.monotonic_ns()-arrival < 200_000_000 and not stop.is_set():
                        image("head", split="rgb", raw=arrival, stamp=arrival/1e9,
                              rgb=rgb, pts=None if pts == -1 else pts)
            finally:
                proc.terminate()
                try:
                    proc.wait(timeout=.6)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()


def rgb_worker(fd, channel):
    with socket.socket(fileno=channel) as sock, mmap.mmap(fd, _CAPACITY) as pixels:
        sock.setblocking(False)
        pending = False
        def publish(name, *, rgb, raw, pts, **kwargs):
            nonlocal pending
            if pending:
                try:
                    sock.recv(1)
                except BlockingIOError:
                    return
            h,w,_ = rgb.shape
            np.ndarray(rgb.shape, np.uint8, buffer=pixels)[:] = rgb
            sock.send(_META.pack(raw, -1 if pts is None else pts, h, w))
            pending = True
        decode_stream(threading.Event(), publish)


def decode_stream(stop, image):
    import av
    options = {"protocol_whitelist": "udp,rtp", "analyzeduration": "150000",
               "probesize": "150000", "rw_timeout": "2000000",
               "buffer_size": "2097152", "fifo_size": "500000", "overrun_nonfatal": "1"}
    with av.open(io.BytesIO(SDP), format="sdp", options=options, timeout=(5., 2.)) as stream:
        video = stream.streams.video[0]
        video.thread_count = 2
        video.thread_type = "SLICE"
        video.codec_context.options = {"err_detect": "explode"}
        receive_rgb(stream.demux(video), stop, image, av.error.InvalidDataError)


def receive_rgb(packets, stop, image, invalid):
    # Keep draining RTP during decode, RGB conversion and callback processing.
    # Never let queued frames acquire a new arrival timestamp on dequeue.
    inbox = queue.Queue(maxsize=8)
    finished = threading.Event()
    failures = []

    def decode():
        previous = None
        synced = False
        try:
            while not stop.is_set():
                try:
                    packet, arrival = inbox.get(timeout=.05)
                except queue.Empty:
                    if finished.is_set() and inbox.empty():
                        break
                    continue
                if packet.is_corrupt:
                    synced = False
                    continue
                try:
                    frames = packet.decode()
                except invalid:
                    synced = False
                    continue
                for frame in frames:
                    if frame.is_corrupt:
                        synced = False
                        continue
                    if frame.key_frame:
                        synced = True
                    if not synced or (frame.pts is not None and frame.pts == previous):
                        continue
                    previous = frame.pts
                    if time.monotonic_ns()-arrival >= 200_000_000:
                        continue
                    rgb = frame.to_ndarray(format="rgb24")
                    if not stop.is_set():
                        image("head", split="rgb", raw=arrival, stamp=arrival/1e9,
                              rgb=rgb, pts=frame.pts)
        except Exception as exc:
            failures.append(exc)

    worker = threading.Thread(target=decode, name="rua-h264", daemon=True)
    worker.start()
    try:
        for packet in packets:
            if stop.is_set() or failures:
                break
            try:
                inbox.put_nowait((packet, time.monotonic_ns()))
            except queue.Full:
                raise RuntimeError("RGB decoder backlog, resyncing") from None
    finally:
        finished.set()
        worker.join()  # Codec and packet references must not outlive the container.
    if failures:
        raise failures[0]


def depth_stream(stop, image, cfg):
    import pyrealsense2 as rs
    pipe, options = rs.pipeline(), rs.config()
    serial = cfg["cameras"]["head"].get("serial")
    if serial:
        options.enable_device(str(serial))
    options.enable_stream(rs.stream.depth, *cfg["sensors"].get("depth_size",[848,480]),
                          rs.format.z16, 30)
    profile = pipe.start(options)
    try:
        scale = profile.get_device().first_depth_sensor().get_depth_scale()
        if not (0 < scale < 1):
            raise ValueError("DEPTH_SCALE")
        last = None
        while not stop.is_set():
            d = pipe.wait_for_frames(1500).get_depth_frame()
            if not d or d.get_frame_number() == last:
                continue
            last = d.get_frame_number()
            now = time.monotonic_ns()
            intr = d.profile.as_video_stream_profile().intrinsics
            image("head", split="depth", raw=now, stamp=now / 1e9, depth_raw=last,
                  depth_K=[[intr.fx,0,intr.ppx],[0,intr.fy,intr.ppy],[0,0,1]],
                  depth=np.asanyarray(d.get_data()).astype(np.float32) * scale)
    finally:
        pipe.stop()


if __name__ == "__main__":
    rgb_worker(int(sys.argv[1]), int(sys.argv[2]))
