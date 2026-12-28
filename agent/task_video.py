"""Bounded live replay. Encoding never waits on the robot or UI thread."""
import base64
from datetime import datetime
import io
import os
from pathlib import Path
import threading
import time

from PIL import Image, ImageDraw, ImageFont, ImageOps
from agent.run_audit import console


def caption_font(size=22):
    for name in (str(Path(os.getenv("WINDIR", "C:/Windows"))/"Fonts/msyh.ttc"),
                 "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            pass
    return ImageFont.load_default(size=size)


def fit(canvas, raw, box):
    if not raw:
        return False
    x, y, w, h = box
    try:
        with Image.open(io.BytesIO(raw), formats=["JPEG"]) as im:
            im.thumbnail((w,h))
            im = ImageOps.exif_transpose(im)
            canvas.paste(im, (x+(w-im.width)//2, y+(h-im.height)//2))
        return True
    except (ValueError, OSError, Image.DecompressionBombError):
        return False


def replay_frame(head, phone, label, font):
    canvas = Image.new("RGB", (1280, 720), "#101c2c")
    draw = ImageDraw.Draw(canvas)
    dual = phone is not None
    ok = fit(canvas, head, (0,52,760 if dual else 1280,660))
    draw.text((18,12), "头部彩色" if ok else "头部画面暂缺", font=font, fill="white")
    if dual and fit(canvas, phone, (768,52,512,660)):
        draw.text((790,12), "第三视角", font=font, fill="#72e5ed")
    stamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
    text = stamp+"  ·  "+label.replace("\n"," ")[:50]
    draw.rectangle((0,676,min(1280,36+draw.textlength(text,font=font)),720),fill="#0c1726")
    draw.text((16,682),text,font=font,fill="white")
    return canvas


class TaskVideo:
    fps = 4

    def __init__(self, audit, phone):
        self.audit, self.phone = audit, phone
        self.label = "准备任务"
        self.head = None
        self.stop_event = threading.Event()
        self.started = time.monotonic()
        self.worker = threading.Thread(target=self._run, name="RUA-replay", daemon=False)
        self.worker.start()

    def update(self, data):
        if data.get("rgb_jpeg"):
            stamp = data.get("rgb_stamp", data.get("raw"))
            if stamp is None or not self.head or self.head[1] != stamp:
                self.head = (time.monotonic(), stamp, data["rgb_jpeg"])

    def stop(self):
        self.stop_event.set()

    def _run(self):
        log = self.audit.round(0)
        try:
            import av
            font = caption_font()
            name = self.audit.path/"video.mp4"
            with av.open(str(name), "w", format="mp4") as out:
                stream = out.add_stream("libx264", rate=self.fps)
                stream.width, stream.height, stream.pix_fmt = 1280, 720, "yuv420p"
                stream.options = {"preset":"veryfast", "crf":"23", "tune":"zerolatency"}
                stream.codec_context.thread_count = 2
                index = 0
                while True:
                    item = self.head
                    raw = None
                    if item and time.monotonic()-item[0]<2:
                        try:
                            raw = base64.b64decode(item[2], validate=True)
                        except ValueError:
                            pass
                    frame = av.VideoFrame.from_image(replay_frame(raw,self.phone(),self.label,font))
                    frame.pts = index
                    for packet in stream.encode(frame):
                        out.mux(packet)
                    index = max(index+1, int((time.monotonic()-self.started)*self.fps))
                    if self.stop_event.wait(max(0,self.started+index/self.fps-time.monotonic())):
                        break
                for packet in stream.encode():
                    out.mux(packet)
            log.event("video_saved",file=name.name,fps=self.fps)
        except Exception as exc:
            console(f"任务录像失败 · {exc}")
            log.event("video_error",error=str(exc))

