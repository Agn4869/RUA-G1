"""Lossless append stream for one arm session, separate from the bounded UI history."""
import base64
import json
from collections import deque
from pathlib import Path
import queue
import re
import threading


class History(deque):
    def __init__(self, stream, kind):
        super().__init__(maxlen=1800)
        self.stream, self.kind = stream, kind

    def append(self, row):
        super().append(row)
        self.stream.emit(self.kind, row)


class TraceStream:
    def __init__(self, root, trace_id):
        self.path = Path(root)/("arm-"+trace_id+".jsonl")
        self.pending = queue.Queue(maxsize=8192)
        self.failed = False
        self.finished = threading.Event()
        self.worker = threading.Thread(target=self.write, daemon=True)
        self.worker.start()

    def emit(self, kind, row):
        if self.failed:
            return
        try:
            self.pending.put_nowait((kind, row))
        except queue.Full:
            self.failed = True
            print("arm trace queue full", flush=True)

    def close(self):
        self.finished.set()

    def write(self):
        tmp = self.path.with_suffix(".part")
        try:
            with tmp.open("x",encoding="utf8") as f:
                while not self.finished.is_set() or not self.pending.empty():
                    try:
                        kind,row = self.pending.get(timeout=.1)
                    except queue.Empty:
                        continue
                    f.write(json.dumps(dict(event=kind, **row),allow_nan=False,separators=(",",":"))+"\n")
            if not self.failed:
                tmp.replace(self.path)
        except Exception as exc:
            self.failed = True
            print("arm trace incomplete", str(exc), flush=True)


def trace_chunk(root, req):
    trace_id, offset = req.get("id"), req.get("offset",0)
    if (not root or not isinstance(trace_id,str) or not re.fullmatch("[0-9a-f]{32}",trace_id)
            or type(offset) is not int or offset<0):
        raise ValueError("TRACE_REQUEST")
    path = Path(root)/("arm-"+trace_id+".jsonl")
    if not path.is_file():
        return dict(pending=True)
    if path.is_symlink():
        raise ValueError("TRACE_REQUEST")
    size = path.stat().st_size
    if offset>size:
        raise ValueError("TRACE_OFFSET")
    with path.open("rb") as f:
        f.seek(offset)
        data=f.read(256*1024)
    return dict(size=size,offset=offset,data=base64.b64encode(data).decode("ascii"))

