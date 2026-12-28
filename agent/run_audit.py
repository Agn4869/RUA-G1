"""Local, task-scoped replay records. Do not pass credentials or HTTP headers."""
from datetime import datetime
import json
import os
import re
import base64
import time
from pathlib import Path
import sys
import threading
import uuid


def console(message):
    if sys.stderr:
        try:
            print(message, file=sys.stderr, flush=True)
        except (OSError, ValueError, UnicodeError):
            pass


class RunAudit:
    def __init__(self, mode, instruction):
        base = Path(os.getenv("RUA_AGENT_AUDIT_DIR") or
                    Path(__file__).resolve().parents[1] / "audit" / "agent_runs")
        self.path = base / (datetime.now().strftime("%Y%m%d-%H%M%S-")+mode+"-"+uuid.uuid4().hex[:8])
        self.lock = threading.Lock()
        self.failure = None
        self.downloads = {}
        self.round(0).event("task", mode=mode, instruction=instruction)

    def round(self, number):
        return Round(self, number)


class Round:
    def __init__(self, run, number):
        self.run, self.number = run, number

    def link_trace(self, reply, fetch):
        """Associate each accepted step with the Orin monotonic clock, never its control token."""
        trace_id = reply.get("trace_id")
        if not trace_id:
            return
        if not re.fullmatch("[0-9a-f]{32}",trace_id):
            self.event("trace_error",error="invalid trace id")
            return
        self.event("trace_link",trace_id=trace_id,stamp=reply.get("stamp"))
        with self.run.lock:
            if trace_id in self.run.downloads:
                return
            worker = threading.Thread(target=self.download,args=(trace_id,fetch),daemon=True)
            self.run.downloads[trace_id]=worker
        try:
            worker.start()
        except RuntimeError as exc:
            self.event("trace_error",error=str(exc))

    def download(self,trace_id,fetch):
        # Independent of the UI and heartbeat worker. No step credential is passed.
        dest=self.run.path/("arm-"+trace_id+".jsonl")
        tmp=dest.with_suffix(".part")
        try:
            offset=0
            failures=0
            deadline=time.monotonic()+3600
            while True:
                try:
                    reply=fetch(dict(id=trace_id,offset=offset))
                    failures=0
                except Exception:
                    failures+=1
                    if failures>=5:
                        raise
                    time.sleep(1)
                    continue
                if reply.get("pending"):
                    if time.monotonic()>deadline:
                        raise TimeoutError("未取得完整动作日志")
                    time.sleep(2)
                    continue
                data=base64.b64decode(reply["data"],validate=True)
                if not data or reply["offset"]!=offset or offset+len(data)>reply["size"]:
                    raise ValueError("动作日志分块不完整")
                with tmp.open("ab" if offset else "wb") as f:
                    f.write(data)
                offset+=len(data)
                if offset==reply["size"]:
                    tmp.replace(dest)
                    self.event("trace_saved",file=dest.name,size=offset)
                    return
        except Exception as exc:
            self.event("trace_error",trace_id=trace_id,error=str(exc))
            console("动作日志下载失败 · "+str(exc))

    def event(self, kind, *, image=None, **data):
        # A replay disk failure must never delay a stop by raising out of a control callback.
        with self.run.lock:
            try:
                root = self.run.path
                root.mkdir(mode=0o700, parents=True, exist_ok=True)
                if image is not None:
                    name = f"round-{self.number:03d}.jpg"
                    (root/name).write_bytes(image)
                    data["image"] = name
                row = dict(time=datetime.now().astimezone().isoformat(timespec="milliseconds"),
                           round=self.number,event=kind,**data)
                line = json.dumps(row,ensure_ascii=False,allow_nan=False,default=lambda v:v.tolist())
                with (root/"events.jsonl").open("a",encoding="utf8") as stream:
                    stream.write(line+"\n")
            except (OSError, ValueError, TypeError, AttributeError) as exc:
                if not self.run.failure:
                    self.run.failure = str(exc)
                    console("复盘记录写入失败 · "+str(exc))

