import json,threading,socket,time,os,io
import numpy as np
import mujoco as mj
from office_session import OfficeSession,ROOT
import sys
sys.path.append(str(ROOT))
import rua_office
from fixtures36 import task_model
rua_office.task_model=task_model
from office_intent import office_tools
from native.office_sdk import _NAMES
from inference import run_turn

class Skills:
    def __init__(self):
        self.s=s=OfficeSession()
        s.worker.submit(s.load).result()
        self.indices=[int(s.m.joint(n).qposadr[0]) for n in _NAMES]
        self.latest=None
        self.snapshot()
        self.seq=0
    def snapshot(self):
        q=self.s.d.qpos.copy()
        self.latest=q,q[self.indices],self.s.view
    def catalog(self):
        return dict(tools=list(office_tools(self.s)),state=self.s.skill_state)
    def capture(self):
        frame=self.s.capture(sensor_view='head')
        from office_lidar import scan
        buf=io.BytesIO()
        np.savez(buf,rgb=frame.rgb,z=frame.z,cloud=scan(self.s.m,self.s.d))
        return buf.getvalue()
    def turn(self,peer,req,publish):
        if set(req)!={'op','text','conversation'} or not isinstance(req['text'],str) or not 0<len(req['text'])<=800:return
        s=self.s
        if getattr(s,'conversation',None)!=req['conversation']:
            s.memory=[];s.conversation=req['conversation']
        s.cancel.clear();s.turn_view=s.manual_view
        stop=threading.Event()
        def watch():
            try:
                peer.connection.settimeout(4)
                while not stop.is_set() and peer.rfile.read(1)==b'.':pass
            except OSError:pass
            if not stop.is_set():s.cancel.set()
        threading.Thread(target=watch,daemon=True).start()
        def send(**d):
            try:peer.wfile.write(json.dumps(d,ensure_ascii=True,default=str).encode()+b'\n')
            except OSError:s.cancel.set()
        def emit(u):
            if u.f is not None:
                self.snapshot();publish()
            if u.progress or u.answer:send(progress=u.progress,answer=u.answer,evidence=u.evidence)
        s.report=lambda *a,**k:send(event=a,fields=k)
        try:
            run_turn(s,'office',req['text'],emit)
            s.worker.submit(self.snapshot).result();publish()
            send(done=True,**self.catalog())
        except Exception:
            send(error='技能执行中断，未确认结果。')
        finally:
            stop.set();s.report=lambda *a,**k:None

