import socket,time,threading,json,os,io
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from g1 import ReadOnlyG1
from backend import Session,Update
from vision import Frame

def endpoint():
    return json.loads((Path(os.environ['LOCALAPPDATA'])/os.environ.get('RUA_LAB_ENDPOINT','RUA-G1-endpoint.json')).read_text())
def dial(destination):
    port,key=destination
    s=socket.create_connection(('127.0.0.1',port),timeout=2)
    s.settimeout(20);s.sendall(key.encode()+b'\n')
    return s
def query(address,packet):
    with dial(address) as s:
        s.sendall(packet)
        with s.makefile('rb') as f:return f.read(12000000)
class Reader:
    manual_hold=True
    range_policy=2
    state_only=False;step_used=False;request_arm=False;state_epoch=1;issue=None;step_bound=False
    keep_state=False;camera=True
    def __init__(self,profile):
        self.profile=profile;self.address=endpoint();self.closed=threading.Event();self.seq=0
        if query(self.address,b'PING\n')!=b'RUA7_V5\n':raise ValueError('Offline')
        self.step_bound=True
    def call(self,_):return query(self.address,b'STATE\n')
    def close(self):self.closed.set()
    def read(self):
        raw=query(self.address,b'FRAME\n')
        with np.load(io.BytesIO(raw),allow_pickle=False) as z:
            self.seq+=1
            return Frame(z['rgb'],z['z'],(604.,604.,319.5,239.5),self.seq,time.monotonic(),True,z['cloud'])
    def _run(self,stage,arm_commit):
        if stage!=2 or not self.step_bound or self.closed.is_set():raise ValueError()
        packet=arm_commit.consume(self)
        with dial(self.address) as s:
            s.settimeout(45+max(map(abs,arm_commit.packet["delta"])));s.sendall(packet)
            done=threading.Event()
            def heartbeat():
                while not done.wait(.15):
                    try:s.sendall(b'R' if self.closed.is_set() or arm_commit.home.is_set() or arm_commit.session.cancel.is_set() else b'.')
                    except OSError:return
            threading.Thread(target=heartbeat,daemon=True).start()
            try:
                with s.makefile('rb') as f:
                    while True:
                        line=f.readline(16384)
                        if line==b'ALIVE\n':continue
                        if not line.startswith(b'PHASE '):return line
                        arm_commit.phase=line[6:].decode().strip()
                        arm_commit.phase_at=time.monotonic()
            finally:done.set()

def connect_virtual(profile):
    reader=Reader(profile)
    session=Session(ReadOnlyG1(reader))
    def catalog():
        info=json.loads(query(reader.address,b'SKILLS\n'))
        session.registry=dict.fromkeys(info['tools'],True);session.skill_state=info['state']
    session.catalog=catalog;catalog()
    original=session.run
    def run(event,emit):
        if event not in ('@open','@refresh'):return original(event,emit)
        session.ask('state');catalog()
        if reader.state_only:emit(Update(None,None,'已连接',answer='虚拟 G1 · 关节状态已连接。'));return
        f=session.ask('observe').frame
        emit(Update(f,None,'已连接',answer='虚拟 G1 · 相机和关节已连接。' if event=='@open' else ''))
    session.run=run
    return session
PROFILE=SimpleNamespace(address='虚拟 G1 · 本机',cloud_path=None)

from inference import run_turn as default_turn
def virtual_turn(session,scene,text,emit,available=True):
    if not isinstance(getattr(getattr(session,'device',None),'reader',None),Reader):
        return default_turn(session,scene,text,emit,available=available)
    if not available or session.closed.is_set():
        emit(Update(None,None,'',answer='连接不可用，未执行。'));return
    reader=session.device.reader
    with dial(reader.address) as sock:
        sock.settimeout(180)
        data=dict(op='turn',conversation=session.client,text=text)
        sock.sendall(b'TURN '+json.dumps(data).encode()+b'\n')
        stop=threading.Event()
        def beats():
            while not stop.wait(.4):
                try:
                    if session.closed.is_set() or session.cancel.is_set():sock.sendall(b'R');return
                    sock.sendall(b'.')
                except OSError:return
        threading.Thread(target=beats,daemon=True).start()
        try:
            with sock.makefile('rb') as f:
                while True:
                    record=json.loads(f.readline(1048576))
                    if 'event' in record:session.report(*record['event'],**record['fields'])
                    elif record.get('done'):
                        session.skill_state=record['state']
                        session.ask('state')
                        if not reader.state_only:emit(Update(reader.read(),None,'虚拟 G1'))
                        return
                    elif 'error' in record:
                        emit(Update(None,None,'',answer=record['error']));return
                    else:emit(Update(None,None,'',progress=record['progress'],answer=record['answer'],evidence=tuple(record['evidence'])))
        finally:stop.set()
