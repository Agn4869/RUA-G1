"""In-process G1 contract. Not an implementation of Unitree's wire protocol."""
from dataclasses import dataclass
import secrets, time, threading, math
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from vision import boxes, valid

@dataclass(frozen=True)
class Request:
    op:str
    client:str='desk'
    key:str=''
    value:object=''
    command_id:str=''
    seq:int=0

@dataclass(frozen=True)
class State:
    source:str
    capabilities:tuple
    link:bool
    fsm_id:object=None
    fsm_mode:object=None
    balance:object=None
    codes:tuple=()
    tick:int=0
    mode_pr:object=None
    q:tuple=()
    dq:tuple=()
    motorstate:tuple=()
    rpy:tuple=()
    owner:str=''
    handover:str='idle'
    phase:str='idle'
    held:object=None
    last_id:str=''
    outcome:str=''
    sim_mode:str=''
    progress:float=0.
    repeats:int=0
    reversed_ticks:int=0
    contact:tuple=()
    elevation:float=0.
    sim_time:float=0.
    ray_m:object=None
    normal_forces:tuple=()

@dataclass(frozen=True)
class Reply:
    code:str
    state:State
    key:str=''
    frame:object=None
    @property
    def ok(self):return self.code=='OK'

READ=('capabilities','state','observe')
SIM=READ+('acquire','confirm','release','mode','command','native','fault','reset')
MODES={'待机':None,'常规运控':501,'走跑':802,'零力矩':0,'阻尼':1,'调试':None}

class SimG1:
    caps=SIM
    def __init__(self,clock=time.monotonic,friction=1.,mass=.25):
        self.clock=clock
        self.lock=threading.RLock()
        self.closed=threading.Event()
        self.seq=0
        self.start=clock()
        self.mass,self.friction=mass,friction
        self.world=None
        self.render=ThreadPoolExecutor(max_workers=1,thread_name_prefix='camera')
        self._reset()
    def _clear(self):
        if self.world is not None:
            self.render.submit(self.world.close)
            self.world=None
    def _ensure(self):
        if self.world is None:
            from physics import Physics
            self.world=Physics(self.present,self.mass,self.friction)
            self.updated=self.clock()
    def _reset(self):
        self._clear()
        self.ray_m=None
        self.mode='待机'
        self.held=False
        self.present=True
        self.depth_ok=True
        self.camera_ok=True
        self.link=True
        self.timeout=False
        self.owner=self.key=self.last_id=self.outcome=''
        self.handover=self.phase='idle'
        self.expiry=0.
        self.seen=set()
        self.frame=None
        self.action=''
        self.progress=0.
    def close(self):
        self.closed.set()
        def finish():
            with self.lock:
                self.link=False
                self._lose()
                self._clear()
                self.render.shutdown(wait=False)
        threading.Thread(target=finish,daemon=True).start()
    def _lose(self):
        if self.action:
            self.phase='interrupted'
            self.outcome='unknown'
            self.action=''
            self.world.action=''
        self.key=self.owner=''
        self.handover='idle'
        self.frame=None
    def _step(self):
        now=self.clock()
        if self.owner and now>=self.expiry:self._lose()
        if not self.world or not self.link or self.timeout:return
        w=self.world
        n=int(max(0,now-self.updated)/.002)
        if n:
            w.step(min(1500,n))
            self.updated=now
        if self.action:
            elapsed=w.d.time-w.begin
            self.progress=min(1,elapsed/2.4)
            if elapsed<2.399:
                self.phase=('approach' if elapsed<.95 else 'lifting') if self.action=='hold' else ('lowering' if elapsed<.95 else 'withdraw')
            else:
                self.held=w.stable>=.25
                good=self.held if self.action=='hold' else (not self.held and w.contacts()==(0,0,1) and abs(w.height-w.base_z)<.008)
                self.phase='idle'
                self.outcome='completed' if good else 'failed'
                self.action=w.action=''
        elif self.held and w.stable<.25:
            self.held=False
            self.outcome='slipped'
    def _state(self):
        if not self.link or self.timeout:return State('sim',SIM,self.link,codes=(3104,)*3 if self.timeout else ())
        w=self.world
        fsm=MODES[self.mode]
        return State('sim',SIM,True,fsm,0 if fsm!=None else None,None,
                     (0,0,7301) if fsm!=None else ((3104,)*3 if self.mode=='调试' else ()),
                     int(1000*w.d.time) if w else 0,0,tuple(w.d.qpos[:29]) if w else (),tuple(w.d.qvel[:29]) if w else (),
                     (0,)*29,(0.,0.,0.),self.owner,self.handover,self.phase,self.held,self.last_id,self.outcome,self.mode,self.progress,
                     contact=w.contacts() if w else (),elevation=w.height-w.base_z if w else 0.,sim_time=w.d.time if w else 0.,ray_m=self.ray_m,
                     normal_forces=tuple(w.pressures) if w else ())
    def send(self,r):
        with self.lock:
            self._step()
            def reply(code='OK',key='',frame=None):return Reply(code,self._state(),key,frame)
            if self.closed.is_set():return reply('OFFLINE')
            if r.op=='reset':
                self._reset()
                return reply()
            if r.op=='fault':
                if r.value=='disconnect':self.link=False
                elif r.value=='timeout':self.timeout=True
                elif r.value=='depth':self.depth_ok=False
                elif r.value=='camera_off':self.camera_ok=False
                elif r.value=='camera_on':self.camera_ok=True
                elif r.value=='slippery':
                    if self.held or self.action:return reply('BUSY')
                    self._ensure()
                    for idx in self.world.hands+[self.world.paper]:
                        if idx>=0:self.world.m.geom_friction[idx,0]=.001
                elif r.value=='empty':
                    if self.held or self.action:return reply('BUSY')
                    self.present=False
                    self._clear()
                elif r.value!='loss':return reply('UNSUPPORTED')
                self._lose()
                return reply()
            if not self.link:return reply('OFFLINE')
            if self.timeout:return reply('TIMEOUT')
            if r.op not in SIM:return reply('UNSUPPORTED')
            if r.op!='capabilities':self._ensure()
            if r.op in ('state','capabilities'):return reply()
            if r.op=='observe':
                self.seq+=1
                self.frame=self.render.submit(self.world.capture,self.seq,self.camera_ok).result()
                if not self.depth_ok:self.frame.z.fill(0)
                found=boxes(self.frame)
                self.ray_m=None
                if len(found)==1:
                    dist,geom=self.world.ray(self.frame,found[0])
                    if geom>=0:self.ray_m=dist
                return reply(frame=self.frame)
            if r.op=='acquire':
                if not r.client:return reply('INVALID_CLIENT')
                if self.owner:return reply('BUSY')
                self.owner=r.client
                self.handover='pending'
                self.key=secrets.token_hex(12)
                self.expiry=self.clock()+5
                return reply(key=self.key)
            if not self.key or r.client!=self.owner or not secrets.compare_digest(self.key,r.key):
                return reply('NO_CONTROL')
            if r.op=='confirm':
                if self.handover!='pending':return reply('ORDER')
                self.handover='active'
                self.expiry=self.clock()+15
                return reply()
            if self.action:return reply('BUSY')
            if r.op=='release':
                self._lose()
                return reply()
            if self.handover!='active':return reply('NOT_CONFIRMED')
            if self.phase=='interrupted':return reply('UNKNOWN')
            if r.op=='mode':
                if r.value not in MODES:return reply('UNSUPPORTED')
                if self.held:return reply('HOLDING')
                self.mode=r.value
                self.frame=None
                return reply()
            if self.mode!='常规运控':return reply('MODE')
            if r.op=='native':
                import numpy as np
                if self.held:return reply('HOLDING')
                if not r.command_id or r.command_id in self.seen:return reply('REPLAY')
                try:target=np.asarray(r.value,dtype=float)
                except (TypeError,ValueError):return reply('INVALID_TARGET')
                limits=self.world.m.jnt_range[12:29]
                if (target.shape!=(17,) or not np.isfinite(target).all() or
                    (target<limits[:,0]).any() or (target>limits[:,1]).any()):return reply('INVALID_TARGET')
                self.seen.add(r.command_id)
                self.last_id=r.command_id
                self.world.d.ctrl[12:29]=target
                self.expiry=self.clock()+15
                self.outcome='applied'
                self.frame=None
                return reply()
            if r.value not in ('hold','drop'):return reply('UNSUPPORTED')
            if not r.command_id or r.command_id in self.seen:return reply('REPLAY')
            if self.held==(r.value=='hold'):return reply('HOLDING' if self.held else 'EMPTY_HANDS')
            if not self.frame or self.frame.seq!=r.seq or not self.frame.fresh():return reply('STALE')
            if not self.depth_ok:return reply('NO_DEPTH')
            found=boxes(self.frame)
            if len(found)!=1:return reply('NO_TARGET')
            if not self.ray_m or abs(found[0].distance-self.ray_m)>.025:return reply('NO_DEPTH')
            if found[0].distance>.55:return reply('RANGE')
            self.seen.add(r.command_id)
            self.last_id=r.command_id
            self.action=r.value
            self.outcome='accepted'
            self.world.start(self.action)
            self.updated=self.clock()
            self.frame=None
            self._step()
            return reply()

class ReadOnlyG1:
    caps=READ
    def __init__(self,reader):
        self.reader=reader
        self.state_time=0.
        self.state_delay=0.
        self.current=State('light',READ,False)
    def close(self):
        self.reader.close()
        self.current=State('light',READ,False)
    def send(self,r):
        if r.op not in READ:return Reply('UNSUPPORTED',self.current)
        if r.op=='capabilities':return Reply('OK',self.current)
        if self.reader.closed.is_set():return Reply('OFFLINE',self.current)
        try:
            if r.op=='state':
                started=time.monotonic()
                rows=self.reader.call(False).splitlines()
                s=next((a.split() for a in rows if a.startswith(b'STATE ')),[])
                l=next((a.split() for a in rows if a.startswith(b'LOCO ')),[])
                if len(s)!=95:raise ValueError('state')
                codes=tuple(map(int,l[1::2])) if len(l)==7 else ()
                data=[int(l[i*2+2]) if codes and codes[i]==0 else None for i in range(3)]
                new=State('light',READ,True,*data,codes,int(s[1]),int(s[2]),tuple(map(float,s[8::3])),
                                   tuple(map(float,s[9::3])),tuple(map(int,s[10::3])),tuple(map(float,s[5:8])),
                                   repeats=int(s[3]),reversed_ticks=int(s[4]))
                if not all(map(math.isfinite,new.q+new.dq+new.rpy)):
                    self.state_delay=float('inf')
                    return Reply('INVALID',self.current)
                stale=new.reversed_ticks or (self.state_time and new.tick<=self.last_tick)
                self.last_tick=new.tick
                self.current=new
                self.state_delay=float('inf') if stale else time.monotonic()-started
                self.state_time=time.monotonic()
                return Reply('OK',self.current)
            return Reply('OK',self.current,frame=self.reader.read())
        except (OSError,ValueError,TimeoutError) as e:
            self.current=State('light',READ,False)
            code='TIMEOUT' if isinstance(e,TimeoutError) or '超时' in str(e) else ('NO_FRAME' if r.op=='observe' else 'OFFLINE')
            return Reply(code,self.current)
