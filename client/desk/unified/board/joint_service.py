"""RUA G1 single-joint service, standard library only. One request per ssh channel.

The unprivileged SSH entry point never holds a publisher or a motion lease.
A commissioned station may host handle() inside its own supervised process.
Wire input cannot install a station, choose its gains or grant a permit.
"""
import fcntl,json,math,os,re,subprocess,sys,time
from pathlib import Path
from dataclasses import dataclass

ROOT=Path(__file__).resolve().parent
VERSION=1

def read_state():
    p=subprocess.run([str(ROOT/'arm_state')],stdin=subprocess.DEVNULL,stdout=subprocess.PIPE,
                     stderr=subprocess.DEVNULL,timeout=7,check=True)
    rows=[row.split() for row in p.stdout.splitlines() if row.startswith(b'ARMSTATE ')]
    if len(rows)!=1 or len(rows[0])!=96:raise ValueError()
    d=rows[0]
    tick,pr,a,fsm,b,mode,c,bal=map(int,d[1:9])
    return dict(tick=tick,pr=pr,codes=[a,b,c],fsm=fsm if not a else None,mode=mode if not b else None,
                balance=bal if not c else None,q=list(map(float,d[9::3])),
                dq=list(map(float,d[10::3])),faults=list(map(int,d[11::3])))

@dataclass(frozen=True)
class Plan:
    request:str
    tick:int
    axis:int
    start:tuple
    goal:float
    speed:float

def valid_request(req):
    return (type(req)==dict and set(req)=={'v','id','op','axis','degrees','speed_dps','tick'}
            and type(req['v']) is int and req['v']==VERSION
            and type(req['id']) is str and re.fullmatch('[a-f0-9]{32}',req['id'])
            and req['op'] in ('preview','execute')
            and type(req['axis']) is int and 15<=req['axis']<=28
            and type(req['degrees']) in (int,float) and -180<=req['degrees']<=180
            and type(req['speed_dps']) in (int,float) and 0<req['speed_dps']<=30
            and type(req['tick']) is int and 0<req['tick']<2**32)

def handle(req,read=read_state,station=None,*,guard_epoch=None):
    result=dict(v=VERSION,id='',status='INVALID',writes=0,verified=False,received=False)
    if not valid_request(req):return result
    axis=req['axis']
    result.update(id=req['id'],received=True,axis=axis,degrees=req['degrees'],speed_dps=req['speed_dps'])
    try:
        st=read()
        if (not all(len(st[k])==29 for k in ('q','dq','faults')) or
            not all(math.isfinite(v) for v in st['q']+st['dq'])):raise ValueError()
        current=math.degrees(st['q'][axis])
        reasons=[]
        if not 0<st['tick']-req['tick']<=5000:reasons.append('STALE')
        if st['codes'][:2]!=[0,0] or (st['fsm'],st['mode'])!=(501,0):reasons.append('MODE')
        if st['pr']!=0 or any(st['faults']):reasons.append('MOTOR')
        if abs(current-req['degrees'])<.04:reasons.append('NO_CHANGE')
        if station is None:reasons.append('NO_SUPERVISOR')
        result.update(tick=st['tick'],fsm=st['fsm'],mode=st['mode'],codes=st['codes'],
                      current=round(current,4),delta=round(req['degrees']-current,4),reasons=reasons)
        plan=Plan(req['id'],st['tick'],axis,tuple(st['q'][12:29]),math.radians(req['degrees']),
                  math.radians(req['speed_dps']))
    except Exception:
        result.update(status='NO_STATE');return result
    if req['op']=='preview' or reasons:
        result.update(status='PREVIEW' if req['op']=='preview' else 'REJECTED')
        return result
    return execute(plan,station,result,guard_epoch)

def execute(plan,station,result,guard_epoch):
    """Uses a site-owned atomic motion fence and watchdog, never a raw network grant.
    Only signed-off immutable frames for this plan may be consumed. The supervisor
    owns limits, stability, aborts, exclusive control and physical stop.
    """
    result.update(status='REJECTED')
    attempted=False
    try:
        if station.independent_zone_ready() is not True:return result
        zone=station.guard_generation()
        if type(zone)!=int or zone!=guard_epoch:return result
        with station.take_operator_plan_once(plan) as lease:
            if lease.plan!=plan or lease.approved is not True:return result
            last_tick=plan.tick
            previous=plan.start
            last_t=None
            released=False
            reached=False
            for frame in lease.frames():
                now=time.monotonic()
                if (released or not lease.valid(now) or frame.tick<=last_tick or frame.generation!=lease.generation
                    or frame.standing is not True or frame.feet_static is not True or frame.estop_ready is not True
                    or frame.exclusive is not True or (frame.fsm,frame.mode)!=(501,0)
                    or frame.feedback_fresh is not True or frame.clearance_ok is not True or frame.zone_safe is not True
                    or frame.zone_fresh is not True or frame.zone_generation!=zone):
                    raise ValueError()
                q=tuple(frame.q)
                j=plan.axis-12
                elapsed=frame.elapsed
                if (not math.isfinite(elapsed) or len(q)!=17 or not all(map(math.isfinite,q))
                    or not 0<=frame.weight<=1 or any(q[i]!=plan.start[i] for i in range(17) if i!=j)
                    or not min(plan.start[j],plan.goal)<=q[j]<=max(plan.start[j],plan.goal)):
                    raise ValueError()
                if last_t is None:
                    if elapsed!=0 or q!=plan.start or frame.weight!=0:raise ValueError()
                elif (not 0<elapsed-last_t<=lease.max_gap or
                      abs(q[j]-previous[j])>plan.speed*(elapsed-last_t)+1e-9):
                    raise ValueError()
                reached=reached or (abs(q[j]-plan.goal)<1e-6 and frame.weight==1)
                released=last_t is not None and frame.weight==0 and reached
                last_t=elapsed
                last_tick=frame.tick
                previous=q
                attempted=True
                # The site's own atomic fence, approved gains, watch and already
                # subscribed SDK2 Transport belong to the supervisor only.
                committed=False
                def send():
                    nonlocal committed
                    if (committed or not lease.valid(time.monotonic()) or station.independent_zone_ready() is not True
                            or station.guard_generation()!=zone):raise RuntimeError()
                    committed=True
                    if lease.transport.send(q,(0.,)*17,lease.gains,frame.weight) is not True:
                        raise RuntimeError()
                if lease.commit(frame.generation,send) is not True or not committed:raise RuntimeError()
                result['writes']+=1
                if (getattr(lease,'observe_hold',None) and frame.weight==1 and
                        abs(q[j]-plan.goal)<1e-6):
                    lease.observe_hold(plan,frame.tick)
            if not (reached and released and lease.confirm_measured_target(plan) is True
                    and lease.confirm_returned_control() is True):raise RuntimeError()
        result.update(status='VERIFIED',verified=True)
    except Exception:
        result.update(status='UNKNOWN_NO_REPLAY' if attempted else 'REJECTED')
        try:station.independent_stop()
        except Exception:result.update(status='STOP_UNKNOWN')
    return result

def unique(pairs):
    d=dict(pairs)
    if len(d)!=len(pairs):raise ValueError()
    return d

def main():
    out=dict(v=1,status='INVALID',id='',writes=0,received=False,verified=False)
    try:
        raw=sys.stdin.buffer.readline(513)
        if len(raw)<=512 and raw.endswith(b'\n'):
            req=json.loads(raw.decode('ascii'),object_pairs_hook=unique)
            with open(str(ROOT/'joint_service.py'),'rb') as f:
                fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
                out=handle(req)
    except BlockingIOError:out['status']='BUSY'
    except Exception:pass
    print(json.dumps(out,allow_nan=False,separators=(',',':')),flush=True)
if __name__=='__main__':main()
