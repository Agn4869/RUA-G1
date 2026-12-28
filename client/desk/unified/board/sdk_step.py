"""One board-local arm trajectory, invoked only for an explicit arm7 packet."""
import math
import time

ZERO=(0.,)*17
GAINS=((300.,3.),)*3+(((80.,3.),)*4+((40.,1.5),)*3)*2

AX=tuple(range(22,29))
def valid(d):
    return type(d)==list and len(d)==7 and all(type(x) in (int,float) and abs(x)<=limit for x,limit in zip(d,(2,1,1,2,2,2,5))) and max(map(abs,d))>=.5
def angles(s):return [math.degrees(s[-3][i]) for i in AX]
def near(x,y,limit):return all(abs(a-b)<=limit for a,b in zip(x,y))
def execute(req,device,denied,clock=time,control=lambda:False,report=lambda phase:None):
    if not valid(req['delta']):
        return denied(req,'TRIAL_SCOPE')
    device.init()
    try:
        deadline=clock.monotonic()+2
        while clock.monotonic()<deadline:
            clock.sleep(.02)
            s=device.sample()
            if s and s[9] and deadline-clock.monotonic()<1.5:
                break
        else:
            return denied(req,'MODE' if s and s[2:4]!=(501,0) else 'NO_STATE')
        tick=s[0]
        if not 0<tick-req['tick']<=5000:
            return denied(req,'STALE')
        waist=tuple(s[-3][12:15])
        origin=tuple(s[-3][15:29])
        start=angles(s)
        delta=tuple(req['delta'])
        if device.xr_step(tick,waist+origin,delta) is not True:
            return denied(req,'BUSY')
        out=dict(req,status='INCOMPLETE',received=True,verified=False,writes=0,
                 channel='rt/arm_sdk',tick=tick,initial_deg=start,current=start,
                 degrees=[a+b for a,b in zip(start,delta)],zero_sent=False,
                 measured_tick=0,measured_deg=None)
        q=origin
        phase=lambda name:None
        def record(exc):
            if 'fault' in out:return
            out['failed_frame']=out['writes']+1
            out['fault']=(type(exc).__name__,-1,0)
            try:
                if str(exc)=='write failed' and hasattr(device,'diagnostic'):
                    out['fault']=device.diagnostic()
            except Exception:pass
        def send(weight):
            if device.write(waist+q,ZERO,GAINS,weight) is not True:
                raise RuntimeError('write failed')
            out['writes']+=1
        try:
            send(0.)
            n=max(100,math.ceil(max(map(abs,delta))*160))
            def ease(t):return .5*(1-math.cos(math.pi*t))
            def pose(fraction):
                return origin[:7]+tuple(x+math.radians(deg*fraction) for x,deg in zip(origin[7:],delta))
            def phase(name):
                try:report(name)
                except OSError:pass
            phase('blend')
            for i in range(1,151):
                clock.sleep(.01)
                send(ease(i/150))
            phase('outward')
            reached=0.
            for i in range(1,n+1):
                if control():break
                clock.sleep(.01)
                reached=ease(i/n)
                q=pose(reached)
                send(1.)
            if reached==1.:
                for _ in range(30):
                    if control():break
                    clock.sleep(.01);send(1.)
                sample=device.sample()
                if sample[9] and sample[0]>tick:
                    out.update(measured_tick=sample[0],measured_deg=angles(sample))
                if req['manual'] and sample[9] and not control():
                    phase('holding')
                    until=clock.monotonic()+15
                    while clock.monotonic()<until and not control():
                        clock.sleep(.01);send(1.)
                    out['hold_timeout']=clock.monotonic()>=until
            phase('returning')
            # speed <= 0.5 deg/s; travel distance is measured from initial command
            steps=max(100,math.ceil(max(map(abs,delta))*reached*320))
            for i in range(1,steps+1):
                clock.sleep(.01)
                q=pose(reached*(1-ease(i/steps)))
                send(1.)
            for _ in range(30):
                clock.sleep(.01);send(1.)
            back=device.sample()
            if back[9] and back[0]>max(tick,out['measured_tick']):
                angle=angles(back)
                out.update(return_deg=angle,return_tick=back[0],returned=near(angle,start,.4))
            phase('release')
            for i in range(1,300):
                clock.sleep(.01)
                send(1-ease(i/300))
            if out['measured_deg'] is not None and all(abs(x-y)<=.15 for x,y,v in zip(out['measured_deg'],out['degrees'],delta) if v):
                out['status']='TRACKED'
        except Exception as exc:
            record(exc)
            out['status']='INTERRUPTED'
        finally:
            try:
                send(0.)
                out['zero_sent']=True
            except Exception as exc:
                record(exc)
                out['status']='RELEASE_UNKNOWN'
        # The last DDS echo can keep healthy() false for two seconds.
        # Require fresh, stable feedback after release, without issuing more writes.
        phase('settling')
        out['settled']=False
        stable=[]
        previous=out.get('return_tick',tick)
        for _ in range(70):
            clock.sleep(.05)
            state=device.sample()
            if not state or not state[9] or state[2:4]!=(501,0) or state[0]<=previous:
                stable.clear()
                continue
            previous=state[0]
            angle=angles(state)
            out.update(rest_deg=angle,rest_tick=previous)
            if not near(angle,start,math.degrees(.022)) or any(abs(state[-2][i])>.035 for i in AX):
                stable.clear()
                continue
            stable=(stable+[angle])[-7:]
            if len(stable)==7 and all(max(v)-min(v)<=.10 for v in zip(*stable)):
                out['settled']=True
                break
        if out['settled'] and out.get('returned') and out['zero_sent'] and out['status']=='TRACKED':
            out['verified']=True
        if hasattr(device,'mode_trace'):
            events=device.mode_trace()
            out['mode_fault']=next((e for e in events if e['event']=='fault'),None)
            out['mode_events']=events
        if clock is time:
            import json
            from pathlib import Path
            try:
                if hasattr(device,'body_trace'):
                    rows=device.body_trace()
                    name='body-'+out['id']+'.json'
                    with Path(__file__).with_name(name).open('w') as f:
                        json.dump(dict(columns=['ms','tick','fsm','sub','mode_pr']+
                            [k+str(i) for k in ('q','dq') for i in range(15)]+
                            ['roll','pitch','yaw','gyro_x','gyro_y','gyro_z',]+[k+str(i) for i in AX for k in ('q','dq','tau_est','command_q')]+['weight'],rows=rows),f,allow_nan=False)
                    out['body_log']=name
                    out['samples']=len(rows)
            except (OSError,ValueError):pass
            try:
                with Path(__file__).with_name('step-results.jsonl').open('a') as f:
                    f.write(json.dumps(out,allow_nan=False)+'\n')
            except (OSError,ValueError):pass
        out.pop('mode_events',None)
        return out
    finally:
        device.finish()
