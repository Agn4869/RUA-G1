"""One-shot SDK2 right-arm exercise on the caller's existing Gala Office.

Only the OfficeSession worker accesses mjData. The WSL bridge and the SDK2
client share their own network namespace. The reader thread only queues
received DDS samples. No SimG1, second model, hardware or alternate path.
"""
from concurrent.futures import ThreadPoolExecutor
import queue
import subprocess
import threading
import time

import mujoco as mj
import numpy as np

from backend import Update
from g1 import State
from native.controller import Controller
from native.sdk_bridge import CMD, FLAGS, HERE, message

_LEG = ('hip_pitch','hip_roll','hip_yaw','knee','ankle_pitch','ankle_roll')
_ARM = ('shoulder_pitch','shoulder_roll','shoulder_yaw','elbow',
        'wrist_roll','wrist_pitch','wrist_yaw')
_SIDES = ('left','right')
_NAMES = tuple(f'{side}_{joint}_joint' for side in _SIDES for joint in _LEG) + (
    'waist_yaw_joint','waist_roll_joint','waist_pitch_joint'
) + tuple(f'{side}_{joint}_joint' for side in _SIDES for joint in _ARM)
_PITCH = 22  # SDK2 slot, not a MuJoCo qpos index
_READY = (-.5,-.6,-.3,.35,.45,-.2,.12)
_AMPLITUDE = .50


class Rejected(Exception):
    pass


def _check(s):
    if s.closed.is_set() or s.cancel.is_set():
        raise Rejected('已停止发送新目标，请核对当前手臂姿态。')
    if s.m is not s.project.model or s.d is not s.project.data:
        raise Rejected('办公室实例已变化，未继续动作。')


class _OfficeWire:
    """A fresh private namespace for this gesture. No attachment to existing PIDs."""
    axis=_PITCH
    def __init__(self,s):
        self.session=s
        self.proc=self.ctrl=self.reader=None
        self.rx=queue.Queue(maxsize=8)
        self.overflow=threading.Event()
        self.closed=threading.Event()
        self.sent=self.received=self.applied=self.released=0
        self.tick=0
        self.samples=[]  # local pairing order, not an IDL sequence number
        self.start=time.monotonic()
        m=s.m
        joints=[m.joint(name) for name in _NAMES]
        self.qadr=np.array([int(j.qposadr[0]) for j in joints])
        self.vadr=np.array([int(j.dofadr[0]) for j in joints])
        self.act=m.actuator(_NAMES[_PITCH]).id
        self.origin=self.q()
        if not np.allclose(self.origin[22:29],_READY,rtol=0,atol=.002):
            raise Rejected('右臂不在桌旁待命姿态，请先重置办公室。')
        lo,hi=joints[_PITCH].range
        if not lo < self.origin[_PITCH]-_AMPLITUDE < self.origin[_PITCH] < hi:
            raise Rejected('右肩范围与当前模型不匹配。')

    def q(self):
        return self.session.d.qpos[self.qadr]

    def _read(self):
        try:
            for raw in self.proc.stdout:
                fields=raw.decode('ascii','replace').split()
                if fields[:1] not in (['READY'],['ARM']):continue
                self.rx.put_nowait((time.monotonic(),fields))
        except queue.Full:
            self.overflow.set()
        finally:
            try:self.rx.put_nowait((time.monotonic(),[]))
            except queue.Full:self.overflow.set()

    def _next(self,timeout):
        deadline=time.monotonic()+timeout
        while not self.closed.is_set() and not self.overflow.is_set():
            left=deadline-time.monotonic()
            if left<=0:raise TimeoutError('SDK2 receive')
            try:
                stamp,fields=self.rx.get(timeout=min(left,.08))
            except queue.Empty:
                _check(self.session)
                continue
            if fields:return stamp,fields
            break
        raise ConnectionError('SDK2 stopped')

    def connect(self):
        self.proc=subprocess.Popen(CMD+['start'],cwd=HERE,creationflags=FLAGS,
            stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
        self.reader=threading.Thread(target=self._read,daemon=True,name='Office SDK2 RX')
        self.reader.start()
        _,ready=self._next(185)
        if len(ready)!=4 or ready[0]!='READY' or ready[2:]!=['79','lo']:
            raise ConnectionError('unexpected bridge')
        # Controller waits for LowState on startup. The owner publishes only real
        # samples from this mjData while the isolated client starts listening.
        with ThreadPoolExecutor(max_workers=1) as pool:
            job=pool.submit(Controller,int(ready[1]))
            try:
                while not job.done():
                    _check(self.session)
                    self.publish()
                    time.sleep(.02)
            finally:
                self.ctrl=job.result()
        _check(self.session)
        return self.feedback()

    def publish(self):
        d=self.session.d
        # Tick is local acquisition time, not simulated dynamics time. The
        # office supports no balance telemetry. 501/0 is a fixture, not robot FSM.
        self.tick=max(self.tick+1,int((time.monotonic()-self.start)*1000))
        q=self.q()
        dq=d.qvel[self.vadr]
        if not np.isfinite(q).all() or not np.isfinite(dq).all():
            raise ValueError('invalid joint state')
        state=State('sim',(),True,tick=self.tick,mode_pr=0,fsm_id=501,fsm_mode=0,
                    q=q,dq=dq,motorstate=(0,)*29,rpy=(0.,0.,0.))
        self.proc.stdin.write(message(state))
        self.proc.stdin.flush()

    def feedback(self):
        # Reject a previous DDS sample even if it already had the desired pose.
        self.publish()
        for _ in range(4):
            wire=self.ctrl.state()
            if wire['tick']==self.tick:break
        else:raise TimeoutError('stale LowState')
        if any(wire['codes'][:2]):
            raise Rejected('工作台拦截 · 仿真 FSM 查询失败，模式未知。')
        if wire['fsm_id']!=501 or wire['fsm_mode']!=0:
            raise Rejected(f"工作台拦截 · 仿真手臂仅接受 501/0，回读 {wire['fsm_id']}/{wire['fsm_mode']}。")
        if wire['mode_pr']!=0 or any(wire['motorstate']):
            raise Rejected('工作台拦截 · 仿真关节状态异常。')
        if not np.allclose(wire['q'],self.q(),rtol=0,atol=2e-6):
            raise ConnectionError('LowState mismatch')
        self.last_state=time.monotonic()
        if self.samples and 'state_tick' not in self.samples[-1]:
            row=self.samples[-1]
            if row.get('applied_rad') is not None or row['weight']==0:
                row.update(state_tick=int(wire['tick']),state_rad=float(wire['q'][self.axis]))
        return wire

    def exchange(self,target,weight):
        if time.monotonic()-self.last_state>.12:self.feedback()
        if weight:_check(self.session)
        return self._deliver(target,weight)

    def _deliver(self,target,weight):
        start=time.monotonic()
        if not self.ctrl.write(target,weight):raise ConnectionError('write failed')
        self.sent+=1
        stamp,packet=self._next(.45)
        if len(packet)!=20 or packet[0]!='ARM' or stamp<start or time.monotonic()-stamp>.35:
            raise ConnectionError('unexpected LowCmd')
        self.received+=1
        pr,w,*values=map(float,packet[1:])
        if pr!=0 or w!=weight or not np.allclose(values,target,rtol=0,atol=2e-6):
            raise Rejected('收到不匹配的 SDK2 目标，已停止。')
        self.samples.append(dict(order=self.received,weight=float(w),target_rad=float(target[self.axis-12]),
                                 received_rad=float(values[self.axis-12]),elapsed_ms=round(1000*(stamp-start),3)))
        if not weight:self.released+=1
        return np.asarray(values)

    def apply(self,values):
        # Whitelist one joint only. Disallow arbitrary DDS control, jumps and
        # non-finite values. Use the received float, never the outbound target.
        _check(self.session)
        s=self.session
        i=_PITCH-12
        q=float(values[i])
        rest=np.delete(values,i)
        if (not np.isfinite(values).all() or
            not np.allclose(rest,np.delete(self.origin[12:],i),rtol=0,atol=2e-6)
            or not self.origin[_PITCH]-_AMPLITUDE-1e-5<=q<=self.origin[_PITCH]+1e-5
            or abs(q-self.q()[_PITCH])>.055):
            raise Rejected('目标超出本次抬臂范围。')
        # The Gala project prescribes G1 kinematics. Freeze the world clock,
        # keep every other qpos and velocity, recompute transforms and contacts.
        s.d.qpos[self.qadr[_PITCH]]=q
        s.d.ctrl[self.act]=q
        mj.mj_forward(s.m,s.d)
        self.applied+=1
        self.samples[-1]['applied_rad']=float(self.q()[_PITCH])

    def close(self):
        if self.closed.is_set():return
        self.closed.set()
        try:
            if self.ctrl:self.ctrl.close()
        finally:
            if self.proc:
                try:self.proc.stdin.close()
                except OSError:pass
                try:self.proc.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    self.proc.kill()
                    self.proc.wait(timeout=2)
                if self.reader:self.reader.join(1)
                self.proc.stdout.close()


def close_office(session):
    """Called during OfficeSession worker cleanup. Safe after an earlier release."""
    wire=getattr(session,'_office_wire',None)
    if wire is not None:
        wire.close()
        session._office_wire=None


def _pitch_target(q0,target_deg):
    """Absolute simulated shoulder pitch, strictly within the existing gesture."""
    if target_deg is None:return q0-_AMPLITUDE
    if type(target_deg) not in (int,float) or not -360<=target_deg<=360:
        raise Rejected('目标角必须是有限的度数。')
    goal=float(np.deg2rad(target_deg))
    if not q0-_AMPLITUDE<=goal<q0-2e-5:
        raise Rejected('目标角超出当前仿真抬臂范围，未发动作。')
    return goal


def office_arm(session,emit,report,*,target_deg=None):
    """Worker-only SDK2 gesture, starting and ending at the table's empty pose."""
    s=session
    wire=None
    evidence=['办公室原实例 · SDK2 隔离回环域 79 · G1 右肩运动学引导，未验证力矩与平衡。']

    def show(phase):
        if s.closed.is_set():return
        f=s.capture()
        if f.view==s.view:emit(Update(f,None,'办公室 · SDK2',progress=phase))

    def result(phase,msg,**fields):
        counts={k:getattr(wire,k,0) for k in ('sent','received','applied','released')}
        evidence.append(f"仿真 rt/arm_sdk · 已写 {counts['sent']}，接收 {counts['received']}，应用 {counts['applied']}，零权重 {counts['released']}。")
        if not counts['sent']:evidence.append('未确认写出动作帧。此为工作台准入或传输检查，不是机器人返回的动作拒绝码。')
        report(phase,msg,**counts,**fields)
        return dict(ok=phase=='feedback',message=msg,changed=bool(counts['applied']),
                    evidence=evidence,**counts,**fields)

    try:
        _check(s)
        if getattr(s,'_office_wire',None) is not None:
            return result('denied','办公室 SDK2 正在执行上一步。')
        st=s.project.status()
        if (not s.simulated or not st.get('at_table') or st.get('busy',True) or
            st.get('held',True) or st.get('handle_contact') or abs(st.get('basket_lift_m',0))>.02):
            return result('denied','仅在果篮桌旁空手待命时支持 SDK2 抬右臂。')
        wire=_OfficeWire(s)
        s._office_wire=wire
        emit(Update(None,None,'',progress='正在准备抬臂'))
        initial=wire.connect()
        evidence.append('工作台仿真策略 · FSM 501/0、空手待命、实例空闲。仅隔离回环，未核验真机控制权。')
        evidence.append(f"平衡查询返回码 {initial['codes'][2]}，无真实平衡或支撑反馈。")
        q0=initial['q'][_PITCH]
        goal=_pitch_target(q0,target_deg)
        delta=goal-q0
        if target_deg is not None:
            evidence.append(f'仿真右肩俯仰 · 绝对目标 {target_deg:.2f}°，起点 {np.rad2deg(q0):.2f}°。')
        z0=float(s.d.body('right_hand_base_link').xpos[2])
        before=initial['tick']
        target=np.array(initial['q'][12:29])
        slot=_PITCH-12
        report('sending','已读取办公室原生 LowState，发送右肩目标。',tick=before,q22=q0)
        try:
            start=wire.exchange(target,1.)
            report('received','隔离接收端收到 rt/arm_sdk 首帧。',weight=1.,q22=float(start[slot]))
            wire.apply(start)
            wire.feedback()
            report('running','当前办公室模型正在抬右臂。')
            emit(Update(None,None,'',progress='抬起右臂'))
            for raised in (True,False):
                for i in range(1,17):
                    _check(s)
                    t0=time.monotonic()
                    u=i/16
                    v=u*u*(3.-2.*u)
                    target[slot]=q0+delta*(v if raised else 1.-v)
                    wire.apply(wire.exchange(target,1.))
                    actual=wire.feedback()
                    if i%4==0:show('抬起右臂' if raised else '右臂回位')
                    s.cancel.wait(max(0.,.032-(time.monotonic()-t0)))
                if raised:
                    peak=actual['q'][_PITCH]
                    peak_tick=actual['tick']
                    dz=float(s.d.body('right_hand_base_link').xpos[2])-z0
                    if abs(peak-goal)>2e-5:
                        raise ConnectionError('unconfirmed peak')
                    report('running','LowState 已确认右臂抬起，正在回位。',tick=peak_tick,q22=peak)
                    s.cancel.wait(.22)
        finally:
            # Weight zero never moves a joint. It must itself traverse DDS.
            if wire.sent and not s.closed.is_set():
                wire.exchange(wire.q()[12:29],0.)
        _check(s)
        final=wire.feedback()
        q1=final['q'][_PITCH]
        if (not before<peak_tick<final['tick'] or abs(q1-q0)>2e-5 or
            wire.received!=wire.sent or wire.applied!=33 or wire.released!=1):
            raise ConnectionError('incomplete receipt')
        rows=wire.samples
        if len(rows)!=34 or any(a['state_tick']>=b['state_tick'] for a,b in zip(rows,rows[1:])):
            raise ConnectionError('unpaired LowState')
        max_error=max(abs(x['target_rad']-x['state_rad']) for x in rows if x['weight'])
        reset_error=abs(q1-q0)
        evidence.append(f'右肩目标与状态最大差 {max_error:.3g} rad，回位差 {reset_error:.3g} rad。运动学赋值，不能推断实机精度。')
        evidence.extend((f'rt/arm_sdk 收到 {wire.received} 帧，应用 {wire.applied} 帧，另收到零权重释放帧。',
                         f'rt/lowstate · tick {before} → {peak_tick} → {final["tick"]} · 右肩 {q0:.3f} → {peak:.3f} → {q1:.3f} rad'))
        evidence.append(f'仅场景评估 · 右手高度变化 {dz*100:.1f} 厘米。')
        return result('feedback','右肩已抬起并回位，已核对关节读数。',
                      start_rad=q0,peak_rad=peak,end_rad=q1,rise_cm=round(dz*100,1),
                      max_state_error_rad=max_error,return_error_rad=reset_error,
                      ticks=[before,peak_tick,final['tick']])
    except Rejected as e:
        return result('denied' if wire is None or not wire.applied else 'unknown',str(e))
    except Exception as error:
        sent=wire is not None and wire.sent>0
        return result('unknown','办公室 SDK2 反馈中断，请核对当前姿态。' if sent
                      else '办公室 SDK2 未能建立连接，未改用本地动作。',error_type=type(error).__name__)
    finally:
        if wire is not None:close_office(s)


# Only these SDK2 joints may move during a greeting. The office has a free
# root and extra finger joints, so these are *not* offsets into mjData.
_WAVE_AXES = np.array([22,24,25,26])  # pitch, yaw, elbow, wrist roll
_WAVE_UP = np.array([-1.06,-.27,-.27,-1.72])
_WAVE_OUT = np.array([-1.06,-.75,-.27,-1.72])
_WAVE_POSES = (_WAVE_UP,_WAVE_OUT,_WAVE_UP,_WAVE_OUT,_WAVE_UP)
_WAVE_STEPS = (62,14,14,14,14,62)  # smoothstep, each axis under 0.055 rad/sample


class _WaveWire(_OfficeWire):
    """Same isolated transport and admission checks, separate motion envelope."""
    def __init__(self,s):
        super().__init__(s)
        self.acts=[s.m.actuator(_NAMES[i]).id for i in _WAVE_AXES]
        limits=np.array([s.m.joint(_NAMES[i]).range for i in _WAVE_AXES])
        poses=np.stack((self.origin[_WAVE_AXES],_WAVE_UP,_WAVE_OUT))
        if not np.all((limits[:,0]<poses)&(poses<limits[:,1])):
            raise Rejected('挥手姿态超出当前仿真模型的关节范围。')
        self.low=poses.min(axis=0)-2e-6
        self.high=poses.max(axis=0)+2e-6

    def exchange(self,target,weight):
        if weight:
            packet=super().exchange(target,weight)
        else:
            # A mode change must block further targets, but must not block
            # the zero-weight release. After a slow render, wait for the
            # client to receive this heartbeat before asking it to write.
            self.publish()
            for _ in range(4):
                if self.ctrl.state()['tick']==self.tick:break
            else:raise TimeoutError('stale release heartbeat')
            packet=self._deliver(target,0.)
        slots=_WAVE_AXES-12
        self.samples[-1].update(target_arm=target[slots].tolist(),received_arm=packet[slots].tolist())
        return packet

    def apply(self,values):
        _check(self.session)
        slots=_WAVE_AXES-12
        q=values[slots]
        if (not np.isfinite(values).all() or
            not np.allclose(np.delete(values,slots),np.delete(self.origin[12:],slots),rtol=0,atol=2e-6)
            or not np.all((self.low<=q)&(q<=self.high))
            or np.max(np.abs(q-self.q()[_WAVE_AXES]))>.055):
            raise Rejected('目标超出当前挥手动作的允许范围。')
        # Apply only the actual received DDS floats, only on the Office worker.
        s=self.session
        s.d.qpos[self.qadr[_WAVE_AXES]]=q
        s.d.ctrl[self.acts]=q
        mj.mj_forward(s.m,s.d)
        self.applied+=1
        measured=self.q()[_WAVE_AXES]
        self.samples[-1].update(applied_rad=float(measured[0]),applied_arm=measured.tolist())

    def feedback(self):
        data=super().feedback()
        if self.samples and self.samples[-1].get('state_tick')==data['tick']:
            self.samples[-1]['state_arm']=[data['q'][j] for j in _WAVE_AXES]
        return data


def _verify_wave(wire,initial,final,turns):
    """Count alternating extrema from the returned HG LowState, not loop iterations."""
    rows=wire.samples
    if not (len(rows)==wire.sent==wire.received==2+sum(_WAVE_STEPS) and
            wire.applied==len(rows)-1 and wire.released==1 and rows[-1]['weight']==0 and
            all(row['weight']==1 for row in rows[:-1])):
        raise ConnectionError('missing wave sample')
    ticks=[initial['tick']]+[r['state_tick'] for r in rows]
    if any(a>=b for a,b in zip(ticks,ticks[1:])) or ticks[-1]!=final['tick']:
        raise ConnectionError('unpaired LowState')
    errors=[]
    for row in rows[:-1]:
        if row['received_arm']!=row['applied_arm']:
            raise ConnectionError('wave application mismatch')
        errors.append(np.max(np.abs(np.array(row['state_arm'])-row['target_arm'])))
    returned=float(np.max(np.abs(np.array(initial['q'])-final['q'])))
    if max(errors)>2e-6 or returned>2e-6:
        raise ConnectionError('wave position mismatch')
    # The terminal readings are all paired with distinct received samples.
    yaw=[rows[i]['state_arm'][1] for i in turns]
    if len(yaw)!=5 or not all(d>.46 for d in -np.diff(yaw)*[1,-1,1,-1]):
        raise ConnectionError('two complete sweeps not observed')
    return dict(cycles=2,yaw_rad=yaw,ticks=[ticks[0],*[rows[i]['state_tick'] for i in turns],ticks[-1]],
                max_state_error_rad=float(max(errors)),return_error_rad=returned)


def office_wave(s,emit,report):
    """Two side-to-side waves. No image or object coordinates enter this receipt."""
    wire=None
    def outcome(phase,msg,**values):
        counts={k:getattr(wire,k,0) for k in ('sent','received','applied','released')}
        evidence=['办公室 SDK2 隔离回环 · 运动学仿真，未验证力矩、平衡或真机控制权。',
                  f"rt/arm_sdk 发送 {counts['sent']} 帧，收到 {counts['received']} 帧，应用 {counts['applied']} 帧，零权重释放 {counts['released']} 帧。"]
        if phase=='feedback':
            evidence.append('rt/lowstate 右肩偏航 q24 · '+' → '.join(f'{q:.3f}' for q in values['yaw_rad'])+' rad。')
            evidence.append(f"关节目标与原生回读最大差 {values['max_state_error_rad']:.3g} rad，回位差 {values['return_error_rad']:.3g} rad。")
        report(phase,msg,**counts,**values)
        return dict(ok=phase=='feedback',message=msg,changed=bool(counts['applied']),
                    evidence=evidence,simulation='kinematic',**counts,**values)
    try:
        _check(s)
        if not s.simulated or getattr(s,'_office_wire',None) is not None:
            return outcome('denied','当前无法启动办公室模拟挥手。')
        # Local fixture interlock only. These fields do not enter the receipt.
        st=s.project.status()
        if (not st.get('at_table') or st.get('busy',True) or st.get('held',True)
            or st.get('handle_contact') or abs(st.get('basket_lift_m',0))>.02):
            return outcome('denied','请在办公室初始空手待命姿态下挥手。')
        wire=_WaveWire(s)
        s._office_wire=wire
        emit(Update(None,None,'',progress='正在准备挥手'))
        initial=wire.connect()
        target=np.array(initial['q'][12:29])
        slots=_WAVE_AXES-12
        home=target[slots].copy()
        turns=[]
        report('sending','已读取模拟 G1 原生关节状态，准备发送挥手目标。',tick=initial['tick'])
        try:
            packet=wire.exchange(target,1.)
            report('received','隔离接收端收到挥手首帧。',q24=float(packet[24-12]))
            wire.apply(packet)
            wire.feedback()
            report('running','仿真右臂屈肘、抬手。')
            for j,(goal,n) in enumerate(zip((*_WAVE_POSES,home),_WAVE_STEPS)):
                begin=target[slots].copy()
                phase='抬手致意' if j==0 else '右臂回位' if j==5 else '挥手致意'
                for step in range(1,n+1):
                    _check(s)
                    started=time.monotonic()
                    u=step/n
                    target[slots]=begin+(goal-begin)*(u*u*(3.-2.*u))
                    wire.apply(wire.exchange(target,1.))
                    observed=wire.feedback()
                    if step in (n//2,n) or (n>20 and step in (n//4,3*n//4)):
                        f=s.capture()
                        if f.view==s.view and not s.closed.is_set():
                            emit(Update(f,None,'办公室 · SDK2',progress=phase))
                    s.cancel.wait(max(0.,.017-(time.monotonic()-started)))
                if j<5:
                    turns.append(len(wire.samples)-1)
                    report('running','已回读模拟右肩偏航。',tick=observed['tick'],q24=observed['q'][24])
        finally:
            if wire.sent and not s.closed.is_set():
                wire.exchange(wire.q()[12:29],0.)
        _check(s)
        final=wire.feedback()
        receipt=_verify_wave(wire,initial,final,turns)
        return outcome('feedback','运动学仿真中，右手已往返挥动两次并回位。',**receipt)
    except Rejected as exc:
        return outcome('unknown' if wire is not None and wire.applied else 'denied',str(exc))
    except Exception:
        return outcome('unknown','办公室 SDK2 回执不完整，未确认挥手和回位。')
    finally:
        if wire is not None:close_office(s)
