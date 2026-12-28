"""Isolated Office-only single-axis preview. Never routes to a Light reader."""
import math
import time

import mujoco as mj
import numpy as np

from backend import Update
from native.office_sdk import (_OfficeWire, _NAMES, _check, Rejected, close_office)

def snapshot(s):
    ids=[int(s.m.joint(name).qposadr[0]) for name in _NAMES[15:]]
    return tuple(float(v) for v in s.d.qpos[ids])

def _contacts(m,d,arm_bodies):
    contacts={}
    for c in d.contact:
        if any(m.geom_bodyid[g] in arm_bodies for g in c.geom):
            pair=tuple(sorted(map(int,c.geom)))
            contacts[pair]=min(contacts.get(pair,0.),float(c.dist))
    return contacts

class JointWire(_OfficeWire):
    def __init__(self,s,axis,goal):
        if type(axis)!=int or axis not in range(15,29) or type(goal) not in (int,float) or not -360<=goal<=360:
            raise Rejected('只支持双臂 14 轴，角度必须是有限数值。')
        super().__init__(s)
        self.axis=axis
        self.act=s.m.actuator(_NAMES[axis]).id
        self.goal=math.radians(goal)
        self.start_q=float(self.origin[axis])
        change=abs(self.goal-self.start_q)
        if not math.radians(.04)<=change<=math.radians(15)+1e-8:
            raise Rejected('仿真单次变化须在 0.04° 至 15° 之间。')
        joint=s.m.joint(_NAMES[axis])
        bounds=[joint.range]
        actuator=s.m.actuator(_NAMES[axis])
        if actuator.ctrllimited[0]:bounds.append(actuator.ctrlrange)
        if any(not lo<self.goal<hi for lo,hi in bounds):
            raise Rejected('超出模型关节或执行器范围。')
        u=np.linspace(0.,1.,17)
        self.path=self.start_q+(self.goal-self.start_q)*u*u*(3-2*u)
        self.path=np.r_[self.path,self.path[-2::-1]]
        # Check all samples on scratch data, never use the preview as a receipt.
        tmp=mj.MjData(s.m)
        tmp.qpos[:]=s.d.qpos
        tmp.mocap_pos[:]=s.d.mocap_pos
        tmp.mocap_quat[:]=s.d.mocap_quat
        bodies={s.m.joint(_NAMES[i]).bodyid[0] for i in range(15,29)}
        for i in range(1,s.m.nbody):
            if s.m.body_parentid[i] in bodies:bodies.add(i)
        initial=_contacts(s.m,s.d,bodies)
        for q in self.path[:17]:
            tmp.qpos[self.qadr[axis]]=q
            mj.mj_forward(s.m,tmp)
            after=_contacts(s.m,tmp,bodies)
            if any(pair not in initial or depth<initial[pair]-.0001 for pair,depth in after.items()):
                raise Rejected('模型检查发现手臂新增接触或挤压，请缩小角度或换方向。')

    def apply(self,values):
        _check(self.session)
        i=self.axis
        q=values[i-12]
        expected=self.origin[12:].copy()
        expected[i-12]=self.path[self.applied]
        if (not np.allclose(values,expected,rtol=0,atol=2e-6)
            or abs(q-self.q()[i])>.03):
            raise Rejected('关节与本轮轨迹不符，已停止。')
        s=self.session
        s.d.qpos[self.qadr[i]]=q
        s.d.ctrl[self.act]=q
        mj.mj_forward(s.m,s.d)
        self.samples[-1]['applied_rad']=float(self.q()[i])
        self.applied+=1

    def exchange(self,target,weight):
        if weight:return super().exchange(target,weight)
        # A release never commands a pose. Do not continue motion after cancellation.
        self.publish()
        for _ in range(4):
            if self.ctrl.state()['tick']==self.tick:break
        else:raise TimeoutError('release')
        return self._deliver(target,0.)

def trial(s,axis,goal,emit,report):
    from office_session import OfficeSession,Viewer
    if type(s) is not OfficeSession or not s.simulated:
        return dict(ok=False,message='仅限办公室仿真。',sent=0)
    wire=None
    def result(ok,msg,**fields):
        counts={k:getattr(wire,k,0) for k in ('sent','received','applied','released')}
        return dict(ok=ok,message=msg,**counts,**fields)
    try:
        _check(s)
        st=s.project.status()
        if (isinstance(s.project,Viewer) or getattr(s,'_office_wire',None) is not None
                or not st.get('at_table') or st.get('busy',True) or st.get('held',True)
                or st.get('handle_contact') or abs(st.get('basket_lift_m',0))>.02
                or getattr(s.project,'_stopped',False) or getattr(s.project,'_tool_closed',False)):
            raise Rejected('仅允许在果篮桌旁空手待命时试调。')
        wire=JointWire(s,axis,goal)
        s._office_wire=wire
        first=wire.connect()
        _check(s)
        target=np.array(first['q'][12:29])
        report('sending','发送单轴试调轨迹',f'仿真域 79 · q{axis} → {goal:.2f}°',step=1)
        try:
            for i,value in enumerate(wire.path):
                _check(s)
                target[axis-12]=value
                wire.apply(wire.exchange(target,1.))
                state=wire.feedback()
                if i==0:report('received','隔离接收端已收到首帧','rt/arm_sdk',step=1)
                if i==16:peak=math.degrees(state['q'][axis])
                if i%4==0:
                    _check(s)
                    s.arm_snapshot=tuple(state['q'][15:29])
                    f=s.capture()
                    if f.view==s.view:
                        emit(Update(f,None,'办公室 · SDK2',progress='试调中' if i<16 else '核对目标' if i==16 else '正在回位'))
                    report('running','核对关节回读',f"q{axis}  {math.degrees(state['q'][axis]):.2f}° · tick {state['tick']}",step=1)
                s.cancel.wait(.55 if i==16 else .022)
        finally:
            if wire.sent and not s.closed.is_set():wire.exchange(wire.q()[12:29],0.)
        _check(s)
        end=wire.feedback()
        rows=wire.samples
        if not (wire.sent==wire.received==len(rows)==34 and wire.applied==33 and wire.released==1
                and all(a['state_tick']<b['state_tick'] for a,b in zip(rows,rows[1:]))
                and abs(peak-goal)<.0002 and np.allclose(first['q'],end['q'],atol=2e-6,rtol=0)):
            raise ConnectionError()
        return result(True,f'仿真 q{axis} 到达 {peak:.2f}°，已回位。',peak=peak,
                      start=math.degrees(first['q'][axis]),end=math.degrees(end['q'][axis]),
                      error=peak-goal,tick=end['tick'])
    except Rejected as err:
        return result(False,str(err))
    except Exception:
        return result(False,'SDK2 反馈不完整，未确认回位。' if wire and wire.sent else '未建立隔离 SDK2 通道，未执行。')
    finally:
        if wire:close_office(s)
        if s.project and not s.closed.is_set():
            s.arm_snapshot=snapshot(s)
            s.save_skills(dict(s.project.status()))
