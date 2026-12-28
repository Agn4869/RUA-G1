"""Desktop SDK2 simulation. Only Controller.write can send arm samples."""
from dataclasses import replace
from pathlib import Path
import json, threading, time
import numpy as np
from backend import Session,Update
from g1 import Reply
from vision import boxes,choose,valid
from native.controller import Controller
from native.receiver import Receiver

# Offline IK keyframes from Physics.pose for this one tabletop fixture.
POSES=np.array(json.loads(Path(__file__).with_name('box_poses.json').read_text('utf8')))
SCENES={'关闭模拟相机':'camera_off','开启模拟相机':'camera_on','移走纸箱':'empty','低摩擦箱体':'slippery','深度失效':'depth','模拟占用':'busy',
        '解除占用':'free','断开接收端':'disconnect'}
for name in ('常规运控','零力矩','阻尼','调试','走跑'):
    SCENES['切换'+name+('模式' if name!='常规运控' else '')]=name

MODES=('常规运控','走跑','零力矩','阻尼','调试')
FIXTURES=('empty','slippery','depth','camera_off','camera_on','busy','free')
TARGETS=('box','center','left','right')

class Denied(Exception):pass

class SdkSession(Session):
    simulated=True
    def __init__(self):
        self.closed=threading.Event()
        self.cancel=threading.Event()
        self._operation=threading.Lock()
        self.receiver=Receiver()
        self.ctrl=None
        self.memory=[]
        self.focus='box'
        self.audit=None  # enabled only by the synthetic test
        self.stats={}
        self.last_tick=-1
        self.observed_held=False
        self.closing=None

    def log(self,kind,**fields):
        if self.audit:self.audit(dict(event=kind,monotonic=round(time.monotonic(),6),**fields))

    def close(self):
        if self.closed.is_set():return
        self.closed.set()
        self.cancel.set()
        def finish():
            try:
                if self.ctrl:self.ctrl.close()
            finally:self.receiver.close()
        self.closing=threading.Thread(target=finish,daemon=True)
        self.closing.start()

    def check(self):
        if self.closed.is_set():raise ConnectionError('closed')

    def native(self):
        self.check()
        data=self.ctrl.state()
        if data['tick']<=self.last_tick:raise TimeoutError('stale')
        self.last_tick=data['tick']
        self.log('rt/lowstate + LocoClient',**data)
        return data

    def sample(self,frame=False):
        self.check()
        s,f,stats=self.receiver.read(frame)
        self.stats=stats
        self.log('receiver',tick=s.tick,frame=f.seq if f else None,contacts=list(s.contact),
                 forces=list(s.normal_forces),owner=s.handover,**stats)
        return s,f,stats

    def ask(self,op):
        if op not in ('observe','state'):raise ValueError('SDK2 read only')
        s,f,stats=self.sample(op=='observe')
        if s.source!='sim' or (op=='observe' and (f is None or not f.demo)):
            raise ConnectionError('expected isolated simulation')
        wire=self.native()
        if abs(wire['tick']-s.tick)>1200:raise TimeoutError('state skew')
        for key in ('fsm_id','fsm_mode'):
            if wire['codes'][int(key=='fsm_mode')]:wire[key]=None
        if wire['fsm_id']!=s.fsm_id or wire['fsm_mode']!=s.fsm_mode:
            raise ConnectionError('RPC mismatch')
        measured=stats['stable']>=.25 and s.contact==(1,1,0)
        return Reply('OK',replace(s,held=measured,**wire),frame=f)

    def run(self,event,emit):
        """Only internal events. A chat turn must go through the model's tools."""
        if event not in ('@open','@refresh','@state'):
            raise ValueError('SDK2 requires an explicit tool')
        return self.invoke(event,emit,system=True)

    def invoke(self,task,emit,fixture='',system=False):
        if not self._operation.acquire(blocking=False):
            return _failure('BUSY','上一项 SDK2 操作仍在进行。')
        try:
            self.check()
            if task=='@open':
                if self.ctrl is not None:raise Denied('SDK2 已连接。')
                emit(Update(None,None,'',progress='正在启动虚拟 G1 和 SDK2'))
                self.receiver.start()
                self.check()
                self.sample(True)  # discard the slow first GL frame
                self.check()
                self.ctrl=Controller(self.receiver.pid)
                if self.closed.is_set():
                    self.ctrl.close()
                    raise ConnectionError('closed')
                self.log('connected',bridge_pid=self.receiver.pid,receiver_pid=self.receiver.process.pid,domain=79,nic='lo')
            if self.ctrl is None:raise Denied('请先启动虚拟 G1。')
            if task=='observe':
                r=self.ask('observe')
                return _snapshot(r.state,r.frame,boxes(r.frame))
            if not system and self.cancel.is_set():
                return _failure('CANCELLED','操作已取消，未发送新目标。')
            if task=='fixture':
                if not self.receiver.fixture(fixture):raise Denied('场景设置失败，请先解除占用。')
                if fixture=='disconnect':raise ConnectionError('fixture disconnected')
                # The empty fixture replaces mjData, so its clock restarts at zero.
                if fixture=='empty':self.last_tick=-1
                time.sleep(.12)
            return self.perform(task,emit,fixture,system)
        except Denied as e:
            if system:emit(Update(None,None,'动作未完成',answer=str(e)))
            return _failure('DENIED',str(e))
        except Exception as e:
            self.log('error',error=type(e).__name__)
            msg='SDK2 未能启动，请检查本机 WSL 环境。' if task=='@open' else 'SDK2 反馈中断，结果未知，请重置模拟。'
            try:emit(Update(None,None,'SDK2 已停止',answer=msg if system else '',failed=True))
            finally:self.close()
            return _failure('DISCONNECTED',msg)
        finally:
            self._operation.release()

    def perform(self,task,emit,fixture,system):
        r=self.ask('observe')
        s,f=r.state,r.frame
        found=boxes(f)
        if task in TARGETS or task=='plan':
            self.focus=task if task in TARGETS else 'box'
        point,label=choose(f,self.focus,found)
        rpc=f'FSM {s.fsm_id} / {s.fsm_mode}' if s.fsm_id is not None else 'FSM 未知'
        notes=[f'SDK2 · lo / 79 · {rpc} · LowState tick {s.tick}']
        before=self.stats
        initial_tick=s.tick
        def answer(msg,code='OK',**values):
            status=s.sim_mode+(' · 抱持中' if s.held else '')
            emit(Update(f,point,status,answer=msg if system else '',evidence=tuple(notes)))
            if task in ('plan','drop','arm'):
                values.update(start_tick=initial_tick,**{k:self.stats[k]-before[k] for k in
                                                   ('received','applied','denied','released')})
            # The GUI shows at most six lines. Keep final feedback and release.
            evidence=[notes[0],*notes[-5:]] if len(notes)>6 else list(notes)
            return dict(ok=code=='OK',message=msg,code=code,state=_snapshot(s,f,found),evidence=evidence,**values)
        if task=='@open':
            return answer('已连上独立虚拟 G1，可以测距或抱箱。')
        if task=='@refresh':
            lost=self.observed_held and not s.held
            self.observed_held=s.held
            return answer('物理反馈显示抱持已丢失。' if lost else '')
        if task=='fixture':
            notes.append('接收端模拟场景设置，未调用原厂切换 RPC。')
            if fixture=='camera_off':return answer('相机已关闭，激光雷达独立采样。')
            if fixture=='camera_on':return answer('模拟相机已开启。')
            return answer('模拟场景已更新，'+rpc+'。',fixture=fixture)
        if task in ('state','@state'):
            notes.append(f'原生 q15 {s.q[15]:.4f} rad · 模拟控制权 {s.handover}')
            return answer(f'{rpc}，'+('双掌根仍在承力。' if s.held else '未检测到稳定抱持。'))
        if task=='lidar':
            return _scan(f,fixture,answer)
        if task in TARGETS or task=='plan':
            if not f.camera_ok or not f.fresh() or not valid(f.z).any():
                return answer('没有新鲜有效深度，未发动作。','NO_DEPTH')
            if not point:return answer(label,'NO_TARGET')
            cm=round(point.distance*100,1)
            notes.append(f'相机第 {f.seq} 帧 · ({point.u}, {point.v}) · 表面斜距 {cm:.1f} 厘米')
            if s.ray_m and self.focus!='center':notes.append(f'仿真评估 · 射线 {s.ray_m*100:.1f} 厘米，不参与选点')
            if task!='plan':return answer(f'{label}距相机约 {cm:.1f} 厘米。',distance_cm=cm,target=task)
        if task not in ('plan','drop','arm'):raise Denied('不支持此操作。')
        if s.fsm_id!=501 or s.fsm_mode!=0 or s.mode_pr!=0 or any(s.motorstate):
            notes.append('本机联调限 501 / 0、PR 0、无关节故障。')
            return answer('当前模式或关节状态不适用，未发动作。','DENIED')
        if s.held and task!='drop':return answer('当前正在抱持，请先放下。','DENIED')
        if not s.held and task=='drop':return answer('未确认稳定抱持，未发动作。','DENIED')
        if task=='plan' and (len(found)!=1 or not .34<point.distance<.43 or abs(point.u-320)>55):
            return answer('目标超出本场景预设抓取范围，未发动作。','DENIED')
        if task=='arm':
            start=np.array(s.q[12:29])
            goal=start.copy()
            goal[3]-=.12
            if goal[3]<-.5:return answer('达到本次模拟抬臂范围，未继续。','DENIED')
            path=[start,goal]
        else:
            path=list(POSES if task=='plan' else POSES[::-1])
            if np.max(np.abs(np.array(s.q[12:29])-path[0]))>.25:
                return answer('起始姿态偏离预设轨迹，请重置模拟。','DENIED')
            path[0]=np.array(s.q[12:29])
        notes.append('已核对模式与起姿，使用本场景预设关节轨迹。')
        try:
            result=self.drive(path,task,emit,notes)
        except Denied as err:
            notes.append(str(err))
            current=self.ask('observe')
            s,f=current.state,current.frame
            found=boxes(f)
            point,_=choose(f,'box',found)
            notes.append(f'接收端 · 拒绝计数 {self.stats["denied"]} · 交接 {s.handover}')
            return answer(str(err),'CANCELLED' if self.cancel.is_set() else 'DENIED')
        s,f=result.state,result.frame
        self.observed_held=s.held
        found=boxes(f)
        point,_=choose(f,'box',found)
        if task=='arm':
            return answer(f'左肩实测从 {path[0][3]:.3f} 转至 {s.q[15]:.3f} 弧度。',before_rad=float(path[0][3]),after_rad=s.q[15])
        notes.append(f'物理评估 · 左手、右手、桌面接触 {s.contact} · 稳定 {self.stats["stable"]:.2f} 秒')
        if task=='drop':
            ok=s.contact==(0,0,1) and abs(s.elevation)<.008
            return answer('已放回桌面，双手脱离。' if ok else '未确认放稳，请检查场景。','OK' if ok else 'UNCONFIRMED')
        return answer(f'双掌根已抱起纸箱，箱体升高 {s.elevation*100:.1f} 厘米。' if s.held else '没有形成稳定抱持，未确认抓起。','OK' if s.held else 'UNCONFIRMED')

    def write(self,target,weight):
        self.check()
        # Cancellation blocks new targets, never the zero-weight release.
        if weight and self.cancel.is_set():raise Denied('已取消发送，请核对当前姿态。')
        if not self.ctrl.write(target,weight):raise ConnectionError('write')
        self.log('rt/arm_sdk',target=list(target),weight=weight)

    def drive(self,path,task,emit,notes):
        before=self.stats
        start=self.last_tick
        sent=0
        goal=path[0]
        def verify(stats,active=True):
            if stats['locked'] or stats['denied']>before['denied']:
                code=stats['code']
                raise Denied({'BUSY':'接收端控制权被占用，动作被拒绝。','MODE_OR_LOAD':'接收端模式不适用，已拒绝。'}.get(code,'接收端拒绝或失权，动作结果未知。'))
            if active and stats['applied']<=before['applied']:raise Denied('未收到接收端执行反馈，结果未知。')
        try:
            emit(Update(None,None,'',progress='SDK2 正在请求模拟控制权'))
            self.write(goal,1.)
            sent+=1
            time.sleep(.09)
            _,_,stats=self.sample()
            verify(stats)
            notes.append('rt/arm_sdk 首帧由接收端接收，模拟控制权已确认。')
            for j,(a,b) in enumerate(zip(path,path[1:])):
                phase=('双臂合拢','同步抬起')[j] if task=='plan' else ('降低箱体','撤回双手')[j] if task=='drop' else '抬左臂'
                emit(Update(None,None,'',progress='SDK2 · '+phase))
                for i in range(1,49):
                    u=i/48
                    goal=a+(b-a)*u*u*(3-2*u)
                    self.write(goal,1.)
                    sent+=1
                    if i%4==0:
                        _,_,stats=self.sample()
                        verify(stats)
                        wire=self.native()
                        if wire['mode_pr']!=0 or wire['fsm_id']!=501 or wire['fsm_mode']!=0 or any(wire['motorstate']):
                            raise Denied('模式或关节状态发生变化，动作结果未知。')
                    if i in (24,48):
                        mid,frame,stats=self.sample(True)
                        verify(stats)
                        target,_=choose(frame,'box',boxes(frame))
                        emit(Update(frame,target,'SDK2 · '+phase,progress=phase))
                    if self.closed.wait(.018):raise ConnectionError('closed')
            for _ in range(12):
                self.write(goal,1.)
                sent+=1
                time.sleep(.035)
            time.sleep(.07)
            _,_,stats=self.sample()
            verify(stats)
            notes.append(f'有效目标发送 {sent} 帧，接收 {stats["received"]-before["received"]} 帧，应用 {stats["applied"]-before["applied"]} 帧。')
            if stats['received']-before['received']!=sent or stats['applied']-before['applied']!=sent:
                raise Denied('接收或应用帧数不一致，请核对物理状态，结果未知。')
        finally:
            if sent and not self.closed.is_set():
                self.write(goal,0.)
                time.sleep(.11)
        after=self.ask('observe')
        stats=self.stats
        verify(stats)
        if stats['released']<=before['released'] or after.state.handover!='idle':
            raise Denied('未确认接收端归还控制权，结果未知。')
        if self.cancel.is_set():raise Denied('已中止并归还模拟控制权，请核对当前姿态。')
        delta=np.abs(np.array(after.state.q[12:29])-path[0])
        err=np.max(np.abs(np.array(after.state.q[12:29])-goal))
        k=int(np.argmax(delta))
        notes.append(f'原生 tick {start} → {after.state.tick} · q{k+12} {path[0][k]:.3f} → {after.state.q[k+12]:.3f} rad · 已归还')
        if after.state.mode_pr!=0 or any(after.state.motorstate) or after.state.tick<=start or delta[k]<.02 or err>.09 or after.state.fsm_id!=501 or after.state.fsm_mode!=0:
            raise Denied('原生关节未达到预期，动作结果未知。')
        return after


def _failure(code,message):
    return dict(ok=False,code=code,message=message)


def _snapshot(s,f,found):
    depth=bool(f.fresh() and f.camera_ok and valid(f.z).any())
    return dict(source='sdk2_sim',mode=s.sim_mode,fsm_id=s.fsm_id,fsm_mode=s.fsm_mode,
                mode_pr=s.mode_pr,tick=s.tick,handover=s.handover,held=s.held,contact=list(s.contact),
                elevation_cm=round(s.elevation*100,1),left_shoulder_rad=round(s.q[15],4),
                camera_ok=f.camera_ok,depth_valid=depth,seq=f.seq,target_count=len(found) if depth else None,
                lidar_points=0 if f.cloud is None else len(f.cloud))


def _scan(f,target,answer):
    from backend import _lidar,Failure
    try:
        if not f.fresh():raise Failure('NO_ECHO')
        cm=float(_lidar(f,target))
    except Failure:
        return answer('指定方向没有有效激光回波。','NO_ECHO')
    direction={'left':'左','right':'右','front':'前','back':'后'}[target]
    return answer(f'模拟激光雷达{direction}方最近水平回波约 {cm:.1f} 厘米。',target=target,distance_cm=cm)


def sdk_tools(session):
    if type(session) is not SdkSession:return {}
    return dict(get_state='查询虚拟 G1 的 SDK2 原生状态、模拟控制权和物理抱持反馈。无参数。',
                measure='相机深度测距。target 为 box（默认纸箱）、left、right 或 center（画面中心）。',
                scan_lidar='模拟激光雷达最近水平回波。target 为 front（默认）、left、right 或 back。',
                raise_left_arm='用 SDK2 把模拟 G1 左臂小幅抬起一次，核验关节反馈。无参数。',
                hold_box='用 SDK2 执行固定双臂轨迹尝试抱起唯一纸箱，核验物理反馈。无参数。',
                drop_box='用 SDK2 将抱持中的纸箱放回桌面，核验接触。无参数。',
                stop='中止本次模拟目标发送，不改变模式。无参数。',
                set_mode='仅设置模拟接收端模式，非原厂模式切换。mode 必填，可选 '+ '、'.join(MODES)+'。',
                set_scene='仅设置模拟场景。action 必填，可选 empty 移走纸箱、slippery 低摩擦、depth 深度失效、camera_off 关相机、camera_on 开相机、busy 占用、free 解除占用。')


def sdk_observe(session):
    if type(session) is not SdkSession:return _failure('UNSUPPORTED','仅支持隔离 SDK2 模拟。')
    return session.invoke('observe',lambda u:None)


def sdk_execute(session,tool,args,emit):
    """Strict simulation-only tool boundary. No GUI answer is generated here."""
    invalid=_failure('INVALID','不支持该工具或参数，未执行。')
    if type(tool) is not str or tool not in sdk_tools(session) or type(args) is not dict:
        return invalid
    if any(type(k) is not str or type(v) is not str for k,v in args.items()):return invalid
    if tool in ('measure','scan_lidar') and args.keys()<= {'target'}:
        if tool=='measure':
            target=args.get('target','box')
            if target in TARGETS:return session.invoke(target,emit)
        else:
            target=args.get('target','front')
            if target in ('left','right','front','back'):return session.invoke('lidar',emit,target)
    elif tool=='set_mode' and args.keys()=={'mode'} and args['mode'] in MODES:
        return session.invoke('fixture',emit,args['mode'])
    elif tool=='set_scene' and args.keys()=={'action'} and args['action'] in FIXTURES:
        return session.invoke('fixture',emit,args['action'])
    elif not args:
        if tool=='stop':
            session.cancel.set()
            return dict(ok=True,code='CANCEL_REQUESTED',message='已请求停止发送新的模拟目标。')
        task={'get_state':'state','raise_left_arm':'arm','hold_box':'plan','drop_box':'drop'}.get(tool)
        if task:return session.invoke(task,emit)
    return invalid


def sdk_menu(session,label,emit):
    """Private GUI click contract. Disconnect is deliberately not a model action."""
    if type(session) is not SdkSession or type(label) is not str or label not in SCENES:
        return _failure('INVALID','未知模拟设置。')
    return session.invoke('fixture',emit,SCENES[label])
