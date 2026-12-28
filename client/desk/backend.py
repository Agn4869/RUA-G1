"""Local system events and explicit MuJoCo tools. User text never enters dispatch."""
from dataclasses import dataclass
import secrets
import threading
import time

import numpy as np

from connection import LightReader, Issue, STAGES
from g1 import SimG1, ReadOnlyG1, Request
from vision import boxes, choose, valid


@dataclass
class Update:
    f: object
    target: object
    status: str
    progress: str=''
    answer: str=''
    failed: bool=False
    evidence: tuple=()


ERROR = {
    'BUSY':'控制权或双臂正在使用中。', 'NO_CONTROL':'没有控制权，请核对模拟状态。',
    'TIMEOUT':'等待反馈超时，结果未知。', 'OFFLINE':'连接已断开，已停止刷新。',
    'MODE':'当前模式不支持抱箱，请切到常规运控。', 'NO_DEPTH':'没有有效深度，已暂停任务。',
    'NO_TARGET':'没有找到可测的纸箱。', 'HOLDING':'仍在抱持，放下后再试。',
    'EMPTY_HANDS':'现在手里没有箱子。', 'UNSUPPORTED':'当前连接不支持此模拟工具。',
    'UNKNOWN':'动作结果未知，请重置模拟。', 'NO_FRAME':'未收到可用画面，已停止刷新。',
    'STALE':'取景已过期，未继续操作。', 'INVALID_ARGS':'工具参数无效，未执行操作。',
    'CANCELLED':'任务已取消。', 'RANGE':'目标超出模拟抱取范围。',
    'CAMERA_OFF':'模拟相机已关闭，激光雷达仍可独立采样。',
    'NO_ECHO':'该方向没有有效激光回波，距离未知。',
    'NOT_STABLE':'未能持续托住纸箱。', 'NOT_PLACED':'未确认纸箱放稳。',
}
PHASE = {'approach':'双臂接近','lifting':'同步抬起','lowering':'放回支撑面',
         'withdraw':'双臂撤回','interrupted':'反馈中断'}


class Failure(Exception):
    pass


def _status(s):
    if s.phase == 'interrupted':
        return '动作结果未知'
    return s.sim_mode+'   ·   '+('抱持中' if s.held else '双手空闲')


class Session:
    def __init__(self,device):
        self.device=device
        self.caps=device.send(Request('capabilities')).state.capabilities
        self.simulated=type(device) is SimG1
        self.closed=threading.Event()
        self.cancel=threading.Event()
        self._worker=threading.Lock()
        self.client=secrets.token_hex(6)
        self.focus='box'
        self.checks=[]
        self.stage_results={}
        self.problem=''

    def close(self):
        self.closed.set()
        self.cancel.set()
        self.device.close()

    def ask(self,op,key='',value='',command_id='',seq=0):
        if self.closed.is_set():
            raise Failure('OFFLINE')
        r=self.device.send(Request(op,self.client,key,value,command_id,seq))
        if not r.ok:
            raise Failure(r.code)
        return r

    def run(self,event,emit):
        """UI lifecycle only. Never parse, classify or dispatch chat here."""
        if event not in ('@open','@refresh','@state'):
            raise Failure('UNSUPPORTED')
        if self.closed.is_set() or not self._worker.acquire(False):
            return
        def post(u):
            if not self.closed.is_set():
                emit(u)
        try:
            if self.simulated:
                r=self.ask('state' if event=='@state' else 'observe')
                s,f=r.state,r.frame
                point=choose(f,self.focus,boxes(f))[0] if f is not None else None
                msg=''
                if event=='@open':
                    msg='已进入桌面模拟。'
                elif event=='@refresh' and s.outcome=='slipped':
                    msg='纸箱滑落，已停止。'
                post(Update(f,point,_status(s),answer=msg))
            else:
                self._read_light(event,post)
        except Failure as err:
            code=str(err)
            issue=None if self.simulated else getattr(self.device.reader,'issue',None)
            if issue:
                self.problem=str(issue)
                self.stage_results={k:v for k,v in self.stage_results.items() if k<issue.stage}
                self.stage_results[issue.stage]=(str(issue),False)
                self.checks=self.checks[:issue.stage]+[STAGES[issue.stage]+' · '+str(issue)]
                post(Update(None,None,'已暂停',answer=str(issue),failed=True,evidence=(self.checks[-1],)))
            else:
                post(Update(None,None,'已暂停',answer=ERROR.get(code,'观察未完成。'),failed=True))
        finally:
            self._worker.release()

    def _read_light(self,event,post):
        """Local read-only UI. No model context or tool result is produced."""
        reader=self.device.reader
        if event=='@state':
            s=self.ask('state').state
            if s.reversed_ticks or any(s.motorstate):
                msg='检测到状态异常，仅保持观察。'
            else:
                msg=('上次读取到 FSM '+str(s.fsm_id) if s.fsm_id is not None else '模式未确认')+'，真机只读。'
            post(Update(None,None,'仅观察' if getattr(reader,'camera',True) else '仅状态',
                        answer=msg,evidence=(f'状态 tick {s.tick} · {len(s.q)} 轴',)))
            return
        if event=='@open' and hasattr(reader,'diagnose'):
            def report(i,label,ok=False):
                line=STAGES[i]+' · '+label
                if ok:
                    self.checks.append(line)
                    self.stage_results[i]=(label,True)
                post(Update(None,None,'',progress=line))
            try:
                r=reader.diagnose(self.device,report)
                if getattr(reader,'state_only',False):
                    post(Update(None,None,'仅状态',answer='已连接，仅查看关节和运控状态。未打开相机。',evidence=tuple(self.checks)))
                    return
            except Issue as e:
                partial=e.stage==3 and len(self.checks)==3
                self.problem=str(e)
                self.stage_results[e.stage]=(str(e),False)
                self.checks.append(STAGES[e.stage]+' · '+str(e))
                post(Update(None,None,'仅状态' if partial else '未连接',
                            answer=('状态可读。' if partial else '')+str(e),failed=not partial,
                            evidence=tuple(self.checks)))
                return
        elif not getattr(reader,'camera',True):
            post(Update(None,None,'仅状态',answer='当前仅可查询状态，请检查相机后重新连接。'))
            return
        else:
            r=self.ask('observe')
        f=r.frame
        if f is None or f.demo:
            raise Failure('NO_FRAME')
        point=choose(f,self.focus,boxes(f))[0]
        post(Update(f,point,'仅观察',answer='状态和相机已就绪，画面仅在本机处理。' if event=='@open' else '',
                    evidence=tuple(self.checks)))


_MODES=('常规运控','走跑','零力矩','阻尼','调试')
_SCENES={
    'reset':'纸箱已回到原位，模拟已重置。', 'slippery':'已切换到极低摩擦表面。',
    'empty':'纸箱已移出视野。','depth':'模拟深度已失效，测距和抓取暂停。',
    'camera_on':'模拟相机已开启。','camera_off':'模拟相机已关闭，激光雷达独立采样。'
}
_DIRECTIONS={'left':'左侧','right':'右侧','front':'前方','back':'后方'}
_TOOLS={
    'get_state':'查询最新模拟模式、持物和接触反馈，无参数。',
    'measure':'用同帧彩色和深度测表面斜距。target 为 box（默认纸箱）、center（画面中心）、left 或 right（左侧或右侧纸箱）。',
    'scan_lidar':'用独立模拟激光雷达查指定方向最近的水平回波，target 为 front（默认）、left、right、back。无法识别物体。',
    'stop':'中止当前桌面模拟轨迹，不改变模式，无参数。',
    'hold_box':'用双臂抱起唯一可测纸箱并检查实际接触。待机时先转常规运控，无参数。',
    'drop_box':'把正在抱持的纸箱放回桌面，核实承托与松手，无参数。',
    'set_mode':'切换模拟运动模式。mode 必填，取常规运控、走跑、零力矩、阻尼或调试。',
    'set_scene':'仅在明确要求改变模拟条件时使用。action 必填，取 reset 重置、slippery 低摩擦、empty 移走纸箱、depth 深度失效、camera_on 开相机或 camera_off 关相机。'
}
_MENU={
    '移走纸箱':('set_scene',{'action':'empty'}),'低摩擦箱体':('set_scene',{'action':'slippery'}),
    '深度失效':('set_scene',{'action':'depth'}),'关闭模拟相机':('set_scene',{'action':'camera_off'}),
    '开启模拟相机':('set_scene',{'action':'camera_on'}),'重置模拟':('set_scene',{'action':'reset'}),
    '切换零力矩模式':('set_mode',{'mode':'零力矩'}),'切换常规运控':('set_mode',{'mode':'常规运控'})
}


def _local(session):
    # Check the concrete endpoint before asking for capabilities, telemetry or frames.
    return type(session) is Session and type(session.device) is SimG1 and session.simulated


def sim_tools(session):
    return dict(_TOOLS) if _local(session) and not session.closed.is_set() else {}


def _check(session):
    if session.closed.is_set():
        raise Failure('OFFLINE')
    if session.cancel.is_set():
        raise Failure('CANCELLED')


def _read(session):
    _check(session)
    r=session.ask('observe')
    _check(session)
    if r.state.source!='sim' or r.frame is None or not r.frame.demo:
        raise Failure('UNSUPPORTED')
    if not r.frame.fresh():
        raise Failure('STALE')
    return r,boxes(r.frame)


def _summary(r,found):
    s,f=r.state,r.frame
    # Explicit whitelist. No images, cloud, command UUID, owner token or local paths.
    return dict(source='sim',mode=s.sim_mode,held=bool(s.held) if s.phase!='interrupted' else None,
                phase=s.phase,outcome=s.outcome,fsm_id=s.fsm_id,contact=list(s.contact),
                elevation_cm=round(float(s.elevation)*100,1),seq=int(f.seq),camera_ok=bool(f.camera_ok),
                depth_valid=bool(valid(f.z).any()),target_count=len(found) if f.camera_ok and valid(f.z).any() else None,
                distance_cm=round(found[0].distance*100,1) if len(found)==1 else None,
                lidar_points=len(f.cloud) if f.cloud is not None else 0)


def _error(code):
    return dict(ok=False,code=code,message=ERROR.get(code,'模拟工具未完成。'))


def sim_observe(session):
    if not _local(session):
        return _error('UNSUPPORTED')
    if not session._worker.acquire(False):
        return _error('BUSY')
    try:
        return _summary(*_read(session))
    except Failure as e:
        return _error(str(e))
    finally:
        session._worker.release()


def sim_menu(session,label,emit):
    """Called only from the explicit scene menu, never with a user's chat text."""
    if type(label) is not str or label not in _MENU:
        return _error('UNSUPPORTED')
    tool,args=_MENU[label]
    return sim_execute(session,tool,args,emit)


def _validate(tool,args):
    if type(tool) is not str or tool not in _TOOLS:
        raise Failure('UNSUPPORTED')
    if type(args) is not dict or any(type(k) is not str or k not in ('target','view','mode','action')
                                     or type(v) is not str for k,v in args.items()):
        raise Failure('INVALID_ARGS')
    args={k:v for k,v in args.items() if v}
    spec={'measure':('target',('box','left','right','center'),'box'),
          'scan_lidar':('target',_DIRECTIONS,'front'),
          'set_mode':('mode',_MODES,None),'set_scene':('action',_SCENES,None)}
    if tool in spec:
        field,allowed,default=spec[tool]
        value=args.pop(field,default)
        if not args and value in allowed:
            return value
    elif not args:
        return None
    raise Failure('INVALID_ARGS')


def _lidar(f,target):
    if f.cloud is None or not len(f.cloud):
        raise Failure('NO_ECHO')
    x,y,z=f.cloud.T
    along,across={'left':(y,x),'right':(-y,x),'front':(x,y),'back':(-x,y)}[target]
    radius=np.hypot(x,y)
    # Same filters as the left-side marker in panels.Panel.topview.
    keep=(np.abs(across)<along*.1763)&(np.abs(z)<.30)&(radius>.20)&(radius<=2.5)
    if not keep.any():
        raise Failure('NO_ECHO')
    return round(float(radius[keep].min())*100,1)



def sim_execute(session,tool,args,emit):
    """Run on a GUI worker. Receipts go to the caller, never to Update.answer."""
    if not _local(session):
        return _error('UNSUPPORTED')
    try:
        value=_validate(tool,args)
    except Failure as e:
        return _error(str(e))
    if session.closed.is_set():
        return _error('OFFLINE')
    if tool=='stop':
        session.cancel.set()
        return dict(ok=True,code='CANCEL_REQUESTED',message='已请求中止桌面模拟轨迹。')
    if not session._worker.acquire(False):
        return _error('BUSY')
    try:
        return _execute(session,tool,value,emit)
    finally:
        session._worker.release()


def _execute(session,tool,value,emit):
    events=[]
    key=''
    command=''
    active=False
    r=None
    found=[]
    point=None

    def sample(phase=''):
        nonlocal r,found,point
        r,found=_read(session)
        point,label=choose(r.frame,session.focus,found)
        _check(session)
        emit(Update(r.frame,point,_status(r.state),progress=phase))
        _check(session)
        return label

    def result(message,code='OK',**extra):
        receipt=dict(ok=code=='OK',code=code,message=message,evidence=list(events),**extra)
        if r is not None and code not in ('CANCELLED','OFFLINE','UNKNOWN','TIMEOUT','STALE'):
            receipt['state']=_summary(r,found)
        return receipt

    def release():
        nonlocal key
        session.ask('release',key)
        key=''
        events.append('已归还模拟控制权')

    try:
        _check(session)
        if tool=='set_scene':
            if value=='reset':
                session.ask('reset')
                session.focus='box'
            else:
                session.ask('fault',value=value)
            sample()
            return result(_SCENES[value])

        if tool=='get_state':
            sample()
            s=r.state
            if s.phase=='interrupted':
                raise Failure('UNKNOWN')
            events.append(f'状态 tick {s.tick} · {len(s.q)} 轴')
            return result(s.sim_mode+'，'+('双手正抱着纸箱。' if s.held else '双手空闲。'))

        if tool=='scan_lidar':
            sample()
            cm=_lidar(r.frame,value)
            events.append(f'第 {r.frame.seq} 帧 · 模拟 MID360，方向 ±10°，相对高度 ±30 厘米')
            return result(f'{_DIRECTIONS[value]}最近回波水平距离约 {cm:.1f} 厘米。',
                          target=value,horizontal_cm=cm)

        if tool=='measure':
            session.focus=value
            label=sample()
            if not r.frame.camera_ok:
                raise Failure('CAMERA_OFF')
            if not valid(r.frame.z).any():
                raise Failure('NO_DEPTH')
            if not point:
                return result(label,'NO_TARGET')
            cm=round(point.distance*100,1)
            events.append(f'第 {r.frame.seq} 帧 · 测点 ({point.u}, {point.v})，表面斜距 {cm:.1f} 厘米')
            if r.state.ray_m and value!='center' and len(found)==1:
                events.append(f'独立仿真射线复核 {r.state.ray_m*100:.1f} 厘米')
            return result(f'{label}距相机约 {cm:.1f} 厘米。',target=value,distance_cm=cm,
                          depth_cm=round(float(point.xyz[2])*100,1))

        key=session.ask('acquire').key
        _check(session)
        state=session.ask('confirm',key).state
        events.append('已取得并确认模拟控制权')
        _check(session)
        if tool=='set_mode':
            session.ask('mode',key,value)
            release()
            sample()
            if r.state.sim_mode!=value:
                raise Failure('UNKNOWN')
            return result('已切换到'+value+'模式。')

        if tool not in ('hold_box','drop_box'):
            raise Failure('UNSUPPORTED')
        hold=tool=='hold_box'
        if state.phase=='interrupted':
            raise Failure('UNKNOWN')
        if state.held==hold:
            raise Failure('HOLDING' if hold else 'EMPTY_HANDS')
        if state.sim_mode=='待机':
            session.ask('mode',key,'常规运控')
            events.append('模拟待机已转为常规运控')
        elif state.sim_mode!='常规运控':
            raise Failure('MODE')
        session.focus='box'
        sample('核对目标与支撑')
        events.append(f'第 {r.frame.seq} 帧 · 发现 {len(found)} 个候选')
        if not r.frame.camera_ok:
            raise Failure('CAMERA_OFF')
        if not valid(r.frame.z).any():
            raise Failure('NO_DEPTH')
        if len(found)!=1 or point is None:
            raise Failure('NO_TARGET')
        command=secrets.token_hex(8)
        _check(session)
        session.ask('command',key,'hold' if hold else 'drop',command,r.frame.seq)
        active=True
        deadline=time.monotonic()+12
        while True:
            session.cancel.wait(.06)
            _check(session)
            if time.monotonic()>deadline:
                raise Failure('TIMEOUT')
            sample(PHASE.get(r.state.phase,'等待反馈'))
            s=r.state
            if s.last_id!=command or s.outcome=='unknown':
                raise Failure('UNKNOWN')
            if s.outcome in ('failed','slipped','completed'):
                active=False
                release()
                events.append('命令编号与反馈一致')
                if s.outcome!='completed':
                    raise Failure('NOT_STABLE' if hold else 'NOT_PLACED')
                if s.held!=hold or len(found)!=1:
                    raise Failure('UNKNOWN')
                if hold:
                    if s.contact!=(1,1,0) or len(s.normal_forces)!=2 or not all(
                            a.get('root',0)>0 and not a.get('wrist',0) for a in s.normal_forces):
                        raise Failure('NOT_STABLE')
                    events.append('两侧掌根持续承力，腕壳未承力，箱底离桌')
                    return result(f'双手掌根已抱起纸箱，箱体上升约 {s.elevation*100:.1f} 厘米。')
                if s.contact!=(0,0,1) or abs(s.elevation)>=.008:
                    raise Failure('NOT_PLACED')
                events.append('纸箱接触桌面，双手已脱离')
                return result('箱子已放回桌面，双手已松开。')
    except Failure as e:
        code=str(e)
        if active:
            events.append('动作中断，结果未知，需重置模拟')
        elif key and not session.closed.is_set():
            try:
                release()
            except Failure:
                events.append('未确认归还控制权')
        msg=ERROR.get(code,'模拟请求未完成。')
        if active and code=='CANCELLED':
            msg='已中断模拟轨迹，动作结果未知，请重置模拟。'
        return result(msg,code)
    finally:
        if key and not session.closed.is_set():
            # SimG1 refuses release while moving. Its simulated lease loss
            # clears both action interpolators and latches unknown outcome.
            if active:
                session.device.send(Request('fault',session.client,value='loss'))
            else:
                session.device.send(Request('release',session.client,key))


def connect(simulated,profile=None):
    if not simulated and profile is None:
        raise ValueError("请先配置真机连接。")
    return Session(SimG1() if simulated else ReadOnlyG1(LightReader(profile)))
