"""Board preview and a separately initiated, non-replayable station request."""
import json,math,secrets,time,threading
from dataclasses import dataclass
from g1 import ReadOnlyG1
from backend import Session

@dataclass(frozen=True)
class Preview:
    axis:int
    goal:float
    speed:float

class Permit:
    """A short-lived request ticket, never a site motion authorization."""
    def __init__(self,session,target,req,tick):
        self.session=session
        self.target=target
        self.expiry=time.monotonic()+3
        self.used=threading.Event()
        self.lock=threading.Lock()
        self.packet=dict(req,tick=tick,op='execute')
        self.epoch=session.device.reader.state_epoch
    def valid(self,s,t):
        return (s is self.session and self.target==t and time.monotonic()<self.expiry
                and not self.used.is_set() and not s.cancel.is_set() and not s.closed.is_set()
                and s.device.reader.request_arm and s.device.reader.state_only and self.epoch==s.device.reader.state_epoch
                and eligible(s.device))
    def consume(self,reader):
        with self.lock:
            if self.session.device.reader is not reader or not self.valid(self.session,self.target):raise ValueError()
            self.used.set()
            return json.dumps(self.packet,allow_nan=False).encode('ascii')+b'\n'

class ShoulderStep(Permit):
    """Operator's single relative request. Cannot create an arm permit."""
    def __init__(self,session,delta,manual=False):
        if getattr(session.device.reader,'range_policy',1)==2:
            from ranges import allowed
            if not allowed(session.device.current.q[15:29],delta):raise ValueError()
        elif len(delta)!=7 or max(map(abs,delta))<.5 or any(abs(x)>y for x,y in zip(delta,(2,1,1,2,2,2,5))):raise ValueError()
        reader=session.device.reader
        if (type(session)!=Session or type(session.device)!=ReadOnlyG1 or session.simulated
            or not reader.state_only or not reader.request_arm or not eligible(session.device)
            or getattr(reader,'step_used',False)):raise ValueError()
        self.home=threading.Event()
        self.phase='starting';self.phase_at=time.monotonic()
        req=dict(v=1,id=secrets.token_hex(16),delta=list(delta),manual=manual)
        super().__init__(session,Preview(22,tuple(delta),1.),req,session.device.current.tick)
        self.packet['op']='arm14' if getattr(reader,'range_policy',1)==2 else 'arm7'
    def consume(self,reader):
        if getattr(reader,'step_used',False):raise ValueError()
        raw=super().consume(reader)
        reader.step_used=True
        return raw

def eligible(dev):
    s=dev.current
    return bool(s.link and (s.fsm_id,s.fsm_mode)==(501,0) and tuple(s.codes[:2])==(0,0)
                and not s.mode_pr and len(s.motorstate)==29 and not any(s.motorstate)
                # Light's repeat count accumulates within a stream. ReadOnlyG1
                # marks state_delay infinite on a non-advancing poll boundary.
                and s.repeats>=0 and not s.reversed_ticks and dev.state_delay<=5
                and time.monotonic()-dev.state_time<5)

def send_preview(session,target):
    def fail(text):
        return dict(ok=False,message=text,sent_motion=False)
    if (type(session)!=Session or type(session.device)!=ReadOnlyG1 or session.simulated
        or type(target)!=Preview or type(target.axis)!=int or target.axis not in range(15,29)
        or type(target.goal) not in (float,int) or not -180<=target.goal<=180
        or type(target.speed) not in (float,int) or not 0<target.speed<=30):
        return fail('目标参数或连接不适用。')
    if not session._worker.acquire(False):return fail('正在读取状态，未提交。')
    try:
        if session.closed.is_set() or session.cancel.is_set():return fail('会话已结束。')
        dev=session.device
        epoch=dev.reader.state_epoch
        state=session.ask('state').state
        if epoch!=dev.reader.state_epoch:return fail('状态读取曾中断，目标已作废。请重新预检。')
        if dev.state_delay>5 or not state.link:return fail('状态过期，未提交。')
        msg=dict(v=1,id=secrets.token_hex(16),op='preview',tick=state.tick,axis=target.axis,
                 degrees=target.goal,speed_dps=target.speed)
        if session.closed.is_set() or session.cancel.is_set():return fail('已取消。')
        data=json.dumps(msg,separators=(',',':'),allow_nan=False).encode('ascii')+b'\n'
        raw=dev.reader._run(2,arm_preview=data)
        if session.closed.is_set() or session.cancel.is_set():return fail('会话变化，忽略回执。')
        if len(raw)>2048:raise ValueError()
        r=json.loads(raw)
        if (r.get('status')!='PREVIEW' or r.get('id')!=msg['id'] or r.get('v')!=1 or r.get('received') is not True
            or r.get('writes')!=0 or r.get('verified') is not False
            or any(r[k]!=msg[k] for k in ('axis','degrees','speed_dps'))
            or not 0<r['tick']-state.tick<=5000 or 'STALE' in r['reasons']
            or not all(math.isfinite(r[k]) for k in ('current','delta'))
            or abs(r['current']+r['delta']-target.goal)>.001):
            raise ValueError()
        modes=(r['fsm'],r['mode'])
        if any(v is not None and type(v)!=int for v in modes):raise ValueError()
        mode='未知' if None in modes else f'{modes[0]}/{modes[1]}'
        reasons={'MODE':'模式不适用','MOTOR':'关节异常','NO_CHANGE':'角度未变','NO_SUPERVISOR':'未接入运动执行端',
                 'ACTIVE_COMMAND':'检测到手臂指令或保持状态','ENDPOINT':'手臂通信端点需核实','ACTION_UNKNOWN':'原厂动作状态未知',
                 'NO_GUARD':'未确认独立现场防护','STALE':'状态过期','TRIAL_SCOPE':'仅右肩 q22，单次差值 ≤1°，速度 ≤5°/s',
                 'ARM_BUSY':'手臂状态异常或有其他指令','CURVE':'轨迹时序或编码未通过',
                 'SITE_OFFLINE':'缺少手臂独占与独立停机联锁接入'}
        reason='、'.join(reasons.get(v,'条件未核实') for v in r['reasons'])
        permit={}
        if (r.get('offer') is True and r['reasons']==[] and modes==(501,0)
            and r.get('guard')=='independent-zone-v1' and dev.reader.request_arm and dev.reader.state_only and eligible(dev)):
            permit['permit']=Permit(session,target,msg,r['tick'])
        elif not reason and dev.reader.request_arm:
            reason='未取得独立防护确认或状态已变'
        watch=r.get('watch',{})
        diag=''
        if r.get('host')=='q22-v297':
            diag=f" 板端采样延迟 {watch['low_ms']:.1f} ms，原厂动作 ID {watch['action_id']}。"
            if r.get('encoded'):diag+=f" 内存试算 {r['encoded']} 帧，未发布。"
        if watch and all(type(watch.get(k)) is int for k in ('action_id','holding','commands','arm_writers')):
            diag=f" 原厂动作 ID {watch['action_id']}，保持状态{ {0:'关',1:'开'}.get(watch['holding'],'未知') }。观察到 {watch['arm_writers']} 个发布端，{watch['commands']} 帧手臂指令。"
        return dict(**permit,ok=True,sent_motion=False,axis=target.axis,goal=target.goal,speed=target.speed,
            blocked=('限右肩 · 单次差值 ≤1° · ≤5°/s' if 'TRIAL_SCOPE' in r['reasons'] else
                     '板端在线 · 缺独占与停机联锁' if 'SITE_OFFLINE' in r['reasons'] else
                     '执行服务离线' if 'NO_SUPERVISOR' in r['reasons'] else ('未满足试动条件' if reason else '')),
            tick=r['tick'],current=r['current'],mode=mode,writes=0,
            message=f"板端收到 q{target.axis} 目标 {target.goal:.2f}°，电机写入 0 帧。",
            detail=f"模式 {mode} · 实测 {r['current']:.2f}° · 目标差 {r['delta']:+.2f}° · tick {r['tick']}。"+
                   (reason+'。' if reason else '')+'仅预检，未执行。'+diag)
    except Exception:
        return fail('未取得匹配的新鲜板端回执，请检查连接和机载服务。')
    finally:session._worker.release()

def submit_once(s,offer):
    if type(offer) not in (Permit,ShoulderStep) or not offer.valid(s,offer.target) or not s._worker.acquire(False):
        return 'denied','申请已失效或通道忙，未发送。'
    try:
        if type(offer) is ShoulderStep and not s.device.reader.step_bound:
            return 'denied','XR 腰部保持通道未连接，写入 0 帧。'
        r=json.loads(s.device.reader._run(2,arm_commit=offer))
        step=type(offer)==ShoulderStep
        if (not step or s.closed.is_set() or s.cancel.is_set() or not offer.used.is_set()
            or r.get('id')!=offer.packet['id'] or r.get('v')!=1):raise ValueError()
        if r.get('status')=='REJECTED':
            return 'denied','未发送，板端拒绝 '+r.get('reason','')
        if r.get('op')!=offer.packet['op'] and offer.packet['op']=='arm14':raise ValueError()
        first=15 if offer.packet['op']=='arm14' else 22
        if r['delta']!=offer.packet['delta'] or r['tick']<=offer.packet['tick']:raise ValueError()
        msg=f"已写入 {r['writes']} 帧。"
        if r.get('hold_timeout'):msg+=' 保持超时，已请求慢速回位。'
        for key,label in [('measured_deg','到达'),('return_deg','回位'),('rest_deg','交还后')]:
            if r.get(key):msg+=label+' '+ ' / '.join(f'q{i+first} {v:.2f}°' for i,v in enumerate(r[key]) if r['delta'][i])+'。'
        if 'fault' in r:msg+=f"第{r['failed_frame']}帧中断 {r['fault']}。"
        if (getattr(s.device.reader,'range_policy',1)==2 and r.get('status')=='INCOMPLETE'
            and 'fault' not in r and r.get('returned') and r.get('settled') and r.get('zero_sent')
            and r['rest_tick']>r['return_tick']>r['tick'] and (not r.get('measured_tick') or
            r['return_tick']>r['measured_tick']>r['tick'])):
            s.device.reader.step_used=False
            return 'feedback',msg.replace('到达 ','回读 ')+' 未确认达到目标，已核实回位。'
        if (r.get('verified') and r.get('returned') and r.get('settled') and r.get('zero_sent')
            and r['rest_tick']>r['return_tick']>r['measured_tick']>r['tick']):
            s.device.reader.step_used=False
            return 'feedback',msg+' 可再次手动调节。'
        return 'unknown',msg+' 未确认完整往返，请现场核对。'
    except Exception:
        return 'unknown','回执不完整，请现场核对。不会重发。'
    finally:s._worker.release()
