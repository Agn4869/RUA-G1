"""Local-only Light diagnostics. No model, publisher, command transport or file storage.

References for the G1 SDK2 revision 21d0a3b2:
include/unitree/robot/g1/arm/g1_arm_action_{api,client,error}.hpp.
The official ID list names actions, but doesn't guarantee excursion, the moving
joints or firmware compatibility. No existing Light call supplies a verified
site interlock. A read, a zero RPC return, or a checkbox cannot grant authority.
"""
from dataclasses import dataclass
from datetime import datetime
import math
import time

from backend import Failure, Session
from g1 import ReadOnlyG1


# G1ArmActionClient::action_map. Reference for isolated receipt tests only.
# No approved low-amplitude single-arm preset is known for the on-site G1.
_REFERENCE_ID=23
_NO_INTERLOCKS=(
    '单臂预置的轨迹幅度与现场批准记录',
    '原厂运控服务身份、稳定支撑与空载净空确认',
    '上肢独占授权、交接确认与归还回执',
    '预置动作中止、断联停机与独立急停的有效验证',
    '现场执行适配器、动作状态流和同步关节验收记录',
)
_READ_ERRORS={
    'CANCELLED':'采样已取消。', 'OFFLINE':'状态连接不可用。', 'TIMEOUT':'状态读取超时。',
    'BUSY':'当前会话正在读取，请稍后再试。', 'INVALID':'状态不完整或含非有限值。',
    'STALE':'状态计数未递增或出现回退。', 'UNSUPPORTED':'仅支持已连接的 Light 只读会话。',
}


def _result(ok,code,message,evidence=(),missing=(),sample=None):
    return dict(ok=ok,code=code,message=message,evidence=list(evidence),
                missing=list(missing),sample=sample or {},sent=False)


def _row(state,elapsed):
    if state.source!='light' or not state.link:
        raise Failure('OFFLINE')
    if (len(state.q)!=29 or len(state.dq)!=29 or len(state.motorstate)!=29 or len(state.rpy)!=3
            or not all(math.isfinite(x) for x in (*state.q,*state.dq,*state.rpy))
            or not 0<=state.tick<2**32 or not 0<=state.mode_pr<=255
            or state.repeats<0 or state.reversed_ticks<0):
        raise Failure('INVALID')
    if state.reversed_ticks:
        raise Failure('STALE')
    # Each LOCO field has an independent return code. Never use a failed
    # query's placeholder 0 as a valid value (especially balance 7301).
    codes=list(state.codes) if len(state.codes)==3 else [None]*3
    values=[v if code==0 else None for code,v in
            zip(codes,(state.fsm_id,state.fsm_mode,state.balance))]
    return dict(at=datetime.now().astimezone().isoformat(timespec='milliseconds'),
                read_ms=round(elapsed*1000),tick=state.tick,repeats=state.repeats,
                reversed_ticks=state.reversed_ticks,mode_pr=state.mode_pr,
                q=list(state.q),dq=list(state.dq),motorstate=list(state.motorstate),
                rpy=list(state.rpy),codes=codes,fsm_id=values[0],fsm_mode=values[1],balance=values[2])


def _preset_mode(fid,mode):
    return fid in (500,501) or (fid==801 and mode in (0,3))


def _inspect(rows):
    ticks=' → '.join(str(r['tick']) for r in rows)
    last=rows[-1]
    evidence=[f'Light 只读 · {len(rows)} 次独立快照 · tick {ticks}',
              f'29 轴 · mode_pr {last["mode_pr"]} · 最后一次耗时 {last["read_ms"]} 毫秒',
              '左肩 q15（弧度）  '+' → '.join(f'{r["q"][15]:.4f}' for r in rows)]
    missing=[]
    for i,key,name in ((0,'fsm_id','FSM ID'),(1,'fsm_mode','FSM mode'),(2,'balance','平衡模式')):
        seen=[]
        for row in rows:
            rc=row['codes'][i]
            value=row[key]
            text=str(value) if value is not None else ('无返回' if rc is None else f'未知（返回码 {rc}）')
            if not seen or seen[-1]!=text:seen.append(text)
        evidence.append(name+'  '+' → '.join(seen))
        if any(row[key] is None for row in rows):
            missing.append(name+' 的有效读取')
        elif len(seen)>1:
            missing.append(name+' 一致的连续读数')
    if all(r['fsm_id'] is not None and r['fsm_mode'] is not None for r in rows):
        if any(not _preset_mode(r['fsm_id'],r['fsm_mode']) for r in rows):
            missing.append('符合 SDK2 预置动作通用限制的模式')
            evidence.append('本地对照 7404 的模式限制，未调用动作服务')
        else:
            evidence.append('未触发通用模式限制，仍需核对单项动作和实机固件')
    else:
        evidence.append('预置模式未知 · 未使用查询失败时的占位值')
    if all(r['fsm_id']==501 for r in rows):
        evidence.append('本地左肩草案 · 仅满足 501 这一项，未核实站立、静足或现场监督程序')
    else:
        evidence.append('本地左肩草案 · 未确认连续 501，不满足该草案条件')
    evidence.append('拦截方为工作台。Light 仅可读取，未取得独占权，未发送动作；查询返回码不代表动作被机器人拒绝。')
    faults=sorted({i for r in rows for i,v in enumerate(r['motorstate']) if v})
    if faults:
        missing.append('全部关节无故障的状态')
        evidence.append('motorstate 非零轴  '+', '.join(map(str,faults)))
    else:
        evidence.append('29 轴 motorstate 均为 0')
    if any(r['repeats'] for r in rows):
        evidence.append('检测到重复 tick，快照不能证明数据流连续')
    if len({r['mode_pr'] for r in rows})!=1:
        missing.append('一致的 mode_pr')
    return evidence,missing


class FieldCheck:
    """One desktop session. Re-sample for every check; never trust prior UI state."""
    def __init__(self,session):
        self._session=session
        self._last_tick=None
        self._sample=None

    def collect(self):
        return self._run('sample')

    def preflight(self):
        return self._run('check')

    def request_preset(self):
        # Closed adapter: the production endpoint only supports READ. There is
        # deliberately no injectable execute callback or user-provided action id.
        return self._run('preset')

    def _run(self,kind):
        s=self._session
        problems=() if kind=='sample' else _NO_INTERLOCKS
        def error(code):
            msg=_READ_ERRORS.get(code,'状态读取失败。')
            if kind!='sample':msg+='未发送动作。'
            return _result(False,code,msg,missing=('完整且递增的 29 轴状态快照',*problems))
        if type(s) is not Session or s.simulated or type(s.device) is not ReadOnlyG1:
            return error('UNSUPPORTED')
        if not s._worker.acquire(False):
            return error('BUSY')
        try:
            self._sample=None
            rows=[]
            for i in range(3):
                if s.closed.is_set():return error('OFFLINE')
                if s.cancel.is_set():return error('CANCELLED')
                report=getattr(s,'report',None)
                if callable(report):
                    report('running','读取 Light 状态',f'只读采样 {i+1} / 3',step=1)
                started=time.monotonic()
                r=s.ask('state')
                if s.closed.is_set():return error('OFFLINE')
                if s.cancel.is_set():return error('CANCELLED')
                row=_row(r.state,time.monotonic()-started)
                if self._last_tick is not None and row['tick']<=self._last_tick:
                    return error('STALE')
                self._last_tick=row['tick']
                rows.append(row)
            evidence,missing=_inspect(rows)
            self._sample=dict(source='light',frames=rows)
            if kind=='sample':
                msg='已读取 3 组 29 轴状态，仅保留在本次会话。'
                if missing:msg='已采集 3 组状态，部分检查异常，请展开查看。'
                return _result(True,'COLLECTED',msg,evidence,missing,self._sample)
            if s.closed.is_set() or s.cancel.is_set():return error('CANCELLED')
            from connection import Issue, RIGHT_HAND_UP_ID
            matched=False
            query=getattr(s.device.reader,'action_inventory',None)
            try:
                if not callable(query):raise Issue(2,'该采集端不支持只读动作目录。')
                inventory=query()
                self._sample['arm_service']=inventory
                evidence.append(f"SDK2 动作目录 · 预置 {inventory['presets']} 项，示教 {inventory['taught']} 项")
                matched=inventory.get('right_hand_up_matched') is True
                if matched:
                    evidence.append(f'板端预置 {RIGHT_HAND_UP_ID} · 右手举起，编号和名称一致。幅度与执行权未核验。')
                elif inventory['right_hand_up_named']:
                    evidence.append('读到右手举起，但名称与编号未能唯一对应。')
                else:
                    evidence.append('预置目录未匹配右手举起的名称。')
            except Issue as exc:
                evidence.append(str(exc))
                missing.append('手臂服务目录回读')
            if s.closed.is_set() or s.cancel.is_set():return error('CANCELLED')
            if not matched:missing.append('板端预置 23 号右手举起的唯一编号和名称匹配')
            evidence.append('只读预检，未申请控制权，未切换模式。预置动作与自定义 rt/arm_sdk 是两条路径。')
            if kind=='preset':
                evidence.append('99 只释放保持姿势，StopCustomAction 只适用于自定义动作')
            modes={(row['fsm_id'],row['fsm_mode']) for row in rows}
            if len(modes)!=1 or None in next(iter(modes)):
                reason='运控模式未知或变化中'
            else:
                fid,mode=next(iter(modes))
                reason=(f'模式 {fid}/{mode} 不满足预置动作条件'
                        if not _preset_mode(fid,mode) else '独占权和停止链未核验')
            msg=('目录已核对右手举起（23）' if matched else '预置 23 未核实')+'，'+reason+'。真机只读，未发送动作。'
            return _result(False,'INTERLOCK_UNVERIFIED',msg,evidence,[*missing,*problems],self._sample)
        except Failure as exc:
            return error(str(exc))
        except (ValueError,TypeError,AttributeError,OverflowError,IndexError):
            return error('INVALID')
        except (TimeoutError,OSError):
            return error('OFFLINE')
        finally:
            s._worker.release()


@dataclass(frozen=True)
class PresetTrace:
    """Evidence for replay, never an authorization or execution interface.

    request, action id, service return and action-state messages are distinct.
    Correlation, tick alignment, trajectory bounds and release verification
    must come from a site supervisor, not from the arm RPC's integer result.
    """
    request_id:str
    receipt_id:str
    rpc_code:int
    action_id:int
    holding:bool
    ticks:tuple
    observed:tuple
    expected:tuple
    max_error:float
    release_seen:bool


def check_replay(trace):
    """Offline evidence checker. It has no session and cannot open an interlock."""
    if type(trace) is not PresetTrace:
        return 'UNKNOWN'
    if type(trace.rpc_code) is not int:
        return 'UNKNOWN'
    if trace.rpc_code in (7400,7401,7402,7404):
        return 'REJECTED'
    if (trace.rpc_code!=0 or type(trace.request_id) is not str or not trace.request_id
            or trace.request_id!=trace.receipt_id or trace.action_id!=_REFERENCE_ID
            or trace.holding is not False or trace.release_seen is not True):
        return 'UNKNOWN'
    try:
        if (len(trace.ticks)<3 or len(trace.ticks)!=len(trace.expected)
                or len(trace.ticks)!=len(trace.observed)
                or any(type(t) is not int or t<0 for t in trace.ticks)
                or any(b<=a for a,b in zip(trace.ticks,trace.ticks[1:]))
                or not math.isfinite(trace.max_error) or trace.max_error<=0):
            return 'UNKNOWN'
        for q,goal in zip(trace.observed,trace.expected):
            if len(q)!=29 or len(goal)!=29 or not all(math.isfinite(v) for v in (*q,*goal)):
                return 'UNKNOWN'
            if any(abs(x-y)>trace.max_error for x,y in zip(q,goal)):
                return 'MISMATCH'
        # G1 right arm is 22..28. A static pose does not demonstrate an action.
        for sequence in (trace.expected,trace.observed):
            delta=[max(abs(q[i]-sequence[0][i]) for q in sequence) for i in range(29)]
            if max(delta[:22])>trace.max_error or max(delta[22:])<=trace.max_error:
                return 'MISMATCH'
        return 'REPLAY_MATCH'
    except (TypeError,ValueError,OverflowError,IndexError):
        return 'UNKNOWN'


# The sandbox below has no dependency on the Light classes or their instances.
# Only canned synthetic faults are accepted. The example trajectory and timing
# are test data, not a certified site envelope and not arm targets for a robot.
class IsolatedPresetTrial:
    """Single-use stateful rehearsal. No external transport, observer or callback."""
    __slots__=('_fault','_lock','_ticket','_expires','_used','_lease','_events','_sent')
    FAULTS=frozenset((
        'none','expired','wrong_service','no_preset','unverified_motion','mode','motor',
        'unsupported_load','estop','no_abort','watchdog','busy','no_grant','stale',
        'skew','pre_disconnect','mode_changed','lost_lease','disconnect','abort_failed',
        'timeout','reject','rpc_only','wrong_receipt','wrong_action','stuck','other_axis',
        'out_of_order','holding','no_release','no_return'
    ))

    def __init__(self,fault='none'):
        import threading
        if type(fault) is not str or fault not in self.FAULTS:
            raise ValueError('Only a named synthetic fixture is accepted')
        self._fault=fault
        self._lock=threading.Lock()
        self._ticket=None
        self._expires=0.
        self._used=False
        self._lease=None
        self._events=[]
        self._sent=False

    def approve_once(self):
        """Synthetic operator gesture. An opaque ticket belongs to just this trial."""
        with self._lock:
            if self._ticket is not None or self._used:
                raise RuntimeError('No second ticket for this trial')
            self._ticket=object()
            self._expires=time.monotonic()+(-1 if self._fault=='expired' else 5)
            self._events.append('synthetic_operator_approved_once')
            return self._ticket

    def _result(self,code):
        return dict(source='offline_double',ok=code=='REPLAY_MATCH',code=code,
                    sent=False,simulated_requests=int(self._sent),events=list(self._events))

    def _return(self,owner,code):
        if self._lease is not owner or self._fault=='no_return':
            self._events.append('ownership_return_unknown')
            return self._result('UNKNOWN')
        self._lease=None
        self._events.append('ownership_returned')
        return self._result(code)

    def run(self,approval=None):
        with self._lock:
            if self._used:return self._result('REPLAY_BLOCKED')
            if approval is None or self._ticket is not approval:
                return self._result('NO_APPROVAL')
            self._used=True
            self._ticket=None
            fault=self._fault
            if time.monotonic()>=self._expires:return self._result('EXPIRED')
            self._events.append('ticket_consumed')
            # Proofs describe the isolated fixture only. No values are read
            # from an operator checkbox, GUI settings, or a Light status row.
            service=('arm','1.0.0.14',7106) if fault!='wrong_service' else ('unknown','',0)
            actions={23:'right hand up'} if fault!='no_preset' else {}
            if service!=('arm','1.0.0.14',7106) or actions.get(_REFERENCE_ID)!='right hand up':
                return self._result('SERVICE_OR_PRESET')
            self._events.append('service_and_catalogue_matched')
            fsm=(802,0) if fault=='mode' else (501,0)
            if fsm!=(501,0) or fault in ('motor','unsupported_load','unverified_motion'):
                return self._result('POSE_OR_MODE')
            self._events.append('fixture_motion_envelope_and_support_verified')
            # Separate supervised stop channels must each have fresh proof.
            for missing,proof in (('estop','independent_estop'),('no_abort','preset_abort'),
                                  ('watchdog','disconnect_stop')):
                if fault==missing:return self._result('NO_STOP_PROOF')
                self._events.append(proof+'_tested')
            if fault=='pre_disconnect':return self._result('OFFLINE')
            if fault=='busy':return self._result('BUSY')
            owner=object()
            self._lease=owner if fault!='no_grant' else None
            if self._lease is not owner:return self._result('NO_CONTROL')
            self._events.append('exclusive_lease_confirmed')
            # Times are from a simulated common clock in ms. Test fixture
            # bounds only. Real Light snapshots have no equivalent authority.
            now=1000
            state_at=700 if fault=='stale' else 990
            arm_at=920 if fault=='skew' else 992
            if max(now-state_at,now-arm_at)>100 or abs(state_at-arm_at)>20:
                return self._return(owner,'UNSYNCHRONIZED')
            if fault=='mode_changed' or time.monotonic()>=self._expires:
                return self._return(owner,'INVALIDATED')
            self._events.append('synchronized_recheck')
            self._sent=True
            self._events.append('mock_7106_id_23')
            if fault in ('lost_lease','disconnect','abort_failed','timeout'):
                if fault=='lost_lease':self._lease=None
                self._events.append('fixture_stop_requested')
                self._events.append('stop_unknown' if fault=='abort_failed' else 'fixture_stop_observed')
                if fault in ('disconnect','lost_lease','abort_failed'):
                    self._events.append('ownership_return_unknown')
                    return self._result('UNKNOWN')
                return self._return(owner,'UNKNOWN')
            if fault=='reject':
                self._events.append('mock_rpc_7400')
                return self._return(owner,'REJECTED')
            self._events.append('mock_rpc_0')
            if fault=='rpc_only':
                return self._return(owner,'UNKNOWN')
            # Immutable synthetic evidence. No generated motion data is
            # forwarded to the application or used to drive any transport.
            q=(0.,)*29
            mid=q[:22]+(.075,)+q[23:]
            measured=q if fault=='stuck' else mid
            if fault=='other_axis':measured=(.1,)+mid[1:]
            trace=PresetTrace('offline-1','other' if fault=='wrong_receipt' else 'offline-1',
                              0,99 if fault=='wrong_action' else 23,fault=='holding',
                              (10,10,30) if fault=='out_of_order' else (10,20,30),
                              (q,measured,q),(q,mid,q),.005,fault!='no_release')
            code=check_replay(trace)
            self._events.append('trajectory_and_release_verified' if code=='REPLAY_MATCH'
                                else 'unverified_feedback')
            return self._return(owner,code)
