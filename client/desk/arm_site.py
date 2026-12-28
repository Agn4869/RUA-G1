"""dev7 single-shoulder contract. No direct DDS or direct motor writes.

A regular desktop session may only inspect a Light endpoint. A commissioned
host must supply its own interactive operator client and safety supervisor.
"""
from dataclasses import asdict
import math
import time
import json
from field_check import FieldCheck

PROFILE='left_shoulder_once_v1'

def inspect_arm(session):
    """Side-effect free w.r.t. the command lane, including when already in 501."""
    check=FieldCheck(session).collect()
    if not check['ok']:return check
    rows=check['sample']['frames']
    facts=check['evidence']
    missing=[]
    modes={(r['fsm_id'],r['fsm_mode']) for r in rows}
    if len(modes)!=1 or None in next(iter(modes)):
        missing.append('模式未知或有变化')
    else:
        fid,sub=next(iter(modes))
        if (fid,sub)!=(501,0):
            missing.append(f'当前 {fid}/{sub} 不满足本地单肩方案的 501/0 要求')
    if any(r['mode_pr']!=0 or any(r['motorstate']) or r['repeats'] for r in rows):
        missing.append('关节状态需复核')
    if any(r['balance'] is None for r in rows):
        facts.append('平衡模式读数缺失，不将其当成支撑证明。')
    max_speed=max(abs(x) for r in rows for x in r['dq'])
    facts.append(f'快照最大关节速率 {max_speed:.4f} rad/s。桥端另行核对同步状态。')
    if max_speed>.001:
        facts.append('按 dev7 的 0.001 rad/s 静止要求，这组快照将不通过。此处仅作离线对照。')
    if not session._worker.acquire(False):
        return dict(ok=False,code='BUSY',message='通道占用，未发动作。',sent=False)
    try:
        if session.closed.is_set() or session.cancel.is_set():
            return dict(ok=False,code='CANCELLED',message='已取消，未发动作。',sent=False)
        try:listener=session.device.reader.arm_listener()
        except (OSError,ValueError,AttributeError):listener=None
    finally:session._worker.release()
    if listener is False:missing.insert(0,'未检测到机载运动桥监听')
    elif listener is None:missing.insert(0,'机载运动桥状态未知')
    else:facts.append('检测到 18839 监听，未验证服务身份、权限或可用性。')
    facts.append('收发目标仅为同源 dev7 左肩单次方案，自定义角度与厂商预置动作不在该方案内。')
    facts.append('保持只读。未启动相机、请求控制权、切模式或发送关节目标。')
    missing.extend(['头部相机连续观测与标定未核验','站立支撑、独占授权和独立停机未核验'])
    reason='，'.join(missing[:2])+'。未发动作。'
    return dict(ok=False,sent=False,code='NOT_COMMISSIONED',message=reason,evidence=facts,missing=missing)

def _one_request(client,operator,folder,cancel):
    """One shot inside a commissioned host. No unattended unlock, retry or reset.

    operator is a site integration, not any GUI checkbox or model decision.
    The caller owns the original dev7 lease context and SSH tunnel. An abort
    must also be handled independently on site, even if this thread is blocked.
    """
    submitted=False
    confirmed=False
    reason='UNVERIFIED'
    def require(value,why):
        nonlocal reason
        if not value:
            reason=why
            raise ValueError()
    def check_live():
        client.live()
        require(not cancel.is_set() and not client.closed.is_set() and
                not client.starting and not client.poisoned and client.counter==0,'CANCELLED_OR_USED')
        require(client.mode=='motion' and client.motion_profile==PROFILE and
                client.end_effector=='rubber_hand','WRONG_PROFILE')
        require(time.monotonic()+9<client.deadline,'LEASE_SHORT')
    try:
        check_live()
        _,site=client.discover()
        require(site['validated'] is True and site['enable_loco'] is False and site['enable_posture'] is False
                and site['motion_profile']==PROFILE and not site['latched'] and not site['stop_pending']
                and not site['stop_failed'] and site['fault'] is None,'SITE_NOT_READY')
        ticket,state,views,_=client.observe()
        b=state['body']
        require('head' in views and ticket.session==site['session'] and ticket.generation==site['generation'],'SENSOR_OR_GENERATION')
        require(b['standing'] is True and b['feet_static'] is True and b['fsm_id']==501 and b['posture']=='stand'
                and len(b['q'])==len(b['dq'])==29 and all(math.isfinite(v) for v in (*b['q'],*b['dq']))
                and max(map(abs,b['dq']))<=.001,'SUPPORT_OR_MOTION')
        preview=client.rpc('preview',ticket=asdict(ticket))['info']
        require(not preview['rejected'] and preview['original']==ticket.seq and preview['fresh']>ticket.seq
                and preview['generation']==ticket.generation and preview['epoch']==ticket.epoch,'PREVIEW_REJECTED')
        check_live()
        require(operator.authorize_once(site,ticket,PROFILE,b['q'][15]) is True,'NO_OPERATOR_AUTHORIZATION')
        check_live()
        client.log_turn=folder
        submitted=True
        reply=client.command(ticket,'move',dict(arm='left',profile=PROFILE))
        ack=reply['receipt']
        require(ack['ok'] is True and ack['steps']==1 and ack['termination_reason']=='executed'
                and reply.get('can_continue',True) is True and not cancel.is_set(),'UNCONFIRMED')
        confirmed=operator.verify_measured_endpoint(ticket,reply) is True
        reason='MEASURED' if confirmed else 'UNCONFIRMED'
    except Exception:
        if submitted:reason='UNKNOWN_NO_REPLAY'
    return dict(attempted=submitted,measured=confirmed,code=reason)

def commissioned_trial(client,operator,folder,cancel):
    """For the independently authorised dev7 operator terminal, not Light.

    The caller supplies a fresh original LeaseClient and authenticated tunnel.
    Keep the original terminal-only manual reset, heartbeat and stop. Never
    claim success on an ack without a measured endpoint and a confirmed stop.
    """
    result=dict(ok=False,attempted=False,measured=False,stop_confirmed=False,code='NOT_READY')
    stop=folder/'estop.json'
    if (cancel.is_set() or client.folder!=folder or not folder.is_dir() or any(folder.iterdir())
        or client.mode!='motion' or client.motion_profile!=PROFILE or client.expected_hand!='rubber_hand'
        or client.counter or client.closed.is_set() or client.poisoned):return result
    try:
        with client.lease(time.monotonic()+120):
            result.update(_one_request(client,operator,folder,cancel))
    except Exception:
        result.update(code='UNKNOWN_NO_REPLAY' if client.counter else 'LEASE_FAILED',attempted=bool(client.counter))
    try:
        audit=json.loads(stop.read_text('utf8'))
        stopped=(audit['latched_and_confirmed'] is True and audit['commands']==client.counter)
    except (OSError,ValueError,KeyError,TypeError):stopped=False
    if not stopped:result['code']='STOP_UNCONFIRMED'
    elif cancel.is_set():result['code']='CANCELLED_NO_REPLAY'
    result['stop_confirmed']=stopped
    result['ok']=result['code']=='MEASURED' and client.counter==1 and stopped and result['measured']
    return result
