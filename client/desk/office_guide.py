"""Local, bounded model context for the office. No interpretation of user text here."""
import math
import time
from office_policy import NAMES,TARGETS,check,message

READS={'get_state','measure','set_view'}
CONDITIONS={
    'lift':'夹具提篮，比较前后头部深度估算的篮底离桌间距。离桌不能证明稳定承重。',
    'wave':'抬起后挥手两次并回位。核验原生收发及关节转折回读。',
    'place':'只在持篮且能看到木桌时尝试放回。检查篮底接近桌面，不宣称已松手或放稳。',
    'close_door':'只在头部看清可操作部位时尝试关门，复查门面由开转闭。',
    'open':'限冰箱前。依据门板与凹腔的彩色和深度变化判断开门，不能宣称手指开门。',
    'carry_box':'仅搬箱台、双手空闲、看清贴签纸箱。双掌同步承重，无抓指。伸手前再核验。缺少独立承重、搬移及撤手证据时必须说未确认。',
    'raise_right_arm':'限桌旁空手。须收到 SDK2 消息并实际抬高，核对回位与零权重帧。',
    'navigate_table':'只走到果篮桌停靠点，查头部是否看见木桌，不执行抓取。',
    'navigate_fridge':'一次调用连续走完整条预设路线。结束后重查头部视野，仅当另有开门授权且新帧看清门时才可开门。',
    'navigate_box':'空手单独前往搬箱台，查头部是否看见条码纸箱。到台不等于看到或已搬箱。'
}
def exposed(tools,session,obs,steps,limit):
    """Return a view, never mutate the registry or broaden the permission list."""
    from office_feedback import sensor_packet
    obs=sensor_packet(obs)
    allowed={k:v for k,v in tools.items() if k in READS}
    actions=list(session.permit.pending)
    head=obs.get('head_check',{})
    previous=steps[-1] if steps else None
    prior=previous['result'] if previous else {}
    if actions:
        nxt=actions[0]
        tool='navigate' if nxt.startswith('navigate_') else nxt
        if tool in tools and not check(actions,head):
            allowed[tool]=tools[tool]
            if tool=='navigate':allowed[tool]+=' 本次只可选 target='+nxt[9:]+'。'
    if prior.get('retry_read'):
        allowed={k:v for k,v in allowed.items() if k=='measure'}
    if not head.get('visible'):allowed.pop('measure',None)
    if not allowed:
        recovery='结束并简答。只据已有回执报告结果，不再发动作。'
    elif prior.get('retry_read'):
        recovery='本轮未移动。只允许用更新后的帧纠正一次只读测距，或直接回答。不得重放或开始动作。'
    elif not actions and previous and previous['tool'] not in READS:
        recovery='已收到终态复查。若无其他明确要求，报告实际结果并结束。'
    else:
        recovery='比较新观测与上一回执。条件不符、目标不明或结果未知时结束，不试探或重发。'
    guide=dict(round=len(steps)+1,remaining_including_this=limit+1-len(steps),
        public_task_goal=[CONDITIONS[k] for k in session.requested if k in CONDITIONS] or ['只回答或查询，不移动。'],
        registered_tasks=[k for k in tools if k not in READS],remaining_actions=actions,usable=list(allowed),source_frame=head.get('seq',0),
        base_epoch=obs.get('base_epoch',0),reference='头部光学坐标，右下前，米。移动后旧点失效。arm_rad 是仿真关节传感器读数，左七轴、右七轴，单位弧度。',
        recovery=recovery,hardware='G1 仿真。导航和搬箱侧步受四周 1 米雷达禁行检查，遇阻或缺测不得继续。固定手无抓指；本地引导不证明原厂平衡或实机能力。')
    if previous:
        guide['last_cell']={k:prior[k] for k in ('ok','changed','message','code') if k in prior}
        guide['last_cell']['tool']=previous['tool']
    return allowed,dict(obs,guide=guide)

def measurement(session,args):
    """One registered depth point on a validated surface. No fallback to simulator positions."""
    def reject(code,why,retry=False):
        return dict(ok=False,changed=False,phase='denied',code=code,message=why,retry_read=retry)
    target=args.get('target')
    if set(args)!={'target','frame'} or target not in NAMES:
        return reject('INVALID_POINT','测距参数不完整或目标不受支持。')
    sample=session.head_samples
    if not sample:return reject('NO_HEAD',message(target))
    seq,stamp,k,points=sample
    if args['frame']!=str(seq) or session.decision_frame!=seq or not 0<=time.monotonic()-stamp<=12:
        return reject('STALE_FRAME','测距帧已变更或过期，旧点作废。',True)
    if target not in points:return reject('NO_POINT',message(target))
    u,v,z=points[target]
    fx,fy,cx,cy=k
    x=(u-cx)*z/fx
    y=(v-cy)*z/fy
    distance=math.sqrt(x*x+y*y+z*z)
    if not (.25<=z<=4 and math.isfinite(distance)):return reject('INVALID_DEPTH','目标深度无效。')
    return dict(ok=True,changed=False,phase='feedback',frame=seq,base_epoch=session.base_epoch,
        target=target,u=u,v=v,z_m=round(z,4),range_m=round(distance,4),
        point_m=[round(a,4) for a in (x,y,z)],coord_frame='head_optical',
        message=f'{NAMES[target]}表面到头部相机约 {distance:.2f} 米，光轴深度 {z:.2f} 米。',
        evidence=[f'头部第 {seq} 帧 · 取样点 ({u}, {v}) · 相机坐标，非地面距离'])
