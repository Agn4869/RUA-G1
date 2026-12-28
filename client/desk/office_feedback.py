"""Projection used by the planner. Keep scene scoring and displays on the host."""
import math

MOTION=('navigate','lift','place','open','close_door','carry_box')
ARM=('raise_right_arm','wave')
CUES=('recess_z_m','recess_step_m','basket_z_m','basket_gap_m','table_z_m','table_visible','door','can_close','door_z_m')
OBJECTS=('basket','box','fridge_door')
def sensor_packet(obs):
    if obs.get('available') is False:return {'available':False}
    head=obs.get('head_check',{})
    clean=dict(seq=head.get('seq',0),visible={},cues={})
    if clean['seq']:
        clean['visible']={k:v for k,v in head.get('visible',{}).items() if k in OBJECTS and type(v)==str}
        clean['cues']={k:v for k,v in head.get('cues',{}).items() if k in CUES and type(v) in (str,int,float,bool)}
    return dict(source='office',base_epoch=obs.get('base_epoch',0),head_check=clean,
                arm_rad=list(obs.get('arm_rad',[])),requested_actions=list(obs.get('requested_actions',[])))

def review(tool,args,reply,before,after):
    """Only independent observations and protocol receipts can confirm a result."""
    old=before.get('head_check',{})
    head=after.get('head_check',{})
    pre=old.get('cues',{})
    now=head.get('cues',{})
    fresh=bool(old.get('seq',0)>0 and head.get('seq',0)>old['seq'])
    prior=old.get('visible',{})
    seen=head.get('visible',{})
    def verdict(ok,msg,changed=False,**info):
        return dict(ok=bool(ok),changed=bool(changed),message=msg,phase='feedback' if ok else 'unknown' if changed else 'denied',**info)
    if tool in ARM:
        counters={k:reply.get(k,0) for k in ('sent','received','applied','released')}
        ok=(reply.get('ok') is True and counters['sent']>1 and counters['sent']==counters['received']
            and counters['applied']==counters['received']-1 and counters['released']==1)
        if tool=='wave':
            yaw=reply.get('yaw_rad',[])
            ok=(ok and reply.get('cycles')==2 and isinstance(yaw,(tuple,list)) and len(yaw)==5
                and all(type(a) in (int,float) and math.isfinite(a) for a in yaw)
                and all(abs(a-b)<.005 for a,b in zip(yaw,(-.27,-.75,-.27,-.75,-.27)))
                and reply.get('return_error_rad',1)<.005)
            label='SDK2 回读确认挥手两个来回并回位。'
            if ok:counters.update(cycles=2,yaw_rad=yaw)
        else:
            ok=ok and abs(reply.get('peak_rad',0)-reply.get('start_rad',0))>.4 and abs(reply.get('end_rad',0)-reply.get('start_rad',2))<.005
            label='SDK2 回读确认右肩抬起并回位。'
        if ok:
            for key in ('start_rad','peak_rad','end_rad','max_state_error_rad','return_error_rad'):
                if key in reply:counters[key]=reply[key]
        return verdict(ok,label if ok else 'SDK2 动作未确认，已停止。',counters['applied']>0,**counters)
    if tool=='measure':
        if not reply.get('ok'):return reply
        ok=(fresh and reply.get('target')==args.get('target') and str(reply.get('frame'))==args.get('frame')
            and reply.get('frame')==old.get('seq') and before.get('base_epoch')==after.get('base_epoch')==reply.get('base_epoch')
            and args.get('target') in seen and args.get('target') in prior)
        return reply if ok else verdict(False,'新帧未能复核测点，距离未确认。')
    if tool=='get_state':
        return verdict(fresh,'已刷新头部观测和关节读数。' if fresh else '未获取有效的头部新帧。')
    if tool=='set_view':
        return verdict(reply.get('ok') is True,'仅更新了显示视角。' if reply.get('ok') else '未切换显示视角。')
    if tool not in MOTION:return verdict(False,'未识别的回执。')
    if reply.get('code')=='LIDAR_STOP' and tool in ('navigate','carry_box'):
        return dict(ok=False,code='LIDAR_STOP',phase=reply['phase'],changed=bool(reply.get('changed')),message=reply['message'])
    if not reply.get('path_finished'):
        if reply.get('code')=='VISION' or str(reply.get('message','')).startswith('当前视野没看到'):
            return verdict(False,reply['message'])
        if reply.get('phase') in ('unknown','stopped'):
            return dict(ok=False,phase='unknown',message='动作反馈中断，结果未确认。')
        return verdict(False,'引导端未执行动作，请检查前提和当前视野。')
    if not fresh:return verdict(False,'引导结束，缺少有效的新帧，结果未确认。',True)
    if tool=='navigate':
        dest=args.get('target')
        ok={'fridge':'fridge_door' in seen or now.get('can_close') is True,
            'box':'box' in seen,'table':now.get('table_visible') is True}.get(dest,False)
        msg='预设路线已结束，头部视野已见目标区域。' if ok else '预设路线已结束，实际到位未确认。'
        if dest=='fridge' and 'open' in before.get('requested_actions',()) and 'fridge_door' not in seen:
            ok=False
            msg='预设路线已结束，当前视野没看到冰箱门，未执行开门。'
        return verdict(ok,msg,True)
    if tool in ('lift','place'):
        a,b=pre.get('basket_gap_m'),now.get('basket_gap_m')
        same=(before.get('base_epoch')==after.get('base_epoch') and 'basket' in prior and 'basket' in seen)
        t0,t1=pre.get('table_z_m'),now.get('table_z_m')
        ok=(same and pre.get('table_visible') is True and now.get('table_visible') is True and
            all(type(x) in (float,int) and math.isfinite(x) for x in (a,b,t0,t1)) and abs(t1-t0)<.025)
        if tool=='lift':
            ok=ok and b-a>.04 and b>.08 and abs(a)<.025
            msg='头部深度显示果篮已离桌，夹具承托是否稳固仍需核实。'
        else:
            ok=ok and a-b>.04 and abs(b)<.025 and a>.08
            msg='头部深度显示果篮已回到桌面附近，未确认完全脱离夹具。'
        if ok:msg+=f' 视觉估计离桌间距 {a*100:.1f} → {b*100:.1f} 厘米。'
        return verdict(ok,msg if ok else '夹具动作结束，视野不足以确认果篮离桌或放稳。',True)
    if tool in ('open','close_door'):
        transition=(pre.get('door'),now.get('door'))
        ok=(before.get('base_epoch')==after.get('base_epoch') and
            transition==(('closed','open') if tool=='open' else ('open','closed')) and
            ('fridge_door' in prior if tool=='open' else pre.get('can_close') is True and 'fridge_door' in seen))
        return verdict(ok,('头部画面显示冰箱门已打开。' if tool=='open' else '头部画面显示冰箱门已合上。')
                       if ok else '探头动作结束，头部视野未确认门的变化。',True)
    # A point on a moving camera cannot establish a world displacement, support or release.
    return verdict(False,'搬箱引导已结束，头部观测无法独立确认承重、搬移和放稳。',True)
