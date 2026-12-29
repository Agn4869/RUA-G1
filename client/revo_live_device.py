import ctypes as c,time,subprocess
lib=c.CDLL('./lib/aarch64/libbc_stark_sdk.so')
p,u,s=c.c_void_p,c.c_uint8,c.c_char_p
class Info(c.Structure):
 _fields_=[('sku',u),('hw',u),('sn',s),('fw',s)]
def fn(name,r,*a):
 f=getattr(lib,name); f.restype=r; f.argtypes=a; return f
fn('init_logging',None,u)(0)
op=fn('modbus_open',p,s,c.c_uint32)
close=fn('modbus_close',None,p)
info=fn('stark_get_device_info',c.POINTER(Info),p,u)
free=fn('free_device_info',None,c.POINTER(Info))
volts=fn('stark_get_voltage',c.c_uint16,p,u)

import os,sys,json,select,fcntl
class M(c.Structure):
    _fields_=[('pos',c.c_uint16*6),('speed',c.c_int16*6),('current',c.c_int16*6),('state',u*6)]
get=fn('stark_get_motor_status',c.POINTER(M),p,u)
release=fn('free_motor_status_data',None,c.POINTER(M))
mode=fn('stark_get_finger_unit_mode',u,p,u)
move=fn('stark_set_finger_position_with_millis',None,p,u,u,c.c_uint16,c.c_uint16)
stop=fn('stark_set_finger_speed',None,p,u,u,c.c_int16)
def check(ok,msg):
    if not ok: raise RuntimeError(msg)
def send(**data):
    print('RUA '+json.dumps(data),flush=True)
def sample(h,addr):
    a=get(h,addr)
    check(a,'反馈中断')
    try:
        v=a.contents
        return [list(v.pos),list(v.speed),list(v.current),list(v.state)]
    finally: release(a)
def plan(start,axis,value,pre_grasp=False):
    return hand_stages(start,axis,value,pre_grasp)

def halt_target(h,addr,axes):
    for i in sorted(axes):
        stop(h,addr,i+1,0)

def start_next_stage(h,addr,q,moving,goals,cycle):
    while goals and max(abs(goals[0][i]-q[i]) for i in moving)<=25:
        goals.pop(0)
    if not goals:
        return False,0
    goal=goals[0]
    max_delta=max(abs(goal[i]-q[i]) for i in moving)
    duration_ms=950 if cycle else max(350,min(1400,int(max_delta*1.6)))
    for i in sorted(moving):
        if abs(goal[i]-q[i])>15:
            move(h,addr,i+1,goal[i],duration_ms)
    return True,time.monotonic()+duration_ms/1000.0+1.8

def run(devices):
    target=None
    cycle=False
    goals=[]
    moving=set()
    stage_deadline=0
    faulted_idle=set()
    try:
        while True:
            frames={}
            for key,(handle,address,_) in list(devices.items()):
                try:
                    frame=sample(handle,address)
                    check(all(0<=v<=1000 for v in frame[0]),'位置读数异常')
                    frames[key]=frame
                    faulted_idle.discard(key)
                except Exception as exc:
                    if moving and key==target:
                        halt_target(handle,address,moving)
                        moving.clear(); goals.clear()
                        send(error=str(exc),reason='hardware_fault',side=key)
                    elif key not in faulted_idle:
                        faulted_idle.add(key)
                        send(error=str(exc),reason='hardware_fault',side=key)
            if not frames:
                raise RuntimeError('左右手反馈均中断')
            if moving:
                if target not in frames:
                    moving.clear(); goals.clear()
                else:
                    q,velocity,current,state=frames[target]
                    h,addr,_=devices[target]
                    if any(v==2 for v in state):
                        halt_target(h,addr,moving)
                        moving.clear(); goals.clear()
                        send(error='检测到机械堵转，已停止并锁定该侧',reason='stall',side=target,frame=frames[target])
                    elif any(v not in (0,1,2) for v in state):
                        halt_target(h,addr,moving)
                        moving.clear(); goals.clear()
                        send(error=f'手部状态码异常 {state}，已停止并锁定该侧',reason='hardware_fault',side=target,frame=frames[target])
                    else:
                        goal=goals[0]
                        max_err=max(abs(goal[i]-q[i]) for i in moving)
                        if max_err<=25 and all(state[i]==0 for i in moving):
                            goals.pop(0)
                            cont,stage_deadline=start_next_stage(h,addr,q,moving,goals,cycle)
                            if not cont:
                                moving.clear()
                                send(done=True,side=target,frame=frames[target])
                        elif time.monotonic()>=stage_deadline:
                            halt_target(h,addr,moving)
                            moving.clear(); goals.clear()
                            send(error=f'动作未到位（最大偏差 {max_err}/1000），已停止',reason='not_reached',side=target,frame=frames[target])
            stamp=time.monotonic()
            send(data=frames,ports={key:devices[key][2] for key in frames},busy=bool(moving),stamp=stamp)
            check(select.select([sys.stdin],[],[],2.5)[0],'上位机响应超时')
            line=sys.stdin.readline()
            if not line or line.strip()=='STOP': return
            msg=json.loads(line)
            if msg.get('stop_motion'):
                if moving and target in devices:
                    h,addr,_=devices[target]
                    halt_target(h,addr,moving)
                    moving.clear(); goals.clear()
                    send(error='已按请求停止该侧动作',reason='user_stop',side=target,frame=frames.get(target))
                else:
                    send(error='已确认停止，当前无运动中的动作',reason='user_stop',side=msg.get('side'))
            elif 'axis' in msg:
                if msg.get('stamp')!=stamp or time.monotonic()-stamp>2.0:
                    send(error='动作指令已过期，未下发执行',reason='stale_command',side=msg.get('side'))
                    continue
                if moving or msg.get('side') not in frames:
                    send(error='手部目标当前不可用',reason='stale_command',side=msg.get('side'))
                    continue
                target=msg['side']
                h,addr,_=devices[target]
                try:
                    check(verify(h,target),'设备复核失败')
                except Exception as exc:
                    send(error=str(exc),reason='hardware_fault',side=target)
                    continue
                q,velocity,current,state=sample(h,addr)
                if any(v==2 for v in state):
                    send(error='检测到机械堵转，请现场确认',reason='stall',side=target,frame=[q,velocity,current,state])
                elif any(v not in (0,1,2) for v in state):
                    send(error=f'手部状态码异常 {state}',reason='hardware_fault',side=target,frame=[q,velocity,current,state])
                elif any(v==1 for v in state):
                    send(error='手指仍在运动，请稍后再试',reason='not_reached',side=target,frame=[q,velocity,current,state])
                else:
                    goals=plan(q,msg['axis'],msg['value'],msg.get('pre_grasp',False))
                    cycle=bool(msg.get('cycle'))
                    if cycle:
                        goals.append(q.copy())
                    moving={msg['axis']} if msg['axis']>=0 else set(range(6))
                    cont,stage_deadline=start_next_stage(h,addr,q,moving,goals,cycle)
                    if not cont:
                        moving.clear()
                        send(done=True,side=target,frame=[q,velocity,current,state])
            time.sleep(.05)
    finally:
        if moving and target in devices:
            h,addr,_=devices[target]
            halt_target(h,addr,moving)

try:
    with ExitStack() as stack:
        run(discover(stack))
except Exception as exc: send(error=str(exc))
