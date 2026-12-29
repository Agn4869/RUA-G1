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
def sample():
    a=get(h,addr)
    check(a,'反馈中断')
    try:
        v=a.contents
        return [list(v.pos),list(v.speed),list(v.current),list(v.state)]
    finally: release(a)
def ready(x):
    return (x[0][2] in range(0,151) and not any(x[3]) and not any(x[1])
            and all(0<=k<=1000 for k in x[0]))
def control():
    check(verify(h,SIDE),'设备复核失败')
    x=sample()
    send(data=x,ready=ready(x))
    if not ready(x) or not select.select([sys.stdin],[],[],30)[0]: return
    if sys.stdin.readline().strip()!='INDEX_ONCE': return
    check(verify(h,SIDE),'设备复核失败')
    y=sample()
    check(ready(y) and max(abs(a-b) for a,b in zip(x[0],y[0]))<=4,'姿态已变化，请重新读取')
    start=y[0][2]
    try:
        for target in (start+80,start):
            move(h,addr,3,target,950)
            t=time.monotonic()
            while True:
                check(not select.select([sys.stdin],[],[],.05)[0],'已请求停止或连接中断')
                z=sample()
                check(z[3][2] in (0,1) and start-20<=z[0][2]<=start+100,'食指状态异常')
                check(all(abs(z[0][i]-y[0][i])<=12 for i in (0,1,3,4,5)),'其他轴发生变化')
                send(data=z)
                if time.monotonic()-t>1.3:
                    check(abs(z[0][2]-target)<=15 and z[3][2]==0,'未确认到位')
                    break
        send(done=True)
    except BaseException:
        stop(h,addr,3,0)
        raise

try:
    with ExitStack() as stack:
        h,addr,port=discover(stack,(SIDE,))[SIDE]
        control()
except Exception as exc: send(error=str(exc))
