"""Reuse the existing position planner and SDK protocol without opening any port in mock mode."""
import json
import sys
from pathlib import Path

root=Path(__file__).resolve().parent
mode_arg=sys.argv[1]
if mode_arg not in ("mock","read-only","control"):
    raise SystemExit("invalid mode")

def load(name):
    p=root/name
    if not p.exists():
        p=root.parents[1]/"client"/name
    return p.read_text(encoding="utf-8-sig")

scope={}
# Library code is shared with the legacy embedded SSH worker.
source=load("revo_live_device.py")
defs,sep,_=source.partition("try:\n    with ExitStack() as stack:")
if not sep:raise RuntimeError("SDK worker structure has changed")
if mode_arg=="mock":
    import time, select
    scope.update(time=time,sys=sys,select=select,json=json)
    pose={s:[0]*6 for s in ("left","right")}
    def sample(h,a):return [pose[h].copy(),[0]*6,[0]*6,[0]*6]
    def move(h,a,i,v,ms):pose[h][i-1]=v
    scope.update(sample=sample,move=move,verify=lambda *_:True,stop=lambda *_:None)
    defs=defs[defs.index("def check("):defs.index("def sample(")]+defs[defs.index("def plan("):]
    exec(load("hand_motion.py")+"\n"+defs,scope)
    scope["run"]({s:(s,0,"mock-"+s) for s in pose})
else:
    import os,fcntl,termios
    from contextlib import ExitStack
    exec("\n".join([load("revo_pair.py"),load("hand_motion.py"),defs]),scope)
    if mode_arg=="read-only":
        def no_write(*args):
            raise RuntimeError("read-only worker")
        scope.update(move=no_write,stop=no_write)
    try:
        with ExitStack() as stack:
            devices={}
            for port in os.environ.get("REVO_PORTS","").split():
                if len(devices)==2:break
                with ExitStack() as candidate:
                    handle=scope["op"](port.encode(),460800)
                    if not handle:continue
                    candidate.callback(scope["close"],handle)
                    guard=os.open(port,os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
                    candidate.callback(os.close,guard)
                    fcntl.ioctl(guard,termios.TIOCEXCL)
                    candidate.callback(fcntl.ioctl,guard,termios.TIOCNXCL)
                    for side in ("left","right"):
                        if side in devices:continue
                        try:
                            verified=scope["verify"](handle,side)
                        except RuntimeError:
                            continue
                        if verified:
                            devices[side]=(handle,scope["PAIRED"][side][0],os.path.basename(port))
                            stack.enter_context(candidate.pop_all())
                            break
            if not devices:raise RuntimeError("未找到已核验的 Revo 2")
            scope["run"](devices)
    except Exception as exc:
        scope["send"](error=str(exc),reason="comm_error")
