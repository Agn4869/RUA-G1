"""One SSH invocation. Only an explicit arm7 packet starts a trial."""
import sys,json,fcntl,re,math
from pathlib import Path
root=Path(__file__).resolve().parent
sys.path.insert(0,str(root))
import _q22_device as device
import sdk_step
def denied(req,why):
    return dict(v=1,id=req['id'],status='REJECTED',reason=why,writes=0)
def run(req):
    if (set(req)!={'op','v','id','tick','delta','manual'} or req['op']!='arm7' or req['v']!=1
        or not re.fullmatch('[a-f0-9]{32}',req['id']) or type(req['tick'])!=int
        or not 0<req['tick']<2**32 or type(req['manual'])!=bool or not sdk_step.valid(req['delta'])):
        return denied(req,'INVALID')
    with open(__file__,'rb') as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        import time,os,select
        last=time.monotonic()
        returning=False
        def control():
            nonlocal last,returning
            if returning:return True
            if select.select([0],[],[],0)[0]:
                data=os.read(0,4096)
                if not data or data.strip(b'.'):returning=True
                else:last=time.monotonic()
            if time.monotonic()-last>2:returning=True
            return returning
        def report(name):
            print('PHASE '+name,flush=True)
        return sdk_step.execute(req,device,denied,control=control,report=report)
if __name__=='__main__':
    if sys.argv[1:]==['--step-capability']:
        print('RUA7_V1')
    else:
        raw=sys.stdin.buffer.raw.readline(513)
        if len(raw)<=512 and raw.endswith(b'\n'):
            print(json.dumps(run(json.loads(raw)),allow_nan=False,separators=(',',':')))
