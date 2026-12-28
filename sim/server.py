import sys,os,json,time,threading,socketserver,io,re,secrets
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
from virtual import Device,build,START,np,mj,sdk_step
BASE=Path(__file__).resolve().parents[1]
sys.path.append(str(BASE/'client/desk'))
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import secure_ai
from skills import Skills
def publish():
    global pose
    pose=(skills.latest[1].copy(),np.zeros(29))
def image():
    return skills.s.worker.submit(skills.capture).result()

origin=time.monotonic()
def tick():return int((time.monotonic()-origin)*1000)+1
pose=(START.copy(),np.zeros(29))
def state():
    q,v=pose
    fields=' '.join(f'{x:.9g} {y:.9g} 0' for x,y in zip(q,v))
    return f'STATE {tick()} 0 0 0 0 0 0 {fields}\nLOCO 0 501 0 0 0 1\n'.encode()

class Motor(Device):
    def sample(self):return (tick(),)+super().sample()[1:]
    def sleep(self,t):
        global pose
        super().sleep(t)
        pose=(np.r_[self.base[:-14],self.d.qpos],np.r_[np.zeros(15),self.d.qvel])
    def xr_step(self,tick,q,delta):
        target=np.array(q[-14:])+np.radians(delta)
        return bool(np.all(target>=self.m.jnt_range[:,0]) and np.all(target<=self.m.jnt_range[:,1]))
    def write(self,q,dq,gains,w):
        if self.phase=='holding':
            self.timeout=time.monotonic()-self.epoch+38+self.travel
            if time.monotonic()-self.last_ping>=1:
                self.ping()
                self.last_ping=time.monotonic()
        if gains!=sdk_step.GAINS or not np.isfinite(q).all() or time.monotonic()-self.epoch>self.timeout:return False
        return super().write(q,dq,gains,w)

lock=threading.Lock()
stop_walk=threading.Event()
seen=set()
def deny(req,reason):return dict(v=1,id=req.get('id'),status='REJECTED',reason=reason,writes=0)
class Peer(socketserver.StreamRequestHandler):
    def handle(self):
        self.connection.settimeout(4)
        if not secrets.compare_digest(self.rfile.readline(100).strip(),token):return
        data=self.rfile.readline(12000)
        if data==b'STOP_WALK\n':
            stop_walk.set();self.wfile.write(b'OK');return
        if data.startswith(b'WALK '):
            from office_walk import walk,COMMANDS
            key=data[5:].decode('ascii').strip()
            if key not in COMMANDS or not lock.acquire(False):
                self.wfile.write(b'busy');return
            try:
                stop_walk.clear()
                result=skills.s.worker.submit(walk,skills,key,stop_walk,publish).result()
                self.wfile.write(result.encode())
            except Exception:
                import traceback
                traceback.print_exc()
                self.wfile.write('仿真步态未通过验证，未确认完成。'.encode())
            finally:lock.release()
            return
        if data==b'SKILLS\n':
            self.wfile.write(json.dumps(skills.catalog()).encode());return
        if data.startswith(b'WORLD ') and os.getenv('RUA_VIEW_KEY') and secrets.compare_digest(data[6:].strip(),os.environ['RUA_VIEW_KEY'].encode()):
            q,_,view=skills.latest
            arr=q.copy();arr[skills.indices]=pose[0]
            self.wfile.write(json.dumps([arr.tolist(),view,parking]).encode()+b'\n');return
        if data.startswith(b'PARK '):
            if not os.getenv('RUA_VIEW_KEY') or not secrets.compare_digest(data.split(b' ')[1],os.environ['RUA_VIEW_KEY'].encode()):return
            if not lock.acquire(False):self.wfile.write(b'BUSY');return
            try:
                values=json.loads(data.split(b' ',2)[2])
                if not valid_parking(values):return
                skills.s.worker.submit(set_parking,values).result()
                parking[:]=values
                if data.split(b' ')[0]==b'PARK':
                    tmp=parking_path.with_suffix('.tmp');tmp.write_text(json.dumps(values));tmp.replace(parking_path)
                self.wfile.write(b'OK')
            finally:lock.release()
            return
        if data.startswith(b'TURN '):
            if not lock.acquire(False):
                self.wfile.write(b'{"error":"busy"}\n');return
            try:skills.turn(self,json.loads(data[5:]),publish)
            finally:lock.release()
            return
        if data==b'PING\n':self.wfile.write(b'RUA7_V5\n');return
        if data==b'STATE\n':self.wfile.write(state());return
        if data==b'FRAME\n':
            try:self.wfile.write(image())
            except (ConnectionResetError,BrokenPipeError):pass
            return
        if len(data)>512 or not data.endswith(b'\n'):return
        try:req=json.loads(data)
        except ValueError:return
        if not isinstance(req,dict):return
        if not lock.acquire(False):result=deny(req,'BUSY')
        else:
            try:result=self.trial(req)
            finally:lock.release()
        try:self.wfile.write(json.dumps(result,allow_nan=False).encode()+b'\n')
        except OSError:pass  # disconnected peer cannot receive final receipt
    def trial(self,r):
        if (set(r)!={'op','v','id','tick','manual','delta'} or r['op']!='arm14' or r['v']!=1
            or type(r['id'])!=str or not re.fullmatch('[a-f0-9]{32}',r['id']) or type(r['manual'])!=bool
            or type(r['tick'])!=int or not 0<r['tick']<2**32 or not sdk_step.valid(r['delta'])):return deny(r,'INVALID')
        if r['id'] in seen:return deny(r,'REPLAY')
        seen.add(r['id'])
        home=threading.Event()
        def monitor():
            try:
                self.connection.settimeout(2)
                while self.rfile.read(1)==b'.':pass
            except OSError:pass
            finally:home.set()
        threading.Thread(target=monitor,daemon=True).start()
        def ping():
            try:self.wfile.write(b'ALIVE\n')
            except OSError:home.set()
        def report(name):
            d.phase=name
            try:self.wfile.write(('PHASE '+name+'\n').encode())
            except OSError:home.set()
        if skills.s.skill_state.get('held') or skills.s.skill_state.get('busy'):return deny(r,'BUSY')
        START[:]=pose[0]
        d=Motor(model);d.base=START.copy();d.timeout=38+max(map(abs,r["delta"]));d.d.qpos[:]=pose[0][-14:];d.comp=1.
        from collections import deque
        d.rows=deque(maxlen=2000)
        d.ping=ping;d.last_ping=time.monotonic();d.travel=max(map(abs,r['delta']))
        d.kp,d.kd=np.array(sdk_step.GAINS[-14:]).T
        return sdk_step.execute(r,d,deny,d,home.is_set,report)
parking_path=Path(__file__).with_name('parking.json')
def valid_parking(v):
    return type(v)==list and len(v)==3 and all(type(x) in (float,int) and np.isfinite(x) for x in v) and -4<=v[0]<=9 and -10<=v[1]<=0 and -180<=v[2]<=180
def set_parking(v):
    s=skills.s
    i=s.m.body('r1pro_base_link').mocapid[0];assert i>=0
    s.d.mocap_pos[i]=[v[0],v[1],0];a=np.deg2rad(v[2])/2
    s.d.mocap_quat[i]=[np.cos(a),0,0,np.sin(a)]
    mj.mj_forward(s.m,s.d)
if __name__=='__main__':
    token=secrets.token_hex(32).encode()
    skills=Skills()
    parking=[1.78,-1.15,0]
    if parking_path.exists():
        values=json.loads(parking_path.read_text())
        if valid_parking(values):parking=values
    skills.s.worker.submit(set_parking,parking).result()
    publish()
    START[:]=pose[0]
    model=build()
    with socketserver.ThreadingTCPServer(('127.0.0.1',0),Peer) as server:
        server.daemon_threads=True
        path=Path(os.environ['LOCALAPPDATA'])/os.environ.get('RUA_LAB_ENDPOINT','RUA-G1-endpoint.json')
        tmp=path.with_suffix('.tmp')
        tmp.write_text(json.dumps([server.server_address[1],token.decode()]))
        tmp.replace(path)
        server.serve_forever()


