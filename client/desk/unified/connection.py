"""Restricted Windows OpenSSH transport for the two existing Orin Light readers."""
from dataclasses import dataclass, asdict
import ipaddress, json, os, re, subprocess, tempfile, threading, time
from pathlib import Path
from vision import decode, valid

def _light_root():
    try:
        default=Path(__file__).with_name('device-default.local').read_text('utf8').strip()
    except OSError:
        default='~/rua-light'
    return os.environ.get('RUA_LIGHT_DIR',default)
ROOT=_light_root()
STORE=Path(os.environ.get('LOCALAPPDATA',str(Path.home())))/'RUA-Desk'/'connection.json'
SSH=Path(os.environ.get('SystemRoot',r'C:\Windows'))/'System32'/'OpenSSH'/'ssh.exe'
NAME=r'[a-zA-Z0-9][a-zA-Z0-9_.-]{0,252}'
STAGES=('SSH 登录','板端 Light','状态数据','头部相机')

@dataclass(frozen=True)
class Profile:
    host:str=''
    port:int=22
    user:str='unitree'
    key:str=''
    folder:str=ROOT
    alias:str=''
    fingerprint:str=''
    cloud_path:str=''

    @property
    def address(self):
        h='['+self.host+']' if ':' in self.host else self.host
        return f'{self.user}@{h}:{self.port}'

    def validate(self):
        if not all(isinstance(v,str) for k,v in asdict(self).items() if k!='port'):
            raise ValueError('请核对本机连接设置。')
        if not re.fullmatch(NAME,self.host) or re.fullmatch(r'[0-9.]+',self.host):
            try:
                if '%' in self.host:raise ValueError()
                ipaddress.ip_address(self.host)
            except ValueError:raise ValueError('请填写有效的主机名或 IP 地址。') from None
        if type(self.port)!=int or not 1<=self.port<=65535:raise ValueError('端口范围为 1 至 65535。')
        if not re.fullmatch(r'[A-Za-z_][a-zA-Z0-9_.-]{0,63}',self.user) or self.user=='root':
            raise ValueError('请填写普通板端用户名。')
        if any(v and not re.fullmatch(NAME,v) for v in (self.alias,self.fingerprint)):
            raise ValueError('SSH 别名格式不支持，请核对本机配置。')
        if not re.fullmatch(r'(?:~/|/)[A-Za-z0-9_.-]+(?:/[A-Za-z0-9_.-]+)*',self.folder) or {'.','..'} & set(self.folder.split('/')):
            raise ValueError('Light 目录请用 ~/ 或 / 开头，仅支持英文、数字、点、横线和下划线。')
        if self.key:
            if (not re.match(r'^[a-zA-Z]:[\\/]',self.key) or re.search(r'[\x00-\x1f"<>%|?*:]',self.key[2:])
                or not Path(self.key).is_file()):
                raise ValueError('请选择本机已有的 SSH 密钥文件，或留空使用默认身份。')
        if self.cloud_path and (not re.fullmatch(r'[a-zA-Z]:[\\/][^\x00-\x1f"<>%|?*:]+\.json',self.cloud_path,re.I)
                                or len(self.cloud_path)>1024):
            raise ValueError('激光点云请选本机 JSON 文件，未接入时留空。')
        return self

def aliases(path=None):
    # Import plain Host entries only. Never evaluate Match exec, Include, ProxyCommand etc.
    entries={}
    active=[]
    try:lines=(path or Path.home()/'.ssh'/'config').read_text(encoding='utf-8-sig').splitlines()
    except (OSError,UnicodeError):return {}
    for line in lines:
        m=re.fullmatch(r'\s*([a-zA-Z]+)(?:\s*=\s*|\s+)(.*?)\s*',line.split('#',1)[0])
        if not m:continue
        name,value=m[1].lower(),m[2].strip('"')
        if name=='host':
            active=[v for v in value.split() if re.fullmatch(NAME,v)]
            for v in active:entries.setdefault(v,{})
        elif name=='match':active=[]
        elif name in ('hostname','port','user','identityfile','hostkeyalias'):
            for v in active:entries[v].setdefault(name,value)
    out={}
    for a,d in entries.items():
        try:
            key=d.get('identityfile','')
            if key.startswith(('~/','~\\')):key=str(Path.home()/key[2:])
            out[a]=Profile(d.get('hostname',a),int(d.get('port',22)),d.get('user','unitree'),
                           key,ROOT,a,d.get('hostkeyalias',''))
        except ValueError:continue
    return out

def load():
    try:return Profile(**json.loads(STORE.read_text(encoding='utf-8'))).validate()
    except (OSError,ValueError,TypeError):return None

def save(p):
    p.validate()
    STORE.parent.mkdir(parents=True,exist_ok=True)
    with tempfile.NamedTemporaryFile(mode='w',encoding='utf-8',dir=STORE.parent,delete=False) as tmp:
        json.dump(asdict(p),tmp,ensure_ascii=False)
    try:os.replace(tmp.name,STORE)
    finally:Path(tmp.name).unlink(missing_ok=True)

class Issue(ValueError):
    def __init__(self,stage,tip):
        self.stage=stage
        super().__init__(tip)

def explain(stage,rc,err):
    err=err.lower()
    if rc==255 or stage==0:
        if b'host key' in err or b'identification has changed' in err:
            return Issue(0,'主机指纹未知或已变化，请先请现场管理员核验并更新可信记录。')
        if b'permission denied' in err or b'load key' in err:
            return Issue(0,'SSH 认证失败，请核对用户、密钥文件或本机代理。')
        return Issue(0,'SSH 不可达，请核对现场网络、地址和端口。')
    if rc in (124,137):return Issue(stage,STAGES[stage]+'超时，请检查板端占用。')
    if rc in (126,127) or b'shared libraries' in err:
        return Issue(stage,'程序或动态库不可用，请检查权限及 '+('librealsense2。' if stage==3 else 'SDK2 和 DDS 库。'))
    if stage==3:return Issue(3,'相机取帧失败，请检查 USB、相机占用及彩色与深度同步。')
    return Issue(stage,'未读到有效状态，请核对 eth0、DDS 域 0 和板端程序。')

# A single short-lived process per frame. Do not start a second pipeline on rapid reconnect.
_camera_lock=threading.Lock()
_last_capture={}

RIGHT_HAND_UP_ID=23

def parse_inventory(raw):
    if not isinstance(raw,bytes) or len(raw)>65600:raise Issue(2,'动作目录长度异常。')
    if re.fullmatch(rb'READY\nNO_ACTIONS(?: -?\d+)?\n?',raw):
        raise Issue(2,'手臂服务未返回可用目录。')
    match=re.match(rb'READY\nACTIONS ([1-9]\d{0,4})\n',raw)
    if not match:raise Issue(2,'动作目录报文头无效。')
    body=raw[match.end():]
    if len(body)!=int(match[1]) or len(body)>65536:raise Issue(2,'动作目录不完整。')
    try:
        groups=json.loads(body.decode('utf8'))
        if type(groups)!=list or len(groups)!=2:raise ValueError()
        for group in groups:
            if type(group)!=list or len(group)>1024:raise ValueError()
            for entry in group:
                name=entry['name']
                if type(name)!=str or not name.strip() or not name.isprintable():raise ValueError()
    except (ValueError,TypeError,KeyError,RecursionError):
        raise Issue(2,'动作目录格式无法核实。') from None
    # SDK2 uses spaces, the board's preset list uses underscores. Never match
    # a taught action, a substring, or a conflicting / duplicate preset ID.
    names=[a for a in groups[0] if a['name'].casefold() in ('right hand up','right_hand_up')]
    ids=[a for a in groups[0] if a.get('id')==RIGHT_HAND_UP_ID]
    match=(len(names)==len(ids)==1 and names[0] is ids[0] and type(ids[0]['id']) is int)
    return dict(presets=len(groups[0]),taught=len(groups[1]),
                right_hand_up_named=bool(names),right_hand_up_matched=match)

class LightReader:
    simulated=False
    def __init__(self,profile):
        self.profile=profile.validate()
        self.closed=threading.Event()
        self.proc=None
        self.issue=None
        self.camera=True
        self.state_only=False
        self.request_arm=False
        self.step_bound=False
        self.state_epoch=0
        self.keep_state=False
        self.stream=None
        self.stream_lock=threading.Lock()
    def stop_stream(self):
        with self.stream_lock:
            proc=self.stream
            self.stream=None
        if proc is not None:
            try:proc.kill()
            except OSError:pass
    def poll_state(self,args):
        import queue
        with self.stream_lock:
            if self.closed.is_set():raise Issue(0,'连接已断开。')
            if self.stream is None:
                try:
                    proc=subprocess.Popen(args,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,
                                          creationflags=subprocess.CREATE_NO_WINDOW)
                except OSError:raise Issue(0,'SSH 客户端启动失败。') from None
                self.stream=proc
                lines=self.lines=queue.Queue()
                def read_lines():
                    try:
                        for line in iter(proc.stdout.readline,b''):
                            if line.startswith((b'STATE ',b'NO_STATE',b'LOCO ',b'NO_LOCO')):
                                lines.put(line)
                    finally:
                        lines.put(None)
                        proc.wait()
                        proc.stdin.close()
                        proc.stdout.close()
                threading.Thread(target=read_lines,daemon=True).start()
            proc=self.stream
            lines=self.lines
        try:
            proc.stdin.write(b'state\nloco\n')
            proc.stdin.flush()
            a=lines.get(timeout=4)
            if not a or not a.startswith(b'STATE '):raise ValueError()
            b=lines.get(timeout=3)
            if not b or not b.startswith(b'LOCO '):raise ValueError()
            return a+b
        except (ValueError,queue.Empty,OSError):
            self.stop_stream()
            raise explain(2,1,b'') from None
    def close(self):
        self.closed.set()
        self.stop_stream()
        p=self.proc
        if p and p.poll() is None:
            try:p.kill()
            except OSError:pass

    def _run(self,stage,*,inventory=False,listener=False,arm_preview=None,arm_commit=None):
        if stage==3 and (self.state_only or self.request_arm):raise Issue(3,'关节通道不打开相机。')
        p=self.profile
        directory='"$HOME/'+p.folder[2:]+'"' if p.folder.startswith('~/') else "'"+p.folder+"'"
        base='ulimit -c 0; cd '+directory+' && '
        commands=(
            "printf 'RUA_SSH_OK\\n'",
            base+'{ command -v timeout >/dev/null || exit 41; test -d /sys/class/net/eth0 || exit 42; '
                 'test -f ./state && test -x ./state || exit 43; '
                 'if test -f ./camera && test -x ./camera; then echo RGBD; else echo STATE_ONLY; fi; }',
            base+"printf 'state\\nloco\\n' | timeout -k 1 9 ./state",
            base+'exec timeout -k 2 14 ./camera rgbd')
        if self.state_only and stage==1:
            probe=commands[1]+' && { (cd "$HOME/rua-unified-v1" && sha256sum --status -c SDK_STEP.SHA256 && timeout 2 /usr/bin/python3 -I -B arm_gate.py --step-capability) 2>/dev/null || echo STEP22_UNBOUND; }'
            commands=(commands[0],probe,*commands[2:])
        if inventory:
            if stage!=2:raise Issue(2,'动作目录仅支持只读查询。')
            commands=(*commands[:2],base+"printf 'actions\\n' | timeout -k 1 9 ./state",commands[3])
        if listener:
            if stage!=2 or inventory:raise Issue(2,'执行服务仅支持独立只读检查。')
            check=("rows=$(ss -H -ltn 'sport = :18839' 2>/dev/null) || exit 45; "
                   "if printf '%s\\n' \"$rows\" | grep -q ' 127[.]0[.]0[.]1:18839 '; "
                   "then echo LISTENER; else echo ABSENT; fi")
            commands=(*commands[:2],check,commands[3])
        if arm_commit is not None:
            from board_preview import Permit,ShoulderStep
            if type(arm_commit) not in (Permit,ShoulderStep) or arm_preview is not None or not self.state_only or not self.request_arm:
                raise Issue(2,'未取得本轮执行许可。')
            if not self.step_bound or type(arm_commit) is not ShoulderStep:
                raise Issue(2,'未连接 XR 腰部保持通道，未发送。')
            arm_preview=arm_commit.consume(self)
        if arm_preview is not None:
            if stage!=2 or listener or inventory or type(arm_preview)!=bytes or len(arm_preview)>512:
                raise Issue(2,'错误的关节请求。')
            packet=json.loads(arm_preview)
            expected='preview' if arm_commit is None else ('arm7' if type(arm_commit)==ShoulderStep else 'execute')
            if packet.get('op')!=expected or arm_preview.count(b'\n')!=1 or not arm_preview.endswith(b'\n'):
                raise Issue(2,'只读通道仅接受目标预检。')
            check=('ulimit -c 0; cd "$HOME/rua-arm-v299" && sha256sum --status -c GATE.SHA256 '
                   '&& exec timeout -k 1 10 /usr/bin/python3 -I -B arm_gate.py')
            if expected=='arm7':check=check.replace('timeout -k 1 10 ', 'timeout -k 1 68 ').replace('rua-arm-v299','rua-unified-v1').replace('GATE.SHA256','SDK_STEP.SHA256')
            commands=(*commands[:2],check,commands[3])
        args=[str(SSH),'-F','none','-T','-o','BatchMode=yes','-o','StrictHostKeyChecking=yes',
              '-o','ForwardAgent=no','-o','ClearAllForwardings=yes','-o','ConnectTimeout=5',
              '-o','PreferredAuthentications=publickey','-o','UpdateHostKeys=no','-o','PermitLocalCommand=no']
        if p.fingerprint:args+=['-o','HostKeyAlias='+p.fingerprint]
        if p.key:args+=['-o','IdentitiesOnly=yes','-i',p.key]
        args+=['-p',str(p.port),'-l',p.user,p.host,commands[stage]]
        if self.closed.is_set():raise Issue(0,'连接已断开。')
        if (self.keep_state and self.state_only and stage==2 and not inventory and not listener
                and arm_preview is None and arm_commit is None):
            args[-1]=base+'exec timeout -k 1 1800 ./state'
            return self.poll_state(args)
        try:
            proc=subprocess.Popen(args,stdin=subprocess.DEVNULL if arm_preview is None else subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,
                                  creationflags=subprocess.CREATE_NO_WINDOW)
        except OSError:raise Issue(0,'无法启动 Windows OpenSSH 客户端，请检查系统可选功能。') from None
        self.proc=proc
        try:
            if self.closed.is_set():self.close()
            if arm_preview is None:out,err=proc.communicate(timeout=(9,9,16,23)[stage])
            elif expected=="arm7":
                out,err=stream_trial(proc,arm_preview,arm_commit)
            else:out,err=proc.communicate(input=arm_preview,timeout=14)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.communicate()
            raise Issue(stage,STAGES[stage]+'超时，请检查网络和板端服务。') from None
        finally:self.proc=None
        if self.closed.is_set():raise Issue(0,'连接已断开。')
        rc=proc.returncode
        if stage==1 and rc and rc!=255:
            raise Issue(1,{41:'板端缺少 timeout，请检查系统环境。',42:'未找到 eth0，请核对开发板及网卡。',
                           43:'缺少可执行的 state，请核对 Light 目录和权限。'}.get(rc,'无法进入 Light 目录，请核对路径和权限。'))
        if rc:raise explain(stage,rc,err)
        return out

    def action_inventory(self):
        # Light state.cpp: fixed read request only. Never echo taught names.
        raw=self._run(2,inventory=True)
        return parse_inventory(raw)

    def arm_listener(self):
        # Inspect the dev7 loopback listener without connecting, taking a
        # lease, or competing with an existing operator for bridge ownership.
        reply=self._run(2,listener=True).strip()
        if reply not in (b'LISTENER',b'ABSENT'):raise Issue(2,'无法核实机载运动桥。')
        return reply==b'LISTENER'

    def call(self,cam):
        self.issue=None
        try:
            if cam:return self._run(3)
            for attempt in range(2):
                try:
                    out=self._run(2)
                    if b'NO_STATE' not in out:return out
                    raise explain(2,1,b'')
                except Issue as e:
                    self.state_epoch+=1
                    if (attempt or not self.state_only or e.stage!=2 or 'eth0' not in str(e)
                            or self.closed.wait(.25)):raise
        except Issue as e:
            self.issue=e
            raise

    def read(self):
        try:
            if not self.camera:raise Issue(3,'相机未就绪，请检查 camera、USB 和占用后重新连接。')
            with _camera_lock:
                key=self.profile.host.lower()
                if self.closed.wait(max(0,_last_capture.get(key,0)+6-time.monotonic())):raise Issue(0,'连接已断开。')
                started=time.monotonic()
                try:raw=self.call(True)
                finally:_last_capture[key]=time.monotonic()
            try:f=decode(raw,started)
            except ValueError as e:
                if raw.startswith(b'NO_CAMERA'):raise Issue(3,'未发现 D435i，请检查板端 USB 连接和权限。')
                if raw.startswith(b'MULTIPLE_CAMERAS'):raise Issue(3,'识别到多台 D435i，请先确认头部相机。')
                raise Issue(3,'RGB-D 数据不完整或已过期，请检查网络和相机同步。') from None
            if not valid(f.z).any():raise Issue(3,'无有效深度，请检查遮挡及相机连接。')
            return f
        except Issue as e:
            self.issue=e
            self.camera=False
            raise

    def diagnose(self,device,report):
        from g1 import Request
        report(0,'正在登录')
        if self._run(0).strip()!=b'RUA_SSH_OK':raise Issue(0,'SSH 回显异常，请检查板端登录脚本。')
        report(0,'已验证',True)
        report(1,'核对目录')
        lines=self._run(1).strip().splitlines()
        check=lines[0] if lines else b''
        self.step_bound=bool(self.state_only and lines[1:]==[b'RUA7_V1'])
        if check not in (b'RGBD',b'STATE_ONLY'):raise Issue(1,'无法验证 Light 程序，请核对目录。')
        self.camera=check==b'RGBD' and not self.state_only
        report(1,'程序就绪' if self.camera else '仅 state',True)
        report(2,'读取中')
        state=device.send(Request('state'))
        if not state.ok:raise self.issue or Issue(2,'未取得 29 轴状态，请核对 Light 版本和 DDS。')
        report(2,'29 轴 · '+('FSM '+str(state.state.fsm_id) if state.state.fsm_id is not None else '模式未知'),True)
        if self.state_only:
            report(3,'已跳过',True)
            return state
        if not self.camera:raise Issue(3,'缺少可执行的 camera，请核对 Light 目录与 librealsense2。')
        report(3,'取帧中')
        obs=device.send(Request('observe'))
        if not obs.ok:raise self.issue or Issue(3,'相机数据异常，请检查 D435i。')
        report(3,'RGB-D 有效',True)
        return obs

def stream_trial(proc,packet,trial):
    replies=[];errors=[]
    def receive():
        for line in proc.stdout:
            if line.startswith(b'PHASE '):
                trial.phase=line[6:].decode('ascii','replace').strip()
                trial.phase_at=time.monotonic()
            elif line.startswith(b'{'):replies.append(line)
    def stderr():
        errors.append(proc.stderr.read())
    workers=[threading.Thread(target=x,daemon=True) for x in (receive,stderr)]
    for worker in workers:worker.start()
    limit=time.monotonic()+75
    try:
        proc.stdin.write(packet);proc.stdin.flush()
        while proc.poll() is None:
            if time.monotonic()>limit:raise subprocess.TimeoutExpired('arm7',75)
            if trial.session.closed.is_set() or trial.session.cancel.is_set():trial.home.set()
            proc.stdin.write(b'R' if trial.home.is_set() else b'.')
            proc.stdin.flush()
            time.sleep(.15)
    except (BrokenPipeError,OSError):pass
    finally:
        try:proc.stdin.close()
        except OSError:pass
    proc.wait(timeout=max(.1,limit-time.monotonic()))
    for worker in workers:worker.join(1)
    return b''.join(replies),b''.join(errors)
