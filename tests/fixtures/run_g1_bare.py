"""CPU workstation entry. Local safety decisions and motion authority stay on Orin."""
import argparse
from contextlib import contextmanager, ExitStack
import getpass
import json
import math
import os
from pathlib import Path
import secrets
import signal
import subprocess
import sys
import threading
import time
import traceback
import warnings

sys.dont_write_bytecode = True
import numpy as np
from PIL import Image
from tongyuan_rua import __version__
from tongyuan_rua.core import audit, loop, sandbox
from tongyuan_rua.core.contracts import ControlTier
from dataclasses import asdict
from http.client import HTTPConnection
import base64
from tongyuan_rua.core.contracts import PlatformSpec
from tongyuan_rua.platforms.unitree_g1 import ACTIONS, Adapter
from tongyuan_rua.platforms.unitree_g1.safety_gate import SafetyGate, Ticket, result
from tongyuan_rua.tool_core import Frame
from tongyuan_rua.providers.base import decode
from openai_responses_client import Responses, ModelError, MODEL

HERE = Path(__file__).resolve().parent
WORKER_HASH = 'f9c5d562cd0aabc078444dadb4d6ea05ac941f1e435c1a57b9de36fe07e95664'


class Halt(RuntimeError):
    pass


def require(ok, reason):
    if not ok:
        raise Halt(reason)


class Cell:
    """Portable host for the unchanged R20 protocol. No panel, simulation or host env."""
    max_requests = 32

    def __init__(self, folder):
        self.folder = folder
        self.index = self.serial = 0

    def __enter__(self):
        worker = HERE/'framework_worker.py'
        require(audit.digest(worker.read_bytes()) == WORKER_HASH, 'WORKER_HASH')
        env = {k: v for k, v in os.environ.items() if k.upper() in ('SYSTEMROOT', 'WINDIR')}
        self.process = subprocess.Popen([sys.executable, '-I', '-S', '-B', '-X', 'utf8', str(worker)],
            env=env, cwd=self.folder, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL, close_fds=True)
        return self

    def __exit__(self, *_):
        p = self.process
        if p.poll() is None:
            p.kill()
        p.wait(timeout=3)
        p.stdin.close()
        p.stdout.close()

    def exchange(self, obj):
        p = self.process
        data = json.dumps(obj, allow_nan=False).encode('ascii') + b'\n'
        require(len(data) <= 262145, 'CELL_TOO_LARGE')
        def rpc():
            p.stdin.write(data)
            p.stdin.flush()
            return p.stdout.readline(262147)
        raw = sandbox.bounded(time.monotonic()+self.timeout_s, rpc, 'python')
        require(raw.endswith(b'\n') and len(raw) <= 262146, 'WORKER_PROTOCOL')
        msg = decode(raw)
        require(msg['cell'] == self.index and msg['type'] in ('request','result'), 'WORKER_CELL')
        if msg['type'] == 'request':
            self.requests += 1
            self.serial += 1
            require(self.requests <= 32 and msg['request'] == self.serial and msg['method'] in ('state','tool')
                    and type(msg['arguments']) is dict, 'WORKER_RPC')
        return msg

    def begin(self, code):
        self.index += 1
        self.requests = 0
        return self.exchange(dict(type='cell', cell=self.index, code=code))

    def reply(self, value):
        return self.exchange(dict(type='reply', cell=self.index, request=self.serial, value=value))


class LeaseClient:
    """One HTTP request per RPC, no session recovery, redirects, proxies or command retries."""
    def __init__(self, cli, port, token, motion, folder):
        self.headers = {'Authorization':'Bearer '+token,'Content-Type':'application/json'}
        if motion: self.headers['X-Motion'] = motion
        self.folder, self.port, self.expected_hand = folder, port, cli.hand
        self.motion_profile = getattr(cli, 'motion_profile', None)
        self.mode = 'shadow' if cli.mode == 'smoke' else cli.mode
        self.closed = threading.Event()
        self.lock = threading.Lock()
        self.stop_lock = threading.Lock()
        self.poisoned = False
        self.index = self.counter = 0
        self.identity = {}
        self.model = self  # only FK computed by the calibrated Orin model is accepted

    def rpc(self, path, **kw):
        http = HTTPConnection('127.0.0.1', self.port, timeout=.18 if path=='beat' else 8)
        try:
            http.request('POST', '/'+path, json.dumps(dict(self.identity, **kw), allow_nan=False), self.headers)
            r = http.getresponse()
            require(r.status == 200 and 0 < int(r.getheader('Content-Length')) <= 96000000, 'G1_RPC_DENIED:'+path)
            return decode(r.read())
        finally:
            http.close()

    def validate(self, info):
        if self.mode == 'motion':
            require(info.get('motion_profile') == self.motion_profile, 'MOTION_PROFILE_MISMATCH')
            walk, posture = info.get('enable_loco'), info.get('enable_posture')
            require(type(walk) is bool and type(posture) is bool, 'LOCO_FLAGS_MISSING')
            if self.motion_profile is not None:
                require(not walk and not posture and info.get('validated') is True, 'LEFT_TRIAL_ONLY')
            if walk or posture:
                require(info.get('loco_backend') == 'unitree_sdk2_loco', 'OFFICIAL_LOCO_REQUIRED')
        require(info['session']==self.identity['session'] and info['mode']==self.mode and
                info['calibration']==self.calibration and info['end_effector']==self.end_effector and
                not info['stop_failed'] and not self.poisoned, 'SITE_CHANGED_OR_LOST')
        if self.starting:
            require(info['latched'] and info['fault']=='START_LOCKED' and info['validated'], 'START_LOCK_REQUIRED')
        else:
            require(not info['latched'] and info['fault'] is None and not info['stop_pending'], 'LOCKED')

    def beat(self):
        with self.lock:
            self.index += 1
            sent = time.monotonic()
            self.validate(self.rpc('beat', index=self.index))
            self.last = sent

    def trip(self, *_):
        self.poisoned = True
        self.closed.set()
        try:
            r = self.rpc('stop')
            confirmed = r['latched'] and not r['stop_pending'] and not r['stop_failed']
        except Exception:
            confirmed = False
        if not confirmed: print('无法确认锁停，请立即使用现场独立急停！', file=sys.stderr)
        audit.write(self.folder/'estop.json',dict(latched_and_confirmed=confirmed, heartbeats=self.index, commands=self.counter))
        return confirmed

    @contextmanager
    def lease(self, deadline):
        hello = self.rpc('hello', mode=self.mode)
        self.identity = dict(session=hello['session'],owner=hello['owner'])
        self.starting = self.mode=='motion'
        self.calibration, self.end_effector = hello['calibration'], hello['end_effector']
        require(hello['mode']==self.mode or (self.mode,hello['mode'])==('readonly','calibration'), 'MODE_MISMATCH')
        self.mode = hello['mode']
        def watch():
            try:
                while not self.closed.wait(.035):
                    self.live()
                    self.beat()
            except BaseException:
                self.poisoned = True
                if not self.closed.is_set(): stop(self, self.folder)
        worker = threading.Thread(target=watch,daemon=True,name='g1-heartbeat')
        self.deadline = deadline
        try:
            self.validate(hello)
            if self.mode in ('shadow','motion'):
                require(self.end_effector==self.expected_hand, 'TASK_HAND_MISMATCH')
            audit.write(self.folder/'site.json', {k:v for k,v in hello.items() if k not in ('owner','session')})
            self.beat()
            worker.start()
            if self.starting:
                require(sys.stdin.isatty() and sys.stdout.isatty(), 'OPERATOR_TERMINAL_REQUIRED')
                require(input('现场核准急停、隔离、站立、独占与本地复位后输入 MANUAL_RESET：')=='MANUAL_RESET','CANCELLED')
                with warnings.catch_warnings():
                    warnings.simplefilter('error', getpass.GetPassWarning)
                    key = getpass.getpass('独立现场复位凭据（不回显）：')
                self.beat()
                with self.lock:
                    self.live()
                    r = self.rpc('reset',key=key,confirmation='MANUAL_RESET')
                    require(r['session'] != self.identity['session'], 'SESSION_ROTATION')
                    self.identity['session'] = r['session']
                    self.starting = False
                    self.validate(r)
                self.beat()
            yield self.live
            self.live()
        except BaseException:
            stop(self, self.folder)
            raise
        finally:
            self.closed.set()
            try: stop(self, self.folder)
            finally:
                if worker.ident: worker.join(2)

    def live(self):
        now = time.monotonic()
        require(not self.poisoned and now < self.deadline and now-self.last < SafetyGate.WATCHDOG,'LEASE_OR_WALL_EXPIRED')

    def discover(self):
        data = self.rpc('discover')
        self.validate(data)
        self.pcc = PlatformSpec.from_dict(data['pcc'])
        require(self.pcc.platform=='unitree_g1' and self.pcc.embodiment=='g1_edu_29.'+self.end_effector,
                'PLATFORM_OR_HAND')
        return self.pcc, data

    def frames(self, data, t):
        views = {}
        for c in self.pcc.cameras:
            require(c.name in ('head','left_wrist','right_wrist'), 'VIEW_NAME')
            x = data[c.name]
            def array(k, dtype): return np.frombuffer(base64.b64decode(x[k],validate=True),dtype)
            rgb = array('rgb','u1').reshape(c.height,c.width,3)
            depth = array('depth','<f4').reshape(c.height,c.width) if c.depth else None
            views[c.name] = Frame(t.seq,c.name,x['K'],x['T'],depth,rgb,reference='current_base',base_epoch=t.epoch)
        require('head' in views,'HEAD_REQUIRED')
        return views

    def observe(self):
        d = self.rpc('observe')
        self.validate(d)
        t = Ticket(**d['ticket'])
        require(t.session==d['session'] and t.generation==d['generation'], 'BAD_TICKET')
        self.transforms = d['fk']
        return t,d['state'],self.frames(d['frames'],t),PlatformSpec.from_dict(d['pcc'])

    def fk(self, side, q): return np.asarray(self.transforms[side],float)

    def command(self, ticket, tool, args):
        self.live()
        self.counter += 1
        try:
            data = self.rpc('command',ticket=asdict(ticket),number=self.counter,tool=tool,args=args)
            require(data['number']==self.counter,'ACK_ORDER')
            reply = data['reply']
            audit.write(self.log_turn/'ack.json',data)
            if reply['receipt']['steps'] is None: self.poisoned=True
            return reply
        except BaseException:
            self.poisoned=True
            raise


def stop(client, folder):
    with client.stop_lock:
        if not (folder/'estop.json').exists():
            require(client.trip(), 'STOP_UNCONFIRMED')


class G1Adapter(Adapter):
    def prompt(self, rounds):
        return super().prompt(rounds) + (
            ' Use math only and keyword arguments, f=robo.state()["frame"]. '
            'Only move_pair may move both arms together. Check balance flags on every observation. '
            'Shadow eligibility is not execution. Reobserve after rejection; never replay. '
            'Stop with empty code and done=true if complete, unsafe or uncertain.')

    def native(self, cell, method, name, args):
        self.live()
        if method=='state' or name=='measure': return super().native(cell,method,name,args)
        def reject(why): return dict(ok=False,steps=0,reason=why,eligible=False,pcc=result(why)['receipt'])
        if self.used: return reject('REOBSERVE_NEXT_TURN')
        self.used = True
        if name not in ACTIONS or method!='tool': return reject('UNSUPPORTED_G1_ACTION')
        if type(args.get('frame')) is not int or args['frame']!=self.frame: return reject('STALE_FRAME')
        if self.gate.mode=='motion':
            if name=='grip' and not self.pcc.grippers: return reject('UNSUPPORTED_END_EFFECTOR')
            preview = self.gate.rpc('preview',ticket=asdict(self.ticket))
            if preview['info']['rejected']: return reject('REOBSERVE:'+preview['info']['rejected'])
            for k,f in self.gate.frames(preview['frames'], self.ticket).items():
                Image.fromarray(f.rgb).save(self.turn/('review_'+k+'.jpg'),quality=95)
            print('现场复核本轮原图、review_图、路径、持物与人员隔离：',self.turn,name,json.dumps(args, ensure_ascii=True))
            challenge = 'APPROVE '+secrets.token_hex(3)
            require(input('仅同意此次候选请键入 '+challenge+'：')==challenge,'OPERATOR_DECLINED')
            audit.append(self.turn/'approval.jsonl',dict(approved=True,frame=self.frame))
        self.live()
        require(time.monotonic()+9 < self.sim.deadline, 'INSUFFICIENT_WALL_FOR_ACK')
        self.sim.status['dispatch_state']='awaiting_confirmation'
        reply = super().native(cell,method,name,args)
        self.sim.status['dispatch_state']='confirmed'
        require(not reply['steps'] or self.gate.mode=='motion', 'SHADOW_EXECUTED')
        return reply


def decide(folder, cli, task, client, model, mode, deadline, live, summary):
    pcc, discovery = client.discover()
    audit.write(folder/'discovery.json', pcc.to_dict())
    require(discovery['session'] == client.identity['session'] and discovery['mode'] == mode, 'SESSION_OR_MODE_CHANGED')
    require(pcc.control_tier == (ControlTier.C1_POS_TRAJ if mode == 'motion' else ControlTier.C0_READONLY),
            'CONTROL_TIER')
    adapter = G1Adapter(client, dict(**task, mode=mode, pcc=pcc.to_dict()))
    adapter.live = live
    adapter.sim.deadline = deadline
    summary['native'] = adapter.sim.status
    budget = sandbox.Budget(rounds=cli.rounds, wall=cli.wall_s, model=cli.turn_timeout_s)
    meters = summary['seconds'] = dict(python=0., native=0., model=0.)
    prompt = adapter.prompt(budget.rounds)
    (folder/'system.txt').write_text(prompt, encoding='utf8')
    feedback = {'instruction': task['instruction']}
    with Cell(folder) as cell:
        summary['worker_pid'] = cell.process.pid
        audit.write(folder/'equipment.json', dict(profile='bare', tools=[], skills=[], extra_services=[], model=summary['model'],
            backend=cli.backend, effort=cli.effort, service_tier='default',
            worker_pid=cell.process.pid, worker_sha256=WORKER_HASH, budget=vars(budget)))
        for n in range(1, budget.rounds+1):
            live()
            if n > 1: adapter.refresh()
            summary['round'] = n
            turn, items = loop._observe(folder, adapter, n, feedback, [], None, budget)
            adapter.turn, adapter.used = turn, False
            client.log_turn = turn
            ticket = adapter.ticket
            audit.write(turn/'binding.json', dict(frame=ticket.seq, epoch=ticket.epoch,
                        generation=ticket.generation, calibration=client.calibration))
            sent = client.counter
            def unsent():
                live()
                require(client.counter == sent and not adapter.used and not adapter.sim.poisoned, 'DECISION_ALREADY_DISPATCHED')
            start = time.monotonic()
            print('round', n, 'frame', ticket.seq, 'model', summary['model'], cli.backend, cli.effort, flush=True)
            try:
                answer = model.decide(prompt, items, turn, min(deadline, start+budget.model), unsent)
            finally:
                meters['model'] += time.monotonic()-start
            audit.write(turn/'decision.json', answer)
            unsent()
            if answer['done']:
                return 'agent_done'
            try:
                feedback, _ = sandbox.execute(adapter, cell, None, answer['code'], turn, deadline, budget, meters, {})
            except BaseException:
                try:
                    stop(client, folder)
                finally:
                    loop._incomplete_dispatch(turn, adapter)
                raise
            records = loop._motion_records(adapter.action_receipt, feedback)
            audit.write(turn/'pcc_receipts.json', records)
            require(not adapter.sim.poisoned and not client.poisoned, 'NO_CONTINUATION')
            live()
            model.commit(answer, feedback)
    return 'round_budget'


def session(cli, folder, task, summary, deadline):
    with ExitStack() as stack:
        example = None
        mode = cli.mode
        if mode=='smoke':
            from smoke_local import fixture
            example = stack.enter_context(fixture(folder,cli.backend,cli.effort,cli.hand))
            token,port,mode = example.token,example.port,'shadow'
        else:
            token,port = os.getenv('RUA_READ_TOKEN',''),cli.port
        motion = os.getenv('RUA_MOTION_TOKEN','') if mode=='motion' else None
        require(len(token)>=32 and token.isascii() and token.isalnum(),'RUA_READ_TOKEN_REQUIRED')
        if mode=='motion':
            require(len(motion)>=32 and motion!=token and motion.isascii() and motion.isalnum(),'DISTINCT_MOTION_TOKEN_REQUIRED')
        client = LeaseClient(cli,port,token,motion,folder)
        if mode!='readonly':
            if cli.backend == 'pi':
                from pi_transport.recovery import Pi
                model = Pi(folder, cli.effort, fixture=example)
                stack.callback(model.close)
                model.start(deadline)
            else:
                model = Responses(effort=cli.effort, smoke_url=example.url if example else None,
                                  placeholder=example.placeholder if example else None, relay=cli.relay)
        with client.lease(deadline) as live:
            if mode=='readonly':
                pcc,_ = client.discover()
                require(pcc.control_tier==ControlTier.C0_READONLY, 'READ_ONLY_REQUIRED')
                _,state,frames,_=client.observe()
                audit.write(folder/'report.json',dict(pcc=pcc.to_dict(),state=state,
                    views={k:dict(K=f.K.tolist(),T=f.T.tolist()) for k,f in frames.items()}))
                for k,f in frames.items(): Image.fromarray(f.rgb).save(folder/(k+'.jpg'),quality=95)
                return 'discovery_only'
            status = decide(folder,cli,task,client,model,mode,deadline,live,summary)
        if example: example.verify()
        return status


def arguments():
    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument('--mode', choices=('smoke','readonly','shadow','motion','chat'), default='smoke')
    parser.add_argument('--backend', choices=('pi','api'), default='pi', help='pi: ChatGPT OAuth (default); api: OPENAI_API_KEY')
    parser.add_argument('--effort', choices=('medium','high','xhigh'), default='high', help='reasoning effort (default high)')
    parser.add_argument('--hand', choices=('rubber_hand','brainco_revo2'),default='rubber_hand')
    parser.add_argument('--instruction')
    parser.add_argument('--full-description')
    parser.add_argument('--task-file', type=Path, help='JSON or TXT: instruction, blank line, full description')
    parser.add_argument('--rounds', type=int, default=40)
    parser.add_argument('--wall-s', type=float, default=2400.)
    parser.add_argument('--turn-timeout-s', type=float, default=300.)
    parser.add_argument('--port', type=int, default=18839)
    parser.add_argument('--output-root', type=Path)
    parser.add_argument('--confirm-site-commissioned', action='store_true')
    parser.add_argument('--relay', action='store_true', help='Windows chat: relay.json + URL-bound Windows credential')
    cli = parser.parse_args()
    if cli.relay:
        if cli.mode != 'chat' or cli.backend != 'api' or sys.platform != 'win32':
            parser.error('--relay requires Windows --mode chat --backend api')
        from relay import Relay
        try:
            cli.relay = Relay.load()
        except (OSError, ValueError) as exc:
            parser.error(str(exc))
    else:
        cli.relay = None
    if cli.mode == 'motion' and not cli.confirm_site_commissioned:
        parser.error('motion requires --confirm-site-commissioned and on-site acceptance')
    if not 1 <= cli.rounds <= 100 or not all(math.isfinite(x) and x > 0 for x in (cli.wall_s,cli.turn_timeout_s)):
        parser.error('invalid budget')
    if cli.mode in ('readonly', 'chat'):
        return cli, None
    if cli.task_file and (cli.instruction is not None or cli.full_description is not None):
        parser.error('choose either --task-file or both task strings')
    if cli.mode == 'smoke' and not any((cli.task_file,cli.instruction,cli.full_description)):
        cli.task_file = HERE/'example_tasks'/('desktop_push_rubber_hand.json' if cli.hand=='rubber_hand' else 'desktop_pick_place_revo2.json')
    if cli.task_file:
        required = {'desktop_pick_place_revo2.json':'brainco_revo2','desktop_push_rubber_hand.json':'rubber_hand',
                    'box_carry_bimanual_rubber_hand.json':'rubber_hand'}
        if required.get(cli.task_file.name, cli.hand)!=cli.hand: parser.error('wrong --hand for task')
        text = cli.task_file.read_bytes().decode('utf-8-sig')
        if cli.task_file.suffix.lower() == '.txt':
            a, _, b = text.partition('\r\n\r\n' if '\r\n\r\n' in text else '\n\n')
            task = dict(instruction=a, full_description=b)
        else:
            task = decode(text)
    else:
        task = dict(instruction=cli.instruction, full_description=cli.full_description)
    if type(task) is not dict or set(task) != {'instruction','full_description'} or not all(
            type(x) is str and x.strip() for x in task.values()):
        parser.error('both non-empty original task texts are mandatory')
    return cli, task


def main():
    os.umask(0o077)
    cli, task = arguments()
    if cli.mode == 'chat':
        from g1_chat import chat
        require(__version__ == '2.0.0.dev7', 'WRONG_RUA_VERSION')
        return chat(cli, _run_task)
    return _run_task(cli, task)


def _run_task(cli, task):
    start = time.monotonic()
    root = cli.output_root or Path.home()/'rua-g1-runs'
    folder = root/(time.strftime('%Y%m%d-%H%M%S')+'-'+cli.mode+'-'+secrets.token_hex(4))
    folder.mkdir(parents=True, mode=0o700)
    print('Evidence:', folder, flush=True)
    summary = dict(mode=cli.mode, version=__version__, terminal='aborted', profile='bare',
                   backend=cli.backend, effort=cli.effort, model=cli.relay.model if cli.relay else MODEL, service_tier='default')
    def interrupt(*_):
        raise KeyboardInterrupt
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, interrupt)
    try:
        require(__version__ == '2.0.0.dev7', 'WRONG_RUA_VERSION')
        summary['terminal'] = session(cli, folder, task, summary, start+cli.wall_s)
        print(summary['terminal'], '(not proof of task success)')
        return 0
    except BaseException as exc:
        # Do not print URLs, exception bodies, credentials, request objects or environment.
        summary['error'] = str(exc) if isinstance(exc, (Halt,ModelError)) else type(exc).__name__
        summary['trace'] = [dict(module=Path(f.filename).name, line=f.lineno, function=f.name)
                            for f in traceback.extract_tb(exc.__traceback__)]
        if summary.get('native', {}).get('dispatch_state') in ('unknown','awaiting_confirmation'):
            summary['error'] = 'ACK_UNKNOWN_NO_REPLAY'
        print('STOP:', summary['error'], file=sys.stderr)
        return 130 if isinstance(exc, KeyboardInterrupt) else 1
    finally:
        summary['elapsed_s'] = time.monotonic()-start
        audit.write(folder/'result.json', summary)


if __name__ == '__main__':
    raise SystemExit(main())
