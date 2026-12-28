"""Pipe to a quarantined WSL SDK2 participant. Simulation only."""
import math
from collections import deque
import os
from pathlib import Path
import queue
import secrets
import subprocess
import threading
import time

from g1 import SimG1, Request

HERE = Path(__file__).resolve().parent
CMD = ['wsl.exe','-d','Ubuntu-24.04','--exec','bash','local.sh']
FLAGS = getattr(subprocess,'CREATE_NO_WINDOW',0)


def message(state):
    if len(state.q)!=29 or len(state.dq)!=29 or len(state.motorstate)!=29:
        raise ValueError("Incomplete virtual state")
    meta = (state.tick, state.mode_pr, state.fsm_id, state.fsm_mode, state.balance)
    values=[str(v if v is not None else -1) for v in meta]
    values.extend(format(float(v),'.9g') for v in state.rpy)
    for q,dq,fault in zip(state.q,state.dq,state.motorstate):
        values.extend((format(q,'.9g'),format(dq,'.9g'),str(int(fault))))
    return (' '.join(values)+'\n').encode('ascii')


class NativeLoop:
    """No network commands are accepted except inside an unshared loopback namespace."""
    def __init__(self,device):
        if type(device) is not SimG1:raise TypeError("Only SimG1 is supported")
        self.device=device
        self.ready=threading.Event()
        self.halt=threading.Event()
        self.error=''
        self.diagnostic=[]
        self.proc=None
        self.pid=None
        self.client='sdk2-'+secrets.token_hex(5)
        self.key=''
        self.applied=self.released=self.writes=self.denied=0
        self.received=0
        self.trace=deque(maxlen=256)
        self.locked=False
        self.last_arm=0.
        self.code='IDLE'
        self.q=queue.Queue(maxsize=32)
        self.overrun=threading.Event()
        self.thread=threading.Thread(target=self._loop,daemon=True,name='SDK2 virtual G1')
    def start(self):
        self.thread.start()
        return self
    def stop(self):
        self.halt.set()
    def join(self,timeout=6):
        self.thread.join(timeout)
    def probe(self,move=False,timeout=15):
        if not self.ready.is_set() or not self.pid or self.halt.is_set():raise RuntimeError('not ready')
        return subprocess.run(CMD+['join',str(self.pid),'probe' if move else 'query'],
                              cwd=HERE,capture_output=True,timeout=timeout,
                              creationflags=FLAGS,text=True,encoding='utf8',errors='replace')
    def _rx(self,stream):
        for raw in stream:
            fields=raw.decode('ascii','replace').strip().split()
            if len(fields)==4 and fields[0]=='READY' and fields[2:]==['79','lo']:
                self.pid=int(fields[1])
                self.ready.set()
            elif len(fields)==20 and fields[0]=='ARM':
                self.received+=1
                packet=(time.monotonic(),fields[1:],self.received)
                try:self.q.put_nowait(packet)
                except queue.Full:
                    self.overrun.set()
                    return
            else:
                self.diagnostic.append(' '.join(fields)[:300])
                del self.diagnostic[:-8]
    def _send(self,op,targets=''):
        return self.device.send(Request(op,self.client,self.key,targets,secrets.token_hex(8)))
    def _release(self):
        if self.key:
            if self._send('release').ok:self.released+=1
            self.key=''
    def _arm(self,fields):
        pr,w,*targets=map(float,fields)
        if pr!=0 or not 0<=w<=1 or not all(math.isfinite(q) for q in targets):
            self._release()
            return 'INVALID'
        if w==0:
            self._release()
            self.locked=False
            return 'RELEASED'
        if self.locked:return 'NO_CONTROL'
        s=self._send('state').state
        if self.key and (s.owner!=self.client or s.handover!='active'):
            self.locked=True
            self._release()
            return 'NO_CONTROL'
        if s.fsm_id!=501 or s.fsm_mode!=0 or s.held is not False:
            self._release()
            return 'MODE_OR_LOAD'
        if not self.key:
            r=self._send('acquire')
            if not r.ok:return r.code
            self.key=r.key
            r=self._send('confirm')
            if not r.ok:
                self._release()
                return r.code
        target=tuple((1-w)*q+w*t for q,t in zip(s.q[12:29],targets))
        r=self._send('native',target)
        if r.ok:
            self.applied+=1
            self.last_arm=time.monotonic()
        else:
            self.locked=True
            self._release()
        return r.code
    def _loop(self):
        try:
            p=self.proc=subprocess.Popen(CMD+['start'],cwd=HERE,stdin=subprocess.PIPE,
                                        stdout=subprocess.PIPE,stderr=subprocess.STDOUT,
                                        creationflags=FLAGS)
            reader=threading.Thread(target=self._rx,args=(p.stdout,),daemon=True)
            reader.start()
            until=time.monotonic()+180
            while not self.halt.is_set():
                if p.poll() is not None:
                    reader.join(1)
                    raise RuntimeError('WSL SDK2 exited '+str(p.returncode)+' '+' '.join(self.diagnostic)[-450:])
                if not self.ready.wait(.05):
                    if time.monotonic()>until:raise TimeoutError('WSL SDK2 timeout')
                    continue
                if self.device.closed.is_set():break
                if self.overrun.is_set():raise RuntimeError('ARM ingress overrun')
                for _ in range(12):
                    try:stamp,fields,ordinal=self.q.get_nowait()
                    except queue.Empty:break
                    if time.monotonic()-stamp<.35:self.code=self._arm(fields)
                    else:
                        self._release()
                        self.locked=True
                        self.code='EXPIRED'
                    self.trace.append(dict(t=round(stamp,6),ordinal=ordinal,code=self.code,applied=self.applied,
                                           weight=float(fields[1]),target=list(map(float,fields[2:]))))
                    if self.code not in ('OK','RELEASED'):self.denied+=1
                if self.key and time.monotonic()-self.last_arm>.5:
                    self._release()
                    self.locked=True
                    self.code='EXPIRED'
                r=self._send('state')
                if not r.ok:raise RuntimeError(r.code)
                p.stdin.write(message(r.state))
                p.stdin.flush()
                self.writes+=1
                self.halt.wait(.02)
        except Exception as exc:
            if not self.halt.is_set():self.error=str(exc)
        finally:
            self.ready.clear()
            self._release()
            if self.proc:
                try:self.proc.stdin.close()
                except OSError:pass
                try:self.proc.wait(4)
                except subprocess.TimeoutExpired:
                    self.proc.kill()
                    self.proc.wait()
                self.proc.stdout.close()
