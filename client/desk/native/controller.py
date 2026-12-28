"""Persistent official SDK2 client in a verified SimG1-only WSL namespace.

A successful write is a DDS transport result. Ownership, execution and
physical outcome must be checked independently by the caller.
"""
import math
import queue
import subprocess
import threading
from pathlib import Path


class Controller:
    """One synchronous reader/writer. Never connects to a network outside SimG1."""
    def __init__(self,pid):
        if isinstance(pid,bool) or not str(pid).isdecimal() or int(pid)<2:
            raise ValueError('Expected PID of an isolated SimG1 bridge')
        self.pid=int(pid)
        self._lock=threading.RLock()
        self._lines=queue.Queue()
        self.closed=False
        self._log=[]
        self._proc=subprocess.Popen(
            ['wsl.exe','-d','Ubuntu-24.04','--exec','bash','local.sh','join',str(self.pid),'control'],
            cwd=Path(__file__).resolve().parent, stdin=subprocess.PIPE,stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
        self._reader=threading.Thread(target=self._read,daemon=True,name='SDK2 client replies')
        self._reader.start()
        try:
            self._wait('READY',10)
        except BaseException:
            self.close()
            raise

    def _read(self):
        try:
            for line in self._proc.stdout:
                text=line.decode('ascii','replace').strip()
                if text.startswith('CTRL '):
                    self._lines.put(text[5:].split())
                else:
                    self._log.append(text[:150])
                    del self._log[:-4]
        finally:
            self._lines.put(None)

    def _wait(self,expected,timeout):
        try:fields=self._lines.get(timeout=timeout)
        except queue.Empty:raise TimeoutError('No response from native SDK2 client') from None
        if not fields:raise ConnectionError('SDK2 client exited: '+' '.join(self._log))
        if fields[0] in ('STALE','TIMEOUT','RPC_TIMEOUT'):
            raise TimeoutError('SDK2 '+fields[0])
        if fields[0]!=expected:raise ConnectionError('Unexpected SDK2 reply')
        return fields[1:]

    def _exchange(self,line,expected):
        with self._lock:
            if self.closed:raise ConnectionError('SDK2 client closed')
            try:
                self._proc.stdin.write((line+'\n').encode('ascii'))
                self._proc.stdin.flush()
                return self._wait(expected,1.8 if expected=='STATE' else .75)
            except BaseException:
                self.close()
                raise

    def state(self):
        """Fresh LowState after previous read, plus three native Loco RPC replies."""
        fields=self._exchange('S','STATE')
        if len(fields)!=8+3*29:
            self.close()
            raise ConnectionError('Invalid HG LowState length')
        tick,pr,a,fsm,b,mode,c,bal=map(int,fields[:8])
        q=list(map(float,fields[8::3]))
        dq=list(map(float,fields[9::3]))
        if not all(math.isfinite(v) for v in q+dq):
            self.close()
            raise ConnectionError('Nonfinite HG feedback')
        return dict(tick=tick,mode_pr=pr,q=q,dq=dq,fsm_id=fsm,fsm_mode=mode,codes=[a,b,c],
                    balance=bal if c==0 else None,motorstate=list(map(int,fields[10::3])))

    def write(self,target17,weight):
        """One rt/arm_sdk sample with q[12:29] and weight in slot 29."""
        values=[float(weight),*(float(q) for q in target17)]
        if len(values)!=18 or not all(math.isfinite(x) for x in values) or not 0<=values[0]<=1:
            raise ValueError('Expected 17 finite positions and weight in [0,1]')
        fields=self._exchange('W '+' '.join(format(v,'.9g') for v in values),'WRITE')
        if fields not in (['0'],['1']):
            self.close()
            raise ConnectionError('Invalid DDS Write result')
        return fields==['1']

    def close(self):
        with self._lock:
            if self.closed:return
            self.closed=True
            try:self._proc.stdin.close()
            except OSError:pass
            try:self._proc.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self._proc.kill()
                self._proc.wait(timeout=2)
            self._reader.join(timeout=.5)
            self._proc.stdout.close()

    def __enter__(self):return self
    def __exit__(self,*args):self.close()
