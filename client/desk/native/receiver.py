"""Process boundary for the virtual G1 receiver.

The parent can read state and RGB-D, choose a test fixture or stop the process.
There is no target, trajectory, Python evaluation or command endpoint here.
The sole upper-body input is the quarantined SDK2 participant in NativeLoop.
"""
import copy
from dataclasses import asdict, replace
import json
import math
import os
from pathlib import Path
import queue
import struct
import subprocess
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
if __name__ == '__main__':
    sys.path.insert(0, str(ROOT))

import numpy as np
from g1 import Request, SimG1, State
from vision import Frame, boxes

_MODES = ('常规运控', '走跑', '零力矩', '阻尼', '调试')
_FIXTURES = _MODES + ('busy', 'free', 'loss', 'empty', 'depth', 'slippery', 'disconnect','camera_on','camera_off')
_FRAME_BYTES = 640 * 480 * 7
_HEADER = struct.Struct('!II')
_MAX_META = 4 * 1024 * 1024


def _serialize(value):
    if isinstance(value, np.generic):
        return value.item()
    raise TypeError('invalid status data')


def _trace(loop):
    """Rejected non-finite DDS fields are diagnostic data, never valid JSON floats."""
    records = list(loop.trace)[-256:]
    for i,record in enumerate(records):
        if record.get('code') == 'INVALID':
            row = records[i] = dict(record)
            if not math.isfinite(row.get('weight',0.)):
                row['weight'] = None
            row['target'] = [v if math.isfinite(v) else None for v in row.get('target',())]
    return records


def _send(out, meta, frame=None):
    pixels = b''
    if frame is not None:
        if frame.rgb.shape != (480,640,3) or frame.z.shape != (480,640):
            raise ValueError('unexpected camera geometry')
        pixels = frame.rgb.astype('u1',copy=False).tobytes() + frame.z.astype('<f4',copy=False).tobytes()
        meta['frame'] = [frame.seq, frame.stamp, frame.k,frame.camera_ok]
        if frame.cloud is not None:
            pixels+=frame.cloud.astype('<f4',copy=False).tobytes()
    data = json.dumps(meta, ensure_ascii=False, allow_nan=False, default=_serialize,
                      separators=(',',':')).encode('utf-8')
    if len(data) > _MAX_META:
        raise ValueError('oversized metadata')
    out.write(_HEADER.pack(len(data),len(pixels)))
    out.write(data)
    if pixels:
        out.write(pixels)
    out.flush()


def _receive(pipe):
    def exact(size):
        data = pipe.read(size)
        if len(data) != size:
            raise EOFError
        return data
    n, length = _HEADER.unpack(exact(_HEADER.size))
    if not 0 < n <= _MAX_META or (length and not (_FRAME_BYTES<=length<=_FRAME_BYTES+1200000 and (length-_FRAME_BYTES)%12==0)):
        raise ValueError('invalid packet size')
    reply = json.loads(exact(n))
    frame = None
    if length:
        seq,stamp,intrinsics,camera = reply['frame']
        raw = exact(length)
        rgb = np.frombuffer(raw,'u1',640*480*3).reshape(480,640,3)
        depth = np.frombuffer(raw,'<f4',640*480,offset=640*480*3).reshape(480,640)
        cloud = np.frombuffer(raw,'<f4',offset=_FRAME_BYTES).reshape(-1,3)
        frame = Frame(rgb,depth,tuple(intrinsics),seq,stamp,True,cloud,camera)
    return reply,frame


class _Virtual:
    def __init__(self):
        self.device = SimG1()
        self.camera = None
        self.busy = ''
        self.client = 'receiver-test-owner'

    def fixture(self, name):
        d = self.device
        with d.lock:
            if name in ('empty','depth','slippery','loss','camera_off','camera_on'):
                ok = d.send(Request('fault',value=name)).ok
                if ok:
                    self.busy = ''
                return ok
            if name == 'free':
                if not self.busy:
                    return not d.owner
                ok = d.send(Request('release',self.client,self.busy)).ok
                if ok:
                    self.busy = ''
                return ok
            if name not in _MODES + ('busy',):
                return False
            lease = d.send(Request('acquire',self.client))
            if not lease.ok:
                return False
            key = lease.key
            try:
                if not d.send(Request('confirm',self.client,key)).ok:
                    return False
                if name == 'busy':
                    self.busy = key
                    d.expiry = float('inf')  # designated fixture owner until free/loss
                    return True
                return d.send(Request('mode',self.client,key,name)).ok
            finally:
                if not self.busy:
                    d.send(Request('release',self.client,key))

    def read(self,loop,want_frame):
        d = self.device
        if loop.error or not loop.ready.is_set():
            raise RuntimeError('SDK2 receiver offline')
        with d.lock:
            result = d.send(Request('state'))
            if not result.ok:
                raise RuntimeError('simulator offline')
            s = replace(result.state,ray_m=None)
            stats = {k:getattr(loop,k) for k in ('applied','denied','released','code','writes','received')}
            stats.update(stable=float(d.world.stable),height=float(s.elevation),
                         locked=bool(loop.locked),trace=_trace(loop))
            if want_frame:
                # Freeze mjData in the same critical section as q, tick and contact.
                # No GL calls or pipe I/O while holding the DDS receiver lock.
                d.seq += 1
                seq,stamp,depth_ok = d.seq,time.monotonic(),d.depth_ok
                world = d.world
                snap = copy.copy(world.d)
        f = None
        if want_frame:
            if self.camera is None or self.camera.m is not world.m:
                if self.camera:
                    self.camera.close()
                self.camera = copy.copy(world)
            self.camera.d = snap
            f = self.camera.capture(seq,d.camera_ok)
            f.stamp = stamp
            if not depth_ok:
                f.z.fill(0)
            # Independent validation only. Object selection never uses ray hits.
            found = boxes(f)
            if len(found) == 1:
                dist,geom = self.camera.ray(f,found[0])
                if geom >= 0:
                    s = replace(s,ray_m=dist)
        return {'state':asdict(s),'stats':stats},f

    def close(self):
        if self.camera:
            self.camera.close()
        self.device.close()


def _serve():
    # Keep binary replies separate from any diagnostic printed by a native library.
    inp = sys.stdin.buffer
    out = os.fdopen(os.dup(sys.stdout.fileno()),'wb')
    os.dup2(sys.stderr.fileno(),sys.stdout.fileno())
    from native.sdk_bridge import NativeLoop
    virtual = _Virtual()
    loop = None
    try:
        if not virtual.fixture('常规运控'):
            raise RuntimeError('initial mode unavailable')
        loop = NativeLoop(virtual.device).start()
        deadline = time.monotonic()+185
        while not loop.ready.wait(.05):
            if loop.error or time.monotonic() > deadline:
                raise RuntimeError('SDK2 initialization failed')
        _send(out,{'pid':int(loop.pid)})
        while True:
            line = inp.readline(128)
            if not line or line==b'close\n':
                break
            if line in (b'state\n',b'frame\n'):
                _send(out,*virtual.read(loop,line==b'frame\n'))
                continue
            if line.startswith(b'fixture ') and line.endswith(b'\n'):
                name = line[8:-1].decode('utf-8')
                if name=='disconnect':
                    _send(out,{'ok':True})
                    break
                _send(out,{'ok':name in _FIXTURES and virtual.fixture(name)})
                continue
            raise ValueError('unsupported pipe operation')
    except (BrokenPipeError,EOFError):
        pass
    except Exception as error:
        _send(out,{'error':type(error).__name__})
        raise
    finally:
        if loop:
            loop.stop()
            loop.join(6)
        virtual.close()
        out.close()


class Receiver:
    """One receiver process. Calls serialize; close can cancel a pending wait."""
    def __init__(self):
        self.pid = None
        self.process = None
        self._session = threading.Lock()
        self._write = threading.Lock()
        self._closed = threading.Event()
        self._packets = queue.Queue()

    def _drain(self,pipe):
        try:
            while True:
                self._packets.put(_receive(pipe))
        except (EOFError,ValueError,KeyError,OSError,TypeError):
            self._packets.put(None)
        finally:
            pipe.close()

    def _wait(self,seconds):
        try:
            packet = self._packets.get(timeout=seconds)
        except queue.Empty:
            self.close()
            raise TimeoutError('虚拟 G1 接收端响应超时。') from None
        if self._closed.is_set() or packet is None:
            raise ConnectionError('虚拟 G1 接收端已断开。')
        if 'error' in packet[0]:
            raise RuntimeError('虚拟 G1 接收端异常：'+packet[0]['error'])
        return packet

    def start(self):
        with self._session:
            with self._write:
                if self._closed.is_set():
                    raise ConnectionError('虚拟 G1 接收端已关闭。')
                if self.process is not None:
                    if self.process.poll() is not None:
                        raise ConnectionError('虚拟 G1 接收端已退出。')
                    return self
                exe=Path(sys.executable)
                if exe.name.lower()=='pythonw.exe':
                    exe=exe.with_name('python.exe')
                self.process=p=subprocess.Popen([str(exe),'-I','-B','-X','utf8',str(Path(__file__).resolve()),'--pipe'],
                    cwd=ROOT,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,
                    creationflags=getattr(subprocess,'CREATE_NO_WINDOW',0))
                threading.Thread(target=self._drain,args=(p.stdout,),daemon=True,name='G1 pipe').start()
            try:
                info,_=self._wait(200)
                self.pid=int(info['pid'])
                if self.pid<=1:
                    raise RuntimeError('invalid SDK2 receiver pid')
                return self
            except BaseException:
                self.close()
                raise

    def _call(self,line):
        with self._session:
            with self._write:
                p=self.process
                if self._closed.is_set() or not p or p.poll() is not None:
                    raise ConnectionError('虚拟 G1 接收端未连接。')
                p.stdin.write(line+b'\n')
                p.stdin.flush()
            return self._wait(18 if line==b'frame' else 8)

    def read(self,frame=False):
        info,image=self._call(b'frame' if frame else b'state')
        st={k:tuple(v) if isinstance(v,list) else v for k,v in info['state'].items()}
        return State(**st),image,info['stats']

    def fixture(self,name):
        if type(name)!=str or name not in _FIXTURES:
            return False
        info,_=self._call(b'fixture '+name.encode('utf-8'))
        if name=='disconnect':
            self.close()
        return bool(info['ok'])

    def close(self):
        with self._write:
            if self._closed.is_set():
                return
            self._closed.set()
            self._packets.put(None)
            p=self.process
            if p is None:
                return
            try:
                p.stdin.close()
            except OSError:
                pass
        try:
            p.wait(timeout=6 if self.pid else 1)
        except subprocess.TimeoutExpired:
            p.kill()
            p.wait(timeout=3)

    def __enter__(self):
        return self.start()

    def __exit__(self,*exc):
        self.close()


if __name__=='__main__' and sys.argv[1:]==['--pipe']:
    _serve()
