"""Single-owner Revo 2 driver. Input is authenticated and tied to a fresh frame."""
import os
import sys
import time
import secrets
import json
import queue
import threading
import subprocess
from collections import deque
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from sensor_msgs.msg import JointState
from wire import SIDES, PREFIX, KEY, ROOT, encode, decode, layout, positions, valid


class Hands(Node):
    def __init__(self, mode):
        super().__init__("rua_revo2")
        self.mode = mode
        self.seen = {}
        self.session = secrets.token_hex(16)
        self.key = secrets.token_bytes(32)
        os.umask(0o077)
        KEY.write_bytes(self.key)
        self.bus = self.create_publisher(String, PREFIX+"/feedback", 10)
        self.raw = self.create_publisher(String, PREFIX+"/state", 2)
        self.joints = {s:self.create_publisher(JointState, PREFIX+"/"+s+"/joint_states", 2) for s in SIDES}
        self.spec = {s:layout(s) for s in SIDES}
        self.create_subscription(String, PREFIX+"/request", self.request, 10)
        self.create_service(Trigger, PREFIX+"/get_state", self.snapshot)
        self.proc = None
        self.start_at = 0
        self.pending = None
        self.owner = None
        self.active = None
        self.stop_side = None
        self.locks = {}
        self.latest = {}
        self.frames = deque(maxlen=128)
        self.last = self.heartbeat = 0
        self.create_timer(0.01, self.tick)

    def snapshot(self, _, response):
        response.success = bool(self.latest and time.monotonic()-self.last < 1)
        response.message = json.dumps(self.latest if response.success else {"error":"no fresh frame"})
        return response

    def emit(self, event):
        event.update(session=self.session, mode=self.mode, locks=self.locks)
        self.bus.publish(String(data=encode(self.key,event)))

    def reject(self, side, message):
        self.emit(dict(side=side,error=message,reason="stale_command"))

    def request(self, msg):
        req = decode(self.key,msg.data)
        if not req or req.get("session")!=self.session:
            return
        now = time.monotonic()
        client, seq = req["client"], req["seq"]
        if seq <= self.seen.get(client,0):
            return
        self.seen[client] = seq
        cmd = req["cmd"]
        side = cmd.get("side")
        if cmd.get("stop_motion"):
            self.pending = None
            if self.active:
                self.stop_side = self.active
            else:
                self.emit(dict(side=side,error="已确认停止，当前无运动中的动作",reason="user_stop"))
            return
        fresh=(0 <= now-req["sent"] < 4 and cmd.get("stamp") in self.frames
               and 0 <= now-cmd["stamp"] < 3)
        if cmd.get("clear_lock") and side in SIDES:
            frame=self.latest.get("data",{}).get(side)
            if self.active:reason="动作进行中，暂不能解除锁停"
            elif not fresh or not frame or now-self.last>=1:reason="未收到该侧新鲜反馈，请检查连接"
            elif any(frame[3]):reason="该侧电机未静止或故障仍在，请核对现场"
            else:
                self.locks.pop(side,None)
                reason="已解除该侧锁停"
            self.emit(dict(side=side,cleared=side not in self.locks,message=reason))
            return
        if not fresh:
            if "axis" in cmd:self.reject(side,"过期指令已丢弃")
            return
        if self.owner==client:self.heartbeat=now
        if "axis" not in cmd:
            return
        if (self.mode=="read-only" or self.active or self.stop_side or side not in SIDES or
                side in self.locks or not valid(cmd,self.latest.get("data",{}).get(side))):
            self.reject(side,"手部只读、忙碌、锁停或目标无效")
            return
        self.owner, self.active, self.heartbeat = client, side, now
        self.pending = cmd

    def launch(self):
        self.session = secrets.token_hex(16)
        self.seen = {}
        self.frames.clear()
        self.latest = {}
        self.last = time.monotonic()
        self.lines = queue.Queue()
        self.proc = subprocess.Popen([sys.executable,"-Bu",str(ROOT/"worker.py"),self.mode],
                                     stdin=subprocess.PIPE,stdout=subprocess.PIPE,text=True)
        def read(stream, q):
            for line in stream:
                if line.startswith("RUA "):
                    q.put(json.loads(line[4:]))
            q.put(None)
        threading.Thread(target=read,args=(self.proc.stdout,self.lines),daemon=True).start()

    def tick(self):
        if not self.proc:
            if time.monotonic() >= self.start_at:self.launch()
            return
        if self.active and time.monotonic()-self.heartbeat>3.5 and not self.stop_side:
            self.pending = None
            self.stop_side = self.active
        try:
            while not self.lines.empty():
                event = self.lines.get_nowait()
                if event is None:
                    raise EOFError("SDK worker stopped")
                self.process(event)
            if time.monotonic()-self.last > (5 if self.latest else 15):
                raise TimeoutError("SDK feedback timeout")
        except (EOFError,OSError,TimeoutError) as exc:
            self.emit(dict(error=str(exc),reason="comm_error"))
            self.close_worker()
            self.start_at=time.monotonic()+2

    def process(self, event):
        if "data" not in event:
            side=event.get("side")
            if event.get("reason") in ("hardware_fault","stall") and side in SIDES:
                self.locks[side]=event["error"]
            if side==self.active or not side:
                self.active=self.pending=self.owner=self.stop_side=None
            self.emit(event)
            return
        self.last=time.monotonic()
        self.frames.append(event["stamp"])
        event.update(mode=self.mode,locks=self.locks)
        self.latest=event
        self.raw.publish(String(data=json.dumps(event)))
        for side,frame in event["data"].items():
            names,limits=self.spec[side]
            j=JointState()
            j.header.stamp=self.get_clock().now().to_msg()
            j.name=names
            j.position=positions(frame[0],limits)
            self.joints[side].publish(j)
        self.emit(dict(event))
        cmd={}
        if self.stop_side:
            cmd=dict(stop_motion=True,side=self.stop_side)
            self.stop_side=None
        elif self.pending:
            req,self.pending=self.pending,None
            if (time.monotonic()-req["stamp"]>=3 or self.active in self.locks or
                    not valid(req,event["data"].get(self.active))):
                self.reject(self.active,"设备状态改变，未下发")
                self.active=self.owner=None
            else:
                cmd=req
        cmd["stamp"]=event["stamp"]
        self.proc.stdin.write(json.dumps(cmd)+"\n")
        self.proc.stdin.flush()

    def close_worker(self):
        self.pending=self.active=self.owner=self.stop_side=None
        self.latest={}
        self.frames.clear()
        if self.proc:
            try:
                self.proc.stdin.close()
            except OSError:
                pass
            self.proc.wait(timeout=5)
            self.proc=None


if __name__=="__main__":
    mode=sys.argv[1]
    assert mode in ("mock","read-only","control")
    rclpy.init()
    node=Hands(mode)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.close_worker()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
