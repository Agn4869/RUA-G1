"""SSH stdin/stdout to ROS 2. No serial device access."""
import sys
import os
import json
import time
import secrets
import threading
import queue
import fcntl
import rclpy
from std_msgs.msg import String
from wire import PREFIX, KEY, encode, decode

def main():
    lock=open("/tmp/revo2-console.lock","a")
    try:fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
    except BlockingIOError:
        print('RUA '+json.dumps(dict(error="另一个工作台正在使用灵巧手")),flush=True)
        return
    key=KEY.read_bytes()
    client=secrets.token_hex(12)
    rclpy.init()
    node=rclpy.create_node("rua_revo2_console")
    pub=node.create_publisher(String,PREFIX+"/request",10)
    lines=queue.Queue()
    def read():
        for line in sys.stdin:
            lines.put(line.strip())
        lines.put("STOP")
    threading.Thread(target=read,daemon=True).start()
    session=None
    last=time.monotonic()
    moving=None
    seq=0
    deadline=0
    def feedback(msg):
        nonlocal last,session,moving
        data=decode(key,msg.data)
        if not data:return
        if session and session!=data["session"]:
            moving=None
        session=data["session"]
        if data.get("side")==moving and ("error" in data or data.get("done")):
            moving=None
        if "data" in data:last=time.monotonic()
        print("RUA "+json.dumps(data),flush=True)
    node.create_subscription(String,PREFIX+"/feedback",feedback,10)
    def send(cmd):
        nonlocal seq
        seq+=1
        packet=dict(session=session,client=client,seq=seq,sent=time.monotonic(),cmd=cmd)
        pub.publish(String(data=encode(key,packet)))
    try:
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=0.01)
            if moving and time.monotonic()>deadline:raise TimeoutError("手部回执超时")
            if time.monotonic()-last>6:raise TimeoutError("ROS 2 节点无反馈")
            while not lines.empty():
                line=lines.get_nowait()
                if line=="STOP":return
                cmd=json.loads(line)
                if not session:continue
                if "axis" in cmd:
                    moving=cmd["side"]
                    deadline=time.monotonic()+20
                send(cmd)
    finally:
        if moving and rclpy.ok():
            send(dict(stop_motion=True,side=moving))
            time.sleep(0.08)
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=="__main__":main()
