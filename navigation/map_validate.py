"""WSL Jazzy: start only a private map server and verify the grid via GetMap."""
from pathlib import Path
import os
import sys
import time
import subprocess
import signal
import math

import rclpy
from lifecycle_msgs.srv import ChangeState
from nav_msgs.srv import GetMap
import yaml


def main():
    path=Path(sys.argv[1]).resolve()
    cfg=yaml.safe_load(path.read_text())
    assert cfg["image"]=="map.pgm" and cfg["mode"]=="trinary"
    pgm=(path.parent/"map.pgm").read_bytes()
    magic,dims,maximum,raw=pgm.split(b"\n",3)
    w,h=map(int,dims.split())
    assert magic==b"P5" and maximum==b"255" and w*h==len(raw)
    profile=Path(os.environ["FASTDDS_DEFAULT_PROFILES_FILE"]).read_text()
    assert "<type>SHM</type>" in profile and "<useBuiltinTransports>false" in profile
    assert os.environ["ROS_DOMAIN_ID"]=="159"
    namespace="/rua_check_"+str(os.getpid())
    rclpy.init(args=[])
    node=rclpy.create_node("verify",namespace=namespace)
    proc=subprocess.Popen(["/opt/ros/jazzy/lib/nav2_map_server/map_server","--ros-args",
                            "-r","__ns:="+namespace,"-p","yaml_filename:="+str(path)],
                          stdout=subprocess.DEVNULL)
    def call(kind,name,req):
        service=node.create_client(kind,namespace+"/"+name)
        if not service.wait_for_service(timeout_sec=6):
            raise TimeoutError(name)
        result=service.call_async(req)
        rclpy.spin_until_future_complete(node,result,timeout_sec=6)
        if not result.done():
            raise TimeoutError(name)
        return result.result()
    try:
        for step in (1,3):
            req=ChangeState.Request()
            req.transition.id=step
            assert call(ChangeState,"map_server/change_state",req).success
        grid=call(GetMap,"map_server/map",GetMap.Request()).map
        assert (grid.info.width,grid.info.height)==(w,h)
        assert math.isclose(grid.info.resolution,cfg["resolution"],abs_tol=1e-6)
        assert [grid.info.origin.position.x,grid.info.origin.position.y]==cfg["origin"][:2]
        convert=bytes.maketrans(bytes([0,205,254]),bytes([100,255,0]))
        expected=b"".join(raw[i*w:(i+1)*w] for i in reversed(range(h))).translate(convert)
        assert grid.data.tobytes()==expected
        print("Verified",w*h,"cells",flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(4)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()


if __name__=="__main__":
    main()
