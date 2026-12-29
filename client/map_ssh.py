"""Fixed, opt-in SSH reader. No robot credentials or motion clients."""
import shlex

# Runs only in the existing G1 image. EOF on the SSH pipe ends the reader.
READER = """
import json, select, sys, time
from collections import deque
from dataclasses import dataclass
sys.path.insert(0,"orin")
import g1_lidar
from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.idl.geometry_msgs.msg.dds_ import Quaternion_, Vector3_
from unitree_sdk2py.idl.std_msgs.msg.dds_ import Header_
from cyclonedds import idl
from cyclonedds.idl import types, annotations as annotate

@dataclass
@annotate.final
@annotate.autoid("sequential")
class Imu_(idl.IdlStruct, typename="sensor_msgs.msg.dds_.Imu_"):
    header: Header_
    orientation: Quaternion_
    orientation_covariance: types.array[types.float64,9]
    angular_velocity: Vector3_
    angular_velocity_covariance: types.array[types.float64,9]
    linear_acceleration: Vector3_
    linear_acceleration_covariance: types.array[types.float64,9]

ChannelFactoryInitialize(0,"eth0")
"""

# Native PointCloud2 samples, including the original float offsets and ring.
# Preserve IMU timestamps and measurements. No reconstruction from XYZ.
STREAM = READER + """
import base64, zlib, numpy as np
from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_
lidar=ChannelSubscriber(g1_lidar.TOPIC,PointCloud2_)
imu=ChannelSubscriber("rt/utlidar/imu_livox_mid360",Imu_)
acc=deque(maxlen=1200)
clouds=deque(maxlen=25)

def stamp(m):
    t=m.header.stamp
    return t.sec*1000000000+t.nanosec

def note(m):
    a=m.linear_acceleration
    w=m.angular_velocity
    acc.append([stamp(m),a.x,a.y,a.z,w.x,w.y,w.z])

imu.Init(note,32)
lidar.Init(clouds.append,4)
try:
    while not select.select([sys.stdin],[],[],.01)[0]:
        if not clouds or not acc:
            continue
        m=clouds.popleft()
        fields=[(f.name,f.offset,f.datatype,f.count) for f in m.fields]
        if (m.header.frame_id!="livox_frame" or m.point_step!=22 or m.is_bigendian
            or m.height!=1 or m.width>40000 or fields!=[
            ("x",0,7,1),("y",4,7,1),("z",8,7,1),("intensity",12,7,1),
            ("ring",16,4,1),("time",18,7,1)]):
            raise ValueError("unexpected MID-360 layout")
        raw=bytes(m.data)
        xyz=np.ndarray((m.width,3),dtype="<f4",buffer=raw,strides=(22,4))
        valid=np.isfinite(xyz).all(1) & (xyz!=0).any(1)
        buf=np.frombuffer(raw,dtype="V22",count=m.width)[valid].tobytes()
        rows=[acc.popleft() for _ in range(len(acc))]
        print("SCAN "+json.dumps([stamp(m),rows,base64.b64encode(zlib.compress(buf,1)).decode()]),flush=True)
finally:
    lidar.Close()
    imu.Close()
"""


def stream_arguments():
    command = ('docker run --rm -i --pull never --network=host --read-only '
               '--tmpfs /tmp:rw,nosuid,nodev --cap-drop=ALL --security-opt=no-new-privileges '
               '--user "$(id -u):$(id -g)" -e OPENBLAS_NUM_THREADS=1 '
               '--entrypoint /opt/rua/.venv-orin/bin/python rua-g1:lab -B -c ' + shlex.quote(STREAM))
    return ["-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
            "-o", "ClearAllForwardings=yes", "-o", "ConnectTimeout=5",
            "-o", "ServerAliveInterval=4", "-o", "ServerAliveCountMax=2", "G1", command]


def wsl_arguments():
    from pathlib import Path
    path = Path(__file__).with_name("map_lio.py").resolve()
    script = "/mnt/"+path.drive[0].lower()+path.as_posix()[2:]
    return ["-d","Ubuntu-24.04","--exec","bash","-c",
            "set -eo pipefail; export ROOT=/var/tmp/rua-fast-6bdaeef D=/mnt/d/RUA-G1-offline-6bdaeef; "
            "cd /var/tmp/rua-fast-6bdaeef; source /opt/ros/jazzy/setup.bash; source ./env; "
            "ulimit -c 0; exec 9>replay.lock; flock -n 9; exec python3 -B "+shlex.quote(script)]
