"""Read-only MID-360 point cloud in the sensor coordinate system."""
import base64
import time
import numpy as np

TOPIC = "rt/utlidar/cloud_livox_mid360"


# Same nominal inverted mount and level correction as client/lab_lidar.py.
# These ranges are display hints only. Nothing in the controller consumes them.
SELF_RADIUS_M = .35
FLOOR_OFFSET_M = 1.260


def _level_rotation():
    down = np.array([.016,-.004,-1.])
    down /= np.linalg.norm(down)
    i,j,k = np.cross(down,[0.,0.,-1.])
    skew = np.array([[0,-k,j],[k,0,-i],[-j,i,0]])
    return ((np.eye(3)+skew+skew@skew/(1-down[2])) @ np.diag([1,-1,-1])).astype(np.float32)


_LEVEL = _level_rotation()


def ranges_mm(xyz):
    """Nearest XY return in each 90 degree sector, relative to MID-360."""
    x,y,z = (np.asarray(xyz) @ _LEVEL.T).T
    radius = np.hypot(x,y)
    use = (np.isfinite(radius) & (radius>SELF_RADIUS_M)
           & (z > -FLOOR_OFFSET_M+.075) & (z < .75))
    along = np.abs(x)>=np.abs(y)
    result = {}
    for name,mask in (("front",along & (x>0)),("back",along & (x<0)),
                      ("left",~along & (y>0)),("right",~along & (y<0))):
        selected = radius[use & mask]
        result[name] = round(float(selected.min())*1000) if selected.size else None
    return result


def unpack(msg):
    offsets = {f.name: f.offset for f in msg.fields if f.datatype == 7 and f.count == 1}
    names = list("xyz")
    fmt = ">f4" if msg.is_bigendian else "<f4"
    dtype = np.dtype(dict(names=names, formats=[fmt]*3,
                          offsets=[offsets[k] for k in names], itemsize=msg.point_step))
    cloud = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=bytes(msg.data),
                       strides=(msg.row_step, msg.point_step))
    xyz = np.stack([cloud[k] for k in names], axis=-1).reshape(-1, 3)
    valid = np.isfinite(xyz).all(axis=1) & (xyz != 0).any(axis=1)
    return xyz[valid].astype("<f4", copy=False)


class Lidar:
    def __init__(self):
        self.reader = self.latest = None
        self.warned = False

    def start(self):
        try:
            from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_
            from unitree_sdk2py.core.channel import ChannelSubscriber
            self.reader = ChannelSubscriber(TOPIC, PointCloud2_)
            self.reader.Init(self.receive, 1)
        except Exception as exc:
            print("MID-360 unavailable:", exc, flush=True)

    def receive(self, msg):
        try:
            now = time.monotonic()
            t = msg.header.stamp
            raw = t.sec * 1000000000 + t.nanosec
            if self.latest and raw and raw == self.latest[1]["raw"]:
                return
            xyz = unpack(msg)
            if len(xyz):
                self.latest = (now, dict(raw=raw, frame_id=msg.header.frame_id,
                                         point_count=len(xyz), samples=msg.height*msg.width,
                                         ranges_mm=ranges_mm(xyz) if msg.header.frame_id=="livox_frame" else None),
                               xyz.tobytes())
        except Exception as exc:
            if not self.warned:
                print("MID-360 frame skipped:", exc, flush=True)
                self.warned = True

    def snapshot(self, full=False):
        row = self.latest
        if not row or time.monotonic() - row[0] >= .5:
            if full:
                raise ValueError("LIDAR_STALE")
            return None
        if full:
            return dict(row[1], xyz_f32le=base64.b64encode(row[2]).decode("ascii"))
        return row[1]

    def close(self):
        if self.reader:
            self.reader.Close()
