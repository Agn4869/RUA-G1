"""Convert an existing Lab.view() response in memory. Never opens a camera."""

import base64
import math
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class FrameBundle:
    frame_id: str
    optical_frame: str
    rgb_stamp: float
    depth_stamp: float
    bgr: np.ndarray
    depth_m: np.ndarray
    k: np.ndarray
    valid: np.ndarray
    pose_id: str

    @classmethod
    def decode(cls, row, session, optical_frame, pose_id):
        import cv2

        if not session or not pose_id or not optical_frame:
            raise ValueError("missing source or pose")
        if (
            row.get("registered") is False
            or row.get("clock") != "global"
            or row.get("rectification") not in ("native", "opencv_brown")
        ):
            raise ValueError("unverified registration, clock or distortion")
        if row["rectification"] == "native" and any(row["coeffs"]):
            raise ValueError("distorted")
        a, b = float(row["stamp"]), float(row["depth_stamp"])
        if not all(math.isfinite(t) and t > 0 for t in (a, b)) or abs(a - b) > 0.033:
            raise ValueError("unsynchronized")
        k = np.array(row["K"], dtype=float)
        if (
            k.shape != (3, 3)
            or not np.isfinite(k).all()
            or min(k[0, 0], k[1, 1]) <= 0
            or not np.allclose(k[2], [0, 0, 1])
            or k[0, 1]
            or k[1, 0]
        ):
            raise ValueError("bad K")
        rgb = cv2.imdecode(
            np.frombuffer(base64.b64decode(row["rgb_jpeg"], validate=True), np.uint8),
            cv2.IMREAD_COLOR,
        )
        if rgb is None or list(rgb.shape[:2]) != row["shape"]:
            raise ValueError("unregistered grids")
        h, w = rgb.shape[:2]
        if not (0 <= k[0, 2] < w and 0 <= k[1, 2] < h):
            raise ValueError("bad principal point")
        depth = np.frombuffer(base64.b64decode(row["depth_f32le_m"], validate=True), "<f4").reshape(
            h, w
        )
        valid = np.isfinite(depth) & (depth > 0)
        for arr in (rgb, k, valid):
            arr.setflags(write=False)
        return cls(
            f"{session}:{row['raw']}:{row['depth_raw']}:{a}",
            optical_frame,
            a,
            b,
            rgb,
            depth,
            k,
            valid,
            pose_id,
        )

    def messages(self, *, monotonic_to_ros_ns):
        # g1_measured maps global time to source-host monotonic. Mapping is external.
        from sensor_msgs.msg import CameraInfo, Image

        if type(monotonic_to_ros_ns) is not int:
            raise ValueError("clock calibration required")
        h, w = self.depth_m.shape
        out = {}
        for name, array, stamp, fmt in (
            ("color", self.bgr, self.rgb_stamp, "bgr8"),
            ("aligned_depth_to_color", self.depth_m, self.depth_stamp, "32FC1"),
        ):
            ns = round(stamp * 1e9) + monotonic_to_ros_ns
            if not 0 < ns < 2**31 * 10**9:
                raise ValueError("invalid ROS time")
            image = Image(
                height=h,
                width=w,
                encoding=fmt,
                is_bigendian=0,
                step=array.strides[0],
                data=array.tobytes(),
            )
            image.header.frame_id = self.optical_frame
            image.header.stamp.sec, image.header.stamp.nanosec = divmod(ns, 10**9)
            info = CameraInfo(
                header=image.header,
                height=h,
                width=w,
                distortion_model="plumb_bob",
                d=[0.0] * 5,
                k=self.k.ravel().tolist(),
                r=np.eye(3).ravel().tolist(),
                p=np.column_stack([self.k, np.zeros(3)]).ravel().tolist(),
            )
            out[f"/camera/{name}/image_raw"] = image
            out[f"/camera/{name}/camera_info"] = info
        return out
