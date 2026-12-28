"""Independent G1 sensor readers. Unknown status remains unknown."""

import math
import threading
import time
import warnings
import numpy as np
from tongyuan_g1_site import require


def tactile_sample(pressure, stamp):
    """Reserved for brainco_hand_service. Per hand, thumb through pinky."""
    values = list(pressure)
    require(len(values) == 5 and all(math.isfinite(v) and 0 <= v <= 1 for v in values)
            and math.isfinite(stamp) and stamp > 0, "HAND_TACTILE")
    return dict(tactile=values, tactile_stamp=stamp)


def arrival():
    return time.monotonic_ns() / 1e9


def monotonic_from_wall(epoch):
    now = arrival()
    age = time.time() - epoch
    require(0 <= age < 0.120, "WALL_CLOCK_AGE")
    return now - age


def camera_clock(frame, rs, received):
    if frame.get_frame_timestamp_domain() == rs.timestamp_domain.global_time:
        try:
            return monotonic_from_wall(frame.get_timestamp() / 1000), "global"
        except ValueError:
            pass
    warnings.warn("D435i: no usable global clock; using local arrival time", RuntimeWarning)
    return received, "arrival"


def rectify(rgb, depth, intr, rs):
    K = np.array([[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1.0]], float)
    if not any(intr.coeffs):
        return rgb, depth, K, "native"
    warnings.warn("D435i: nonzero distortion, checking correction model", RuntimeWarning)
    if intr.model in (rs.distortion.brown_conrady, rs.distortion.modified_brown_conrady):
        import cv2

        x, y = cv2.initUndistortRectifyMap(
            K, np.asarray(intr.coeffs, float), None, K, (intr.width, intr.height), cv2.CV_32FC1
        )
        return (
            cv2.remap(rgb, x, y, cv2.INTER_LINEAR),
            cv2.remap(depth, x, y, cv2.INTER_NEAREST),
            K,
            (
                "opencv_brown"
                if intr.model == rs.distortion.brown_conrady
                else "approx_modified_brown"
            ),
        )
    warnings.warn(
        "Uncorrected distortion: display only, no calibrated 3D inference", RuntimeWarning
    )
    return rgb, depth, K, "uncorrected"


def joint_sample(msg, names):
    raw = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
    require(
        raw > 0 and len(set(msg.name)) == len(msg.name) == len(msg.position) == len(msg.velocity),
        "JOINT_STATE",
    )
    require(len(set(names.values())) == len(names) == 6, "DRIVE_MAP")
    axes = {}
    for key, name in names.items():
        i = msg.name.index(name)
        axes[key] = dict(q=msg.position[i], dq=msg.velocity[i])
    return raw, monotonic_from_wall(raw / 1e9), axes


class Sensors:
    def __init__(self, cfg):
        from unitree_sdk2py.utils.crc import CRC

        self.crc = CRC()
        self.cfg = cfg
        self.opts = cfg["sensors"]
        self.domain = self.opts.get("domain", 0)
        self.interface = self.opts.get("interface") or "eth0"
        self.stop = threading.Event()
        self.workers = []

    def health(self, msg):
        stamp = arrival()
        motors = msg.motor_state[:29]
        return dict(
            stamp=stamp,
            crc_ok=self.crc.Crc(msg) == msg.crc,
            standing=None,
            estop=None,
            fsm_id=None,
            faults=[m.motorstate for m in motors],
            temperature_c=[max(m.temperature) for m in motors],
        )

    def start_streams(self, fingers, image, fail):
        def launch(fn):
            def wrapped():
                try:
                    fn()
                except Exception as exc:
                    if not self.stop.is_set():
                        fail(fn.__name__ + ": " + str(exc))

            t = threading.Thread(target=wrapped, daemon=True)
            self.workers.append(t)
            t.start()

        if self.cfg.get("end_effector") == "brainco_revo2":
            launch(lambda: self.hands(fingers))
        if self.cfg.get("cameras", {}).get("head"):
            if self.cfg["cameras"]["head"].get("source") == "unitree_videohub":
                from functools import partial
                from g1_split import retry, rgb_stream, depth_stream
                launch(lambda: retry(self.stop, rgb_stream, image))
                def depth(stop, callback):
                    depth_stream(stop, callback, self.cfg)
                launch(lambda: retry(self.stop, depth, image))
            else:
                launch(lambda: self.frames(image))

    def hands(self, fingers):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from rclpy.signals import SignalHandlerOptions

        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node(
            "rua_g1_feedback", enable_rosout=False, start_parameter_services=False
        )
        try:
            configured = [
                (side, cfg) for side, cfg in self.opts["hands"].items() if cfg.get("topic")
            ]
            if len(configured) == 2 and configured[0][1]["topic"] == configured[1][1]["topic"]:
                require(
                    set(configured[0][1]["names"].values()).isdisjoint(
                        configured[1][1]["names"].values()
                    ),
                    "AMBIGUOUS_HAND_FEEDBACK",
                )
            for side, cfg in self.opts["hands"].items():
                if not cfg.get("topic") or not all(cfg["names"].values()):
                    warnings.warn("Unconfigured hand feedback: " + side)
                    continue

                def receive(msg, key=side, names=cfg["names"]):
                    try:
                        sample = joint_sample(msg, names)
                    except (ValueError, KeyError) as exc:
                        warnings.warn(str(exc))
                        return
                    fingers(key, *sample)

                node.create_subscription(JointState, cfg["topic"], receive, qos_profile_sensor_data)
            while not self.stop.is_set():
                rclpy.spin_once(node, timeout_sec=0.05)
        finally:
            node.destroy_node()
            rclpy.shutdown()

    def frames(self, image):
        import pyrealsense2 as rs

        cfg = self.cfg["cameras"]["head"]
        pipe, options = rs.pipeline(), rs.config()
        if cfg.get("serial"):
            options.enable_device(str(cfg["serial"]))
        options.enable_stream(rs.stream.color, *(cfg.get("size") or [640, 480]), rs.format.rgb8, 30)
        options.enable_stream(
            rs.stream.depth, *self.opts.get("depth_size", [848, 480]), rs.format.z16, 30
        )
        align = rs.align(rs.stream.color)
        profile = pipe.start(options)
        try:
            device = profile.get_device()
            serial = device.get_info(rs.camera_info.serial_number)
            scale = device.first_depth_sensor().get_depth_scale()
            require(math.isfinite(scale) and scale > 0, "DEPTH_SCALE")
            previous = (0, 0)
            while not self.stop.is_set():
                raw = pipe.wait_for_frames(1500)
                received = arrival()
                frames = align.process(raw)
                c, d = frames.get_color_frame(), frames.get_depth_frame()
                if not c or not d:
                    continue
                pair = c.get_frame_number(), d.get_frame_number()
                if any(x <= y for x, y in zip(pair, previous)):
                    continue
                previous = pair
                stamp, source = camera_clock(c, rs, received)
                ds, dsource = camera_clock(d, rs, received)
                if source != dsource:
                    stamp = ds = received
                    source = "arrival"
                intr = c.profile.as_video_stream_profile().intrinsics
                rgb, depth, K, method = rectify(
                    np.asanyarray(c.get_data()).copy(),
                    np.asanyarray(d.get_data()).astype(np.float32) * scale,
                    intr,
                    rs,
                )
                image(
                    "head",
                    raw=pair[0],
                    stamp=stamp,
                    serial=serial,
                    clock=source,
                    depth_stamp=ds,
                    depth_raw=pair[1],
                    K=K.tolist(),
                    rectification=method,
                    coeffs=list(intr.coeffs),
                    rgb=rgb,
                    depth=depth,
                )
        finally:
            pipe.stop()

    def close(self):
        self.stop.set()
        for t in self.workers:
            if t is not threading.current_thread():
                t.join(1.6)
