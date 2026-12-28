"""Offline ROS 2 bag inspection. No ROS node, publisher or device connection."""

import argparse
import json
import math
from collections import Counter

TOPICS = {
    "/livox/lidar": "livox_ros_driver2/msg/CustomMsg",
    "/livox/imu": "sensor_msgs/msg/Imu",
    "/lf/odommodestate": "unitree_go/msg/SportModeState",
    "/robot_odom": "nav_msgs/msg/Odometry",
    "/robot_imu": "sensor_msgs/msg/Imu",
    "/tf": "tf2_msgs/msg/TFMessage",
    "/tf_static": "tf2_msgs/msg/TFMessage",
}
for channel in ("color", "aligned_depth_to_color"):
    for suffix, kind in (("image_raw", "Image"), ("camera_info", "CameraInfo")):
        TOPICS[f"/camera/{channel}/{suffix}"] = f"sensor_msgs/msg/{kind}"


class Stream:
    def __init__(self):
        self.counts = Counter()
        self.frames = set()
        self.children = set()
        self.first = self.last = None
        self.max_gap = 0
        self.offset_range = None
        self.noise = None
        self.lag = None
        self.profile = None
        self.last_timebase = None
        self.current_stamp = None

    def add(self, msg, recorded_ns, shared_clock=False, stationary=False):
        c = self.counts
        c["samples"] += 1
        header = getattr(msg, "header", None)
        if header and header.frame_id:
            self.frames.add(header.frame_id)
        else:
            c["missing_frame"] += 1
        if hasattr(msg, "child_frame_id"):
            if msg.child_frame_id:
                self.children.add(msg.child_frame_id)
            else:
                c["missing_child_frame"] += 1
        stamp = getattr(header or msg, "stamp", None)
        ns = stamp.sec * 10**9 + stamp.nanosec if stamp else 0
        self.current_stamp = None
        if ns <= 0 or not 0 <= stamp.nanosec < 10**9:
            c["bad_stamp"] += 1
        else:
            self.current_stamp = ns
            if self.last is None:
                self.first = ns
            elif ns <= self.last:
                c["duplicate" if ns == self.last else "out_of_order"] += 1
            else:
                self.max_gap = max(self.max_gap, ns - self.last)
            self.last = ns
            if shared_clock:
                lag = (recorded_ns - ns) / 1e6
                self.lag = lag if self.lag is None else max(lag, self.lag)
        if hasattr(msg, "width") and hasattr(msg, "height"):
            self.profile = {
                "width": msg.width,
                "height": msg.height,
                "encoding": getattr(msg, "encoding", None),
            }
            if hasattr(msg, "k"):
                self.profile.update(k=list(msg.k), distortion_model=msg.distortion_model)
            if getattr(msg, "encoding", "") in ("32FC1", "16UC1"):
                import numpy as np

                dtype = np.dtype(
                    (">" if msg.is_bigendian else "<") + ("f4" if msg.encoding == "32FC1" else "u2")
                )
                if msg.step < msg.width * dtype.itemsize or len(msg.data) != msg.height * msg.step:
                    c["bad_image"] += 1
                else:
                    grid = np.ndarray(
                        (msg.height, msg.width),
                        dtype=dtype,
                        buffer=bytes(msg.data),
                        strides=(msg.step, dtype.itemsize),
                    )
                    c["depth_pixels"] += grid.size
                    c["valid_depth"] += int(np.count_nonzero(np.isfinite(grid) & (grid > 0)))
        if hasattr(msg, "points"):
            self.last_timebase = msg.timebase
            c["points"] += len(msg.points)
            if len(msg.points) != msg.point_num or not msg.points or not msg.timebase:
                c["bad_cloud"] += 1
            for p in msg.points:
                t = p.offset_time
                self.offset_range = (
                    [t, t]
                    if self.offset_range is None
                    else [min(t, self.offset_range[0]), max(t, self.offset_range[1])]
                )
                xyz = (p.x, p.y, p.z)
                if all(map(math.isfinite, xyz)) and any(xyz):
                    c["valid_xyz"] += 1
        if stationary and hasattr(msg, "linear_acceleration"):
            data = [
                getattr(v, k)
                for v in (msg.angular_velocity, msg.linear_acceleration)
                for k in "xyz"
            ]
            if all(map(math.isfinite, data)):
                if self.noise is None:
                    self.noise = [[0.0, 0.0] for _ in data]
                c["imu_samples"] += 1
                for col, x in zip(self.noise, data):
                    delta = x - col[0]
                    col[0] += delta / c["imu_samples"]
                    col[1] += delta * (x - col[0])
            else:
                c["invalid_imu"] += 1

    def report(self):
        c = self.counts
        usable = (
            self.last
            and self.last > self.first
            and not (c["bad_stamp"] or c["out_of_order"] or c["duplicate"])
        )
        return {
            "profile": self.profile,
            "last_timebase": self.last_timebase,
            "valid_depth_ratio": c["valid_depth"] / c["depth_pixels"]
            if c["depth_pixels"]
            else None,
            "counts": dict(c),
            "frame_id": sorted(self.frames),
            "child_frame_id": sorted(self.children),
            "first_ns": self.first,
            "last_ns": self.last,
            "max_gap_ms": self.max_gap / 1e6,
            "hz": (c["samples"] - 1) * 1e9 / (self.last - self.first) if usable else None,
            "max_record_lag_ms": self.lag,
            "dropped_frames": None,
            "offset_time_ns": self.offset_range,
            "valid_xyz_ratio": c["valid_xyz"] / c["points"] if c["points"] else None,
            "stationary_std_gyro_accel": [
                math.sqrt(max(0, v[1]) / (c["imu_samples"] - 1)) for v in self.noise
            ]
            if self.noise and c["imu_samples"] > 1
            else None,
        }


def inspect(path, source, shared_clock=False, stationary=False):
    import rosbag2_py as bag
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    reader = bag.SequentialReader()
    reader.open(bag.StorageOptions(uri=str(path), storage_id="mcap"), bag.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    streams, classes, errors = {}, {}, {}
    recent = {}
    edges = {}
    max_skew = None
    for name, expected in TOPICS.items():
        if types.get(name) != expected:
            errors[name] = "wrong_type" if name in types else "missing"
            continue
        try:
            classes[name] = get_message(expected)
        except (ImportError, AttributeError):
            errors[name] = "missing_message_package"
            continue
        streams[name] = Stream()
    if streams:
        reader.set_filter(bag.StorageFilter(topics=list(streams)))
        while reader.has_next():
            name, data, recorded = reader.read_next()
            if name not in streams:
                continue
            msg = deserialize_message(data, classes[name])
            if hasattr(msg, "transforms"):
                for transform in msg.transforms:
                    key = (name, transform.header.frame_id, transform.child_frame_id)
                    if key not in edges:
                        edges[key] = Stream()
                    edges[key].add(transform, recorded, shared_clock)
                streams[name].counts["samples"] += 1
            else:
                streams[name].add(msg, recorded, shared_clock, stationary)
            if name.endswith("/image_raw") and streams[name].current_stamp:
                recent[name] = streams[name].current_stamp
                if len(recent) == 2:
                    skew = (max(recent.values()) - min(recent.values())) / 1e6
                    max_skew = max(max_skew or 0, skew)
                    recent.clear()
    for name, stream in streams.items():
        if not stream.counts["samples"]:
            errors[name] = "empty"
    return {
        "source": source,
        "mode": "offline",
        "max_arrival_pair_skew_ms": max_skew,
        "enable_wheel_odom": False,
        "topics": {
            k: dict(
                type=types.get(k),
                error=errors.get(k),
                **(streams[k].report() if k in streams else {}),
            )
            for k in TOPICS
        },
        "transforms": [dict(topic=k[0], **stream.report()) for k, stream in edges.items()],
        "excluded_count": len(types.keys() - TOPICS.keys()),
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("bag")
    parser.add_argument(
        "--source", required=True, choices=["mock", "simulation", "public", "field"]
    )
    parser.add_argument("--shared-clock", action="store_true")
    parser.add_argument("--stationary", action="store_true")
    args = parser.parse_args()
    print(
        json.dumps(
            inspect(args.bag, args.source, args.shared_clock, args.stationary),
            indent=2,
            allow_nan=False,
        )
    )
