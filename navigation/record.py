"""Opt-in Linux recording only. No drivers, no launch, no playback."""

import argparse
import os
import shutil
import signal
import subprocess
import time
from pathlib import Path

from .diagnostics import TOPICS

ROOT = Path(__file__).resolve().parents[1] / "private" / "navigation"


def record(directory, topics, seconds, mib, *, authorized=False):
    if not authorized or os.name != "posix" or not os.getenv("ROS_DISTRO"):
        raise PermissionError("manual approval and Linux ROS required")
    if (
        not topics
        or not set(topics) <= TOPICS.keys()
        or not 1 <= seconds <= 600
        or not 64 <= mib <= 4096
    ):
        raise ValueError("invalid topics or limits")
    path = Path(directory)
    if (
        not path.is_absolute()
        or not path.resolve().is_relative_to(ROOT)
        or path.resolve() == ROOT
        or path.exists()
        or path.is_symlink()
    ):
        raise ValueError("choose a new absolute directory below private/navigation")
    path.parent.mkdir(parents=True, exist_ok=True)
    limit = mib * 1024**2
    reserve = 2 * 1024**3
    if shutil.disk_usage(path.parent).free < limit + reserve:
        raise OSError("insufficient free space")
    for topic in topics:
        actual = subprocess.check_output(["ros2", "topic", "type", topic], text=True, timeout=8)
        if actual.strip() != TOPICS[topic]:
            raise ValueError("unverified type: " + topic)
    # HoloAgent scripts/recording/record_all_sensors_forslam.sh, narrowed whitelist.
    command = [
        "ros2",
        "bag",
        "record",
        "--storage",
        "mcap",
        "--max-cache-size",
        "0",
        "-o",
        str(path),
        *topics,
    ]
    proc = subprocess.Popen(command, start_new_session=True)
    until = time.monotonic() + seconds
    try:
        while proc.poll() is None and time.monotonic() < until:
            if (
                shutil.disk_usage(path.parent).free < reserve
                or sum(f.stat().st_size for f in path.glob("*") if f.is_file()) >= limit
            ):
                break
            time.sleep(0.1)
    finally:
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
                raise RuntimeError("recording incomplete")
    if proc.returncode or not (path / "metadata.yaml").exists():
        raise RuntimeError("check incomplete bag")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--authorize-record", action="store_true")
    p.add_argument("--seconds", type=int, required=True)
    p.add_argument("--mib", type=int, required=True)
    p.add_argument("path")
    p.add_argument("topics", nargs="+", choices=list(TOPICS))
    a = p.parse_args()
    record(a.path, a.topics, a.seconds, a.mib, authorized=a.authorize_record)
