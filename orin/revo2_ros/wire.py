"""ROS 2 wire format shared by the resident node and the SSH console."""
import hashlib
import hmac
import json
from pathlib import Path
import xml.etree.ElementTree as ET

SIDES = ("left", "right")
AXES = ("thumb_proximal", "thumb_metacarpal", "index_proximal",
        "middle_proximal", "ring_proximal", "pinky_proximal")
ROOT = Path(__file__).resolve().parent
PREFIX = "/rua/revo2"
KEY = Path("/tmp/rua-revo2.key")


def encode(key, obj):
    body = json.dumps(obj, allow_nan=False, separators=(",", ":"))
    return hmac.new(key, body.encode(), hashlib.sha256).hexdigest() + ":" + body


def decode(key, data):
    if len(data) > 16384:
        return None
    mac, _, body = data.partition(":")
    expected = hmac.new(key, body.encode(), hashlib.sha256).hexdigest()
    if not mac.isascii() or not hmac.compare_digest(expected, mac):
        return None
    return json.loads(body)


def layout(side):
    urdf = ROOT / f"revo2_{side}.urdf"
    if not urdf.exists():
        urdf = ROOT.parents[1] / "assets" / "office" / "deps" / "brain" / "revo2_system" / "urdf" / f"revo2_{side}.urdf"
    robot = ET.parse(urdf)
    names = [f"{side}_{axis}_joint" for axis in AXES]
    limits = [robot.find(f"joint[@name='{name}']/limit") for name in names]
    return names, [(float(l.get("lower")), float(l.get("upper"))) for l in limits]


def positions(raw, limits):
    if len(raw) != 6 or not all(0 <= x <= 1000 for x in raw):
        raise ValueError("invalid SDK position")
    return [lo + (hi-lo)*x/1000 for x,(lo,hi) in zip(raw, limits)]


def valid(cmd, frame):
    axis, value = cmd.get("axis"), cmd.get("value")
    if (type(axis) is not int or axis not in range(-1,6) or
            type(value) is not int or not 0 <= value <= 1000 or not frame):
        return False
    if any(type(cmd.get(k,False)) is not bool for k in ("cycle","pre_grasp")):
        return False
    if cmd.get("cycle") and (axis!=2 or frame[0][2]>150 or abs(value-frame[0][2]-80)>4):return False
    if cmd.get("pre_grasp") and (axis != -1 or value != 0):
        return False
    return True
