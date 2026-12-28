"""Read one local, pre-aligned PointCloud2 JSON snapshot. No DDS or device access."""
import base64
import json
import math
import os
from pathlib import Path
import stat
import time
from dataclasses import dataclass

import numpy as np

FRAME_ID = "rua_lidar_flu"
MAX_BYTES = 16 * 1024 * 1024
MAX_POINTS = 500_000
_FIELD_BYTES = (0, 1, 1, 2, 2, 4, 4, 4, 8)


class CloudError(ValueError):
    """A user-facing error. Never includes file paths or payloads."""


@dataclass(frozen=True)
class Cloud:
    xyz: np.ndarray
    frame_id: str
    stamp_s: float
    dropped: int
    synthetic: bool = False

    @property
    def source(self):
        return "合成测试 · PointCloud2" if self.synthetic else "本机文件 · PointCloud2"

    @property
    def age_s(self):
        return time.time() - self.stamp_s

    def fresh(self, max_age_s=2.0):
        return math.isfinite(max_age_s) and 0 <= self.age_s <= max_age_s


def _local_json(path):
    # Reject UNC and device names before even attempting a stat. Reject Windows
    # mapped drives, reparse points (including junctions), and alternate streams.
    name = os.fspath(path)
    if not isinstance(name, str) or name.startswith(("\\", "//")) or "://" in name:
        raise CloudError("只接受本地磁盘上的 JSON 文件")
    p = Path(name)
    if p.suffix.lower() != ".json" or ".." in p.parts:
        raise CloudError("请选择本地点云 JSON 文件")
    p = p.absolute()
    if os.name == "nt":
        import ctypes
        if (len(p.drive) != 2 or p.drive[1] != ":" or ":" in str(p)[2:]
                or ctypes.windll.kernel32.GetDriveTypeW(p.anchor) not in (2, 3, 6)):
            raise CloudError("不支持网络盘或设备路径")
    for node in (*reversed(p.parents), p):
        info = node.lstat()
        if stat.S_ISLNK(info.st_mode) or getattr(info, "st_file_attributes", 0) & 0x400:
            raise CloudError("请选择本地普通文件，不能使用链接或重解析点")
    if not stat.S_ISREG(info.st_mode) or not 0 < info.st_size <= MAX_BYTES:
        raise CloudError("点云文件为空、过大或类型不支持")
    with p.open("rb") as stream:
        data = stream.read(MAX_BYTES + 1)
    if len(data) != info.st_size:
        raise CloudError("点云文件正在更新，请稍后重试")
    return json.loads(data.decode("utf-8-sig"), object_pairs_hook=_unique,
                      parse_constant=_bad_constant)


def _unique(pairs):
    obj = dict(pairs)
    if len(obj) != len(pairs):
        raise CloudError("点云 JSON 含重复字段")
    return obj


def _bad_constant(_):
    raise CloudError("点云 JSON 含非法数值")


def _integer(value, lo=0, hi=2**32 - 1):
    if type(value) is not int or not lo <= value <= hi:
        raise CloudError("点云整数参数缺失或超出范围")
    return value


def _decode(obj):
    header = obj["header"]
    if header["frame_id"] != FRAME_ID:
        raise CloudError("点云须先对齐到 rua_lidar_flu 坐标系")
    if obj.get("units", "m") != "m" or obj.get("unit", "m") != "m":
        raise CloudError("点云坐标单位必须为米")
    stamp = header["stamp"]
    sec = _integer(stamp["sec"], 1, 2**31 - 1)
    stamp_s = sec + _integer(stamp["nanosec"], 0, 999_999_999) * 1e-9
    synthetic = obj.get("synthetic", False)
    if any(type(v) is not bool for v in (obj["is_bigendian"], obj["is_dense"], synthetic)):
        raise CloudError("点云布尔标记无效")
    h, w = (_integer(obj[k], 1, MAX_POINTS) for k in ("height", "width"))
    step, row = (_integer(obj[k], 1, MAX_BYTES) for k in ("point_step", "row_step"))
    if h*w > MAX_POINTS or row < w*step or row*h > MAX_BYTES:
        raise CloudError("点云行跨度错误或点数过多")
    fields = obj["fields"]
    if not isinstance(fields, list) or not 3 <= len(fields) <= 128:
        raise CloudError("点云字段列表无效")
    columns = {}
    names = set()
    blocks = []
    for field in fields:
        name = field["name"]
        offset = _integer(field["offset"])
        datatype = _integer(field["datatype"], 1, 8)
        count = _integer(field["count"], 1)
        size = _FIELD_BYTES[datatype]
        end = offset + size * count
        if not isinstance(name, str) or not name or name in names or end > step:
            raise CloudError("点云字段重复或超出点跨度")
        if any(offset < b and end > a for a, b in blocks):
            raise CloudError("点云字段重叠")
        names.add(name)
        blocks.append((offset, end))
        if name in ("x", "y", "z"):
            if count != 1 or datatype not in (7, 8):
                raise CloudError("只支持单个浮点数表示的 x、y、z 坐标")
            columns[name] = (offset, (">" if obj["is_bigendian"] else "<") + f"f{size}")
    if len(columns) != 3:
        raise CloudError("点云缺少 x、y、z 坐标")
    payload = obj["data"]
    if not isinstance(payload, str) or len(payload) != 4*((row*h + 2)//3):
        raise CloudError("点云 Base64 长度错误")
    data = base64.b64decode(payload, validate=True)
    if len(data) != row*h:
        raise CloudError("点云数据长度与行跨度不符")
    xyz = np.empty((h, w, 3), dtype=np.float32)
    with np.errstate(over="ignore", invalid="ignore"):
        for i, key in enumerate("xyz"):
            offset, dtype = columns[key]
            xyz[:, :, i] = np.ndarray((h, w), dtype=dtype, buffer=data, offset=offset,
                                      strides=(row, step))
    xyz = xyz.reshape(-1, 3)
    valid = np.isfinite(xyz).all(axis=1) & np.any(xyz != 0, axis=1)
    xyz = xyz[valid]
    if not len(xyz):
        raise CloudError("点云没有有效回波")
    xyz.setflags(write=False)
    return Cloud(xyz, FRAME_ID, stamp_s, h*w - len(xyz), synthetic)


def read_cloud(path, max_age_s=2.0):
    """Read aligned metre XYZ. max_age_s=None is for labelled offline replay only."""
    try:
        cloud = _decode(_local_json(path))
        if max_age_s is not None:
            if cloud.age_s < 0:
                raise CloudError("点云时间超前，请核对采集时钟")
            if not cloud.fresh(max_age_s):
                raise CloudError("点云已过期，请检查采集时间")
        return cloud
    except CloudError:
        raise
    except OSError:
        raise CloudError("无法读取本地点云文件") from None
    except (KeyError, ValueError, TypeError, AttributeError, OverflowError, RecursionError):
        raise CloudError("点云 JSON 格式或内容无效") from None
