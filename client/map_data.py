"""Offline FAST-LIVO2 data and read-only MID-360 snapshot validation."""
import base64
from dataclasses import dataclass
import io
import os
from pathlib import Path
import zipfile

import numpy as np


def default_root():
    return Path(os.getenv("RUA_MAP_DIR", r"D:\RUA-G1-offline-6bdaeef"))


def read_pcd(raw):
    stream = io.BytesIO(raw)
    header = {}
    for _ in range(32):
        parts = stream.readline(4096).split()
        if parts:
            header[parts[0]] = parts[1:]
            if parts[0] == b"DATA":
                break
    if header.get(b"DATA") != [b"ascii"] or header.get(b"FIELDS", [])[:3] != [b"x", b"y", b"z"]:
        raise ValueError("仅支持 XYZ 开头的 ASCII PCD")
    xyz = np.loadtxt(stream, usecols=(0, 1, 2), ndmin=2, dtype=np.float32)
    if not 0 < len(xyz) <= 500000 or header.get(b"POINTS") != [str(len(xyz)).encode()]:
        raise ValueError("点数不符或超出 50 万点上限")
    if not np.isfinite(xyz).all() or np.abs(xyz).max() > 1e5:
        raise ValueError("点云坐标异常")
    return xyz


def poses(raw):
    rows = np.loadtxt(io.BytesIO(raw), delimiter=",", ndmin=2)
    if (rows.shape[1] != 8 or not 2 <= len(rows) <= 200000
            or not np.isfinite(rows).all() or (np.diff(rows[:, 0]) <= 0).any()
            or np.abs(rows[:, 1:4]).max() > 1e5
            or not np.allclose(np.linalg.norm(rows[:, 4:], axis=1), 1, atol=.01)):
        raise ValueError("轨迹格式、时间戳或姿态异常")
    return rows


def heading(row):
    x, y, z, w = row[4:]
    return np.arctan2(2*(w*z+x*y), 1-2*(y*y+z*z))


@dataclass
class Recording:
    name: str
    cloud: np.ndarray
    mapping: np.ndarray
    location: np.ndarray
    visual: np.ndarray = None
    colors: np.ndarray = None
    fusion_time: float = 0.
    timeline: np.ndarray = None
    observed: np.ndarray = None
    thumbs: list = None

    def visible(self, index):
        if self.timeline is None:
            return np.vstack((self.cloud,self.visual)),self.colors
        n=len(self.cloud)
        end=n+np.searchsorted(self.observed[n:],index,side="right")
        rgb=self.colors[:end].copy()
        rgb[:n][self.observed[:n]>index]=[60,126,168]
        return np.vstack((self.cloud,self.visual[:end-n])),rgb

    @property
    def duration(self):
        return float(self.mapping[-1, 0]-self.mapping[0, 0])

    def indices(self, elapsed):
        stamp = self.mapping[0, 0] + elapsed
        return tuple(int(np.searchsorted(a[:, 0], stamp, side="right")) for a in (self.mapping, self.location))

    def save(self, path):
        # Exclusive creation prevents accidental replacement of recordings.
        with zipfile.ZipFile(path, "x", zipfile.ZIP_DEFLATED, compresslevel=2) as z:
            buf = io.BytesIO()
            n = len(self.cloud)
            buf.write(("VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
                       f"WIDTH {n}\nHEIGHT 1\nPOINTS {n}\nDATA ascii\n").encode())
            np.savetxt(buf, self.cloud, fmt="%.9g")
            z.writestr("map/cloudGlobal.pcd", buf.getvalue())
            for key, arr in (("mapping", self.mapping), ("localization", self.location)):
                buf = io.BytesIO()
                np.savetxt(buf, arr, fmt="%.17g", delimiter=",")
                z.writestr(key+".csv", buf.getvalue())
            if self.visual is not None:
                z.writestr("visual.f32",self.visual.astype("<f4").tobytes())
                z.writestr("colors.rgb",self.colors.astype("u1").tobytes())
                z.writestr("fusion_seconds.txt",str(self.fusion_time))
                if self.timeline is not None:
                    z.writestr("times.f64",self.timeline.astype("<f8").tobytes())
                    z.writestr("observed.u16",self.observed.astype("<u2").tobytes())
                    for i,jpg in enumerate(self.thumbs):
                        z.writestr(f"frames/{i}.jpg",jpg)
            source="Source: "+self.name+"\n"
            if len(self.location):
                source+=("Office1: Zhang et al. Elevator-LIO, CC BY 4.0, "
                         "https://huggingface.co/datasets/xiaofan0100/Elevator-LIO-Dataset\n")
            z.writestr("source.txt",source)


def load(path):
    path = Path(path)
    limit = 32*1024*1024
    overlay=timeline=None
    if path.is_dir() and (path/"lio.csv").is_file() and (path/"map/cloudGlobal.pcd").is_file():
        files=(path/"map/cloudGlobal.pcd",path/"lio.csv")
        if any(f.stat().st_size>limit for f in files):
            raise ValueError("数据过大")
        raw=[f.read_bytes() for f in files]+[b""]
        name=path.name
    elif path.is_dir():
        files = (path/"office_map/map/cloudGlobal.pcd", path/"office_map/lio.csv", path/"office_final/relo.csv")
        if any(f.stat().st_size > limit for f in files):
            raise ValueError("数据过大")
        raw = [f.read_bytes() for f in files]
        name = "Office1"
    else:
        if path.stat().st_size > 128*1024*1024:
            raise ValueError("数据包过大")
        with zipfile.ZipFile(path) as z:
            keys = ["map/cloudGlobal.pcd", "mapping.csv", "localization.csv"]
            if any(z.getinfo(k).file_size > limit for k in keys):
                raise ValueError("数据过大")
            raw = [z.read(k) for k in keys]
            if "visual.f32" in z.namelist():
                extra=["visual.f32","colors.rgb","fusion_seconds.txt"]
                if any(z.getinfo(k).file_size>m for k,m in zip(extra,[6000000,3000000,64])):
                    raise ValueError("融合数据过大")
                overlay=[z.read(k) for k in extra]
                if "times.f64" in z.namelist():
                    if z.getinfo("times.f64").file_size>16000 or z.getinfo("observed.u16").file_size>2000000:
                        raise ValueError("关键帧过多")
                    timeline=np.frombuffer(z.read("times.f64"),"<f8")
                    observed=np.frombuffer(z.read("observed.u16"),"<u2")
                    thumbs=[]
                    for i in range(len(timeline)):
                        key=f"frames/{i}.jpg"
                        if z.getinfo(key).file_size>48000:
                            raise ValueError("缩略图过大")
                        thumbs.append(z.read(key))
        name = path.stem
    rec = Recording(name, read_pcd(raw[0]), poses(raw[1]), poses(raw[2]) if raw[2] else np.empty((0,8)))
    if rec.duration > 86400 or (len(rec.location) and (rec.location[0, 0] > rec.mapping[-1, 0] or rec.location[-1, 0] < rec.mapping[0, 0])):
        raise ValueError("轨迹时间范围不匹配")
    if overlay:
        rec.visual=np.frombuffer(overlay[0],"<f4").reshape(-1,3)
        rec.colors=np.frombuffer(overlay[1],"u1").reshape(-1,3)
        rec.fusion_time=float(overlay[2])
        if (not len(rec.visual) or len(rec.colors)!=len(rec.cloud)+len(rec.visual)
                or not np.isfinite(rec.visual).all() or np.abs(rec.visual).max()>1e5
                or not 0<=rec.fusion_time<=rec.duration):
            raise ValueError("融合回放格式错误")
    if timeline is not None:
        visual_ids=observed[len(rec.cloud):]
        if (not len(timeline) or timeline[0]!=rec.fusion_time or timeline[-1]>rec.duration
                or not np.isfinite(timeline).all() or not (np.diff(timeline)>0).all()
                or len(observed)!=len(rec.colors) or observed.max()>len(timeline)
                or not visual_ids.min() or not (visual_ids[1:]>=visual_ids[:-1]).all()):
            raise ValueError("关键帧索引异常")
        rec.timeline,rec.observed,rec.thumbs=timeline,observed,thumbs
    return rec


def snapshot(data):
    count = data["point_count"]
    if data["frame_id"] != "livox_frame" or not isinstance(count, int) or not 0 < count <= 500000:
        raise ValueError("雷达帧无效")
    buf = base64.b64decode(data["xyz_f32le"], validate=True)
    xyz = np.frombuffer(buf, "<f4").reshape(count, 3)
    if not np.isfinite(xyz).all() or np.abs(xyz).max() > 1e5:
        raise ValueError("雷达点异常")
    return xyz
