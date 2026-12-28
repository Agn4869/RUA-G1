"""Offline YOLO-E smoke benchmark. No assumed intrinsics, scale or ground truth."""

import argparse
import hashlib
import json
import time
import zipfile
from pathlib import Path

import cv2
import numpy as np

from agent.vision_adapter import detector


def benchmark(archive, model, confidence):
    if hashlib.sha256(Path(archive).read_bytes()).hexdigest() != (
        "3a8d9b4da165242bf838fe7648eb37ecc6bdacce65b2285f3cf740d19c0d9f78"
    ):
        raise ValueError("expected Open3D SampleRedwoodRGBDImages.zip (20220201-data)")
    frames = []
    with zipfile.ZipFile(archive) as data:
        for pair in data.read("rgbd.match").decode().splitlines():
            depth_file, rgb_file = pair.split()
            depth = cv2.imdecode(np.frombuffer(data.read(depth_file), np.uint8), -1)
            bgr = cv2.imdecode(np.frombuffer(data.read(rgb_file), np.uint8), 1)
            if depth.shape != bgr.shape[:2]:
                raise ValueError("shape mismatch")
            h, w = depth.shape
            start = time.perf_counter()
            result = model.process_image(bgr, w, h, conf=confidence)
            elapsed = (time.perf_counter() - start) * 1000
            observations = []
            for d in result.detections:
                coverage = None
                if d.mask is not None and d.mask.shape == depth.shape and d.mask.any():
                    coverage = float(np.mean(depth[d.mask.astype(bool)] > 0))
                observations.append(
                    {
                        "label": d.class_name,
                        "score": round(d.confidence, 4),
                        "bbox": d.bbox,
                        "mask_nonzero_depth": coverage,
                        "rejected_3d": "missing_calibration_and_timestamps",
                    }
                )
            frames.append(
                {
                    "pair": pair,
                    "ms": round(elapsed, 2),
                    "nonzero_depth": float(np.mean(depth > 0)),
                    "detections": observations,
                }
            )
    latencies = [f["ms"] for f in frames]
    return {
        "source": "Open3D SampleRedwoodRGBDImages",
        "device": "cpu",
        "confidence": confidence,
        "p50_p95_ms": np.percentile(latencies, [50, 95]).tolist(),
        "detected_frames": sum(bool(f["detections"]) for f in frames),
        "frames": frames,
    }


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("checkout")
    p.add_argument("models")
    p.add_argument("archive")
    p.add_argument("--confidence", type=float, default=0.7)
    a = p.parse_args()
    if not 0 < a.confidence <= 1:
        p.error("invalid confidence")
    print(
        json.dumps(
            benchmark(a.archive, detector(a.checkout, a.models), a.confidence), ensure_ascii=False
        )
    )
