"""Opt-in offline camera observations. No controller, ROS node or remote worker."""

import hashlib
import subprocess
import sys
import time
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
from uuid import uuid4

import numpy as np

SHA = "4a050fbfc0befd11ad8bc3da9b6361cbe9dbc272"


def detector(checkout, models, *, text=None, boxes=None, device="cpu"):
    """Only load explicitly provisioned, trusted local weights in the worker."""
    prompted = text is not None or boxes is not None
    if text is not None and boxes is not None:
        raise ValueError("one prompt mode at a time")
    name = "yoloe-11l-seg.pt" if prompted else "yoloe-11l-seg-pf.pt"
    if not (Path(models) / name).is_file():
        raise FileNotFoundError("unavailable: " + name)
    hashes = {
        "yoloe-11l-seg-pf.pt": "bf39e17c356f4b73977aa978bbdf6d19d0830e6bff46727d2d1f260414e41e0f",
        "yoloe-11l-seg.pt": "a993fb0fc7c8830939ae14e6434a925dd1179428158c2761482eb8a8d8a3699f",
    }
    with (Path(models) / name).open("rb") as weights:
        if hashlib.file_digest(weights, "sha256").hexdigest() != hashes[name]:
            raise ValueError("model digest differs from ultralytics/assets v8.4.0")
    path = "agentic_robot/core/src/perception/perception/detectors/yoloe_detector.py"
    git = ["git", "-C", str(checkout)]
    if subprocess.check_output(
        git + ["rev-parse", "HEAD"], text=True
    ).strip() != SHA or subprocess.call(git + ["diff", "--quiet", SHA, "--", path]):
        raise ValueError("unverified HoloAgent detector")
    spec = spec_from_file_location("_rua_yoloe", Path(checkout) / path)
    mod = module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    mode = mod.YoloePromptMode
    model = mod.Yoloe2DDetector(
        model_dir=str(models),
        device=device,
        conf_threshold=0.7,
        iou_threshold=0.5,
        max_area_ratio=0.25,
        prompt_mode=mode.PROMPT if prompted else mode.LRPC,
    )
    if text is not None:
        model.set_text_prompts(text)
    if boxes is not None:
        model.set_visual_prompts(np.asarray(boxes, dtype=float))
    return model


def measure(frame, det):
    # Narrow adaptation of HoloAgent perception/modules/detection_3d.py
    # process_detections + _filter_outliers. Depth is already registered in metres.
    out = {
        "source_frame_id": frame.frame_id,
        "camera": frame.optical_frame,
        "stamp": frame.rgb_stamp,
        "label": det.class_name,
        "score": float(det.confidence),
        "bbox": det.bbox,
        "mask": det.mask,
        "status": "rejected",
    }
    if det.mask is None or det.mask.shape != frame.depth_m.shape:
        return dict(out, reason="missing_or_unregistered_mask")
    mask = det.mask == 1
    y, x = np.where(mask & frame.valid & (frame.depth_m >= 0.2) & (frame.depth_m <= 3.0))
    z = frame.depth_m[y, x]
    out["valid_count"] = len(z)
    if len(z) < 16 or len(z) < 0.7 * mask.sum():
        return dict(out, reason="insufficient_depth")
    median = float(np.median(z))
    out["median_m"] = median
    if np.mean(abs(z - median) <= max(0.015, 0.025 * median)) < 0.7:
        return dict(out, reason="mixed_surfaces")
    k = frame.k
    pts = np.column_stack(((x - k[0, 2]) * z / k[0, 0], (y - k[1, 2]) * z / k[1, 1], z))
    dist = np.linalg.norm(pts - pts.mean(axis=0), axis=1)
    if dist.std() >= 1e-6:
        pts = pts[dist < 3.0 * dist.std()]
    if len(pts) < 10:
        return dict(out, reason="outliers")
    return dict(
        out,
        status="camera_only",
        center_xyz=pts.mean(0).tolist(),
        bounds=[pts.min(0).tolist(), pts.max(0).tolist()],
        inliers=len(pts),
    )


class PendingFrame:
    """Single pending request. The GUI owner submits and accepts, worker only infers."""

    def __init__(self, timeout=0.5):
        if not 0 < timeout <= 10:
            raise ValueError("invalid timeout")
        self.timeout = timeout
        self.pending = None

    def submit(self, frame):
        ticket = (frame.frame_id, uuid4().hex)
        self.pending = ticket, frame, time.monotonic() + self.timeout
        return ticket, frame.bgr.copy()

    def accept(self, ticket, results, current_pose_id):
        if not self.pending or self.pending[0] != ticket:
            raise ValueError("stale response")
        _, frame, deadline = self.pending
        self.pending = None
        if time.monotonic() > deadline or current_pose_id != frame.pose_id:
            raise ValueError("expired or moved")
        if (results.image_height, results.image_width) != frame.depth_m.shape:
            raise ValueError("wrong image grid")
        return [measure(frame, d) for d in results.detections]


def infer(model, image):
    h, w = image.shape[:2]
    return model.process_image(image, w, h)
