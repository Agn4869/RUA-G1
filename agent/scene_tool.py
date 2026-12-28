"""Read-only local Agent tool. Caller supplies a zero-argument /frame reader."""
import base64
import time

import cv2
import numpy as np

from .live_vision import candidates
from .spatial import locate


def color_boxes(jpeg, on_image=None):
    raw = np.frombuffer(base64.b64decode(jpeg, validate=True), np.uint8)
    image = cv2.imdecode(raw, cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError("彩色画面无效")
    if on_image is not None:
        # A clean JPEG without EXIF, overlays or the original frame envelope.
        ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 93])
        if not ok:
            raise ValueError("彩色画面编码失败")
        on_image(encoded.tobytes())
    scale = max(1., image.shape[1]/720)
    rgb = cv2.cvtColor(cv2.resize(image, None, fx=1/scale, fy=1/scale,
                                   interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2RGB)
    return {"can" if kind == "罐" else "basket": [round(v*scale) for v in box]
            for kind, box, _ in candidates(rgb)}


def observe_scene(read_frame, *, on_image=None):
    """Return JSON-compatible, independent RGB and native depth hypotheses."""
    boxes, samples, seen = {}, [], set()
    started = time.monotonic()
    planes, edges = [], []
    errors = []
    key = rgb_raw = None
    latest = None
    current = False
    for i in range(5):
        if i:
            time.sleep(.075)
        if time.monotonic()-started > 4:
            break
        frame = read_frame()
        latest = None  # Never carry an expired RGB across a later depth-only sample.
        if frame.get("rgb_jpeg"):
            latest = (frame["rgb_jpeg"],frame.get("rgb_stamp",frame.get("pts",frame.get("raw","unknown"))))
        current = False
        key = frame.get("depth_raw", frame.get("depth_stamp"))
        if key is None or key in seen or not frame.get("depth_f32le_m"):
            continue
        seen.add(key)
        try:
            depth = np.frombuffer(base64.b64decode(frame["depth_f32le_m"], validate=True),
                                  "<f4").reshape(frame["shape"])
            found = locate(depth, frame.get("depth_K"))
            current = True
            if "plane" in found:
                planes.append(found["plane"])
                if "table_front_m" in found:
                    edges.append(found["table_front_m"])
            samples.append((key, found["targets"]))
        except (KeyError, TypeError, ValueError, cv2.error):
            errors.append("深度或内参无效，或桌面点不足")
    if latest is not None:
        try:
            boxes = color_boxes(latest[0],on_image)
            rgb_raw = latest[1]
        except (ValueError,cv2.error):
            errors.append("彩色图解码失败")
    targets = {}
    for name in ("can", "basket"):
        points = [t[name]["torso_m"] for _, t in samples if name in t]
        item = dict(hits=len(points), status="insufficient")
        if len(points) >= 3:
            spread = np.ptp(points, axis=0)
            item["range_m"] = spread.round(5).tolist()
            if max(spread) > .02 + 1e-9:
                item["status"] = "unstable"
            elif current and name in samples[-1][1] and samples[-1][0] == key:
                item.update(status="candidate", torso_m=np.median(points,axis=0).round(5).tolist())
        targets[name] = item
    result = dict(source="G1", frame="torso_link", axes=["forward","left","up"],
                  calibrated=False, motion_authorized=False, rgb_depth_matched=False,
                  rgb_available=rgb_raw is not None, rgb_xywh=boxes, depth_frames=len(seen),
                  valid_frames=len(samples), targets=targets, warnings=sorted(set(errors)))
    if rgb_raw not in (None,"unknown"):
        result["rgb_id"]=rgb_raw
    if len(edges) >= 3:
        result["table_front_m"] = float(np.median(edges))
    if len(planes) >= 3:
        result["plane"] = np.median(planes,axis=0).tolist()
    if all("torso_m" in t for t in targets.values()):
        a, b = (np.array(targets[n]["torso_m"]) for n in ("can","basket"))
        result["horizontal_m"] = round(float(np.linalg.norm((a-b)[:2])), 5)
    return result


def summary(scene):
    labels = {"can":"罐心", "basket":"篮口"}
    colors = "、".join(label for k,label in (("can","红罐"),("basket","果篮"))
                      if k in scene["rgb_xywh"])
    lines = [("彩色候选：" + (colors or "未确认")) if scene["rgb_available"] else "未取得彩色画面"]
    for key, name in labels.items():
        t = scene["targets"][key]
        if "torso_m" not in t:
            lines.append(name + ("位置波动较大" if t["status"]=="unstable" else "深度不足或未确认"))
            continue
        x,y,z = np.array(t["torso_m"])*100
        lines.append(f"{name}候选在躯干前方 {x:.1f} cm，偏{'左' if y>=0 else '右'} {abs(y):.1f} cm，高度差 {z:+.1f} cm")
    if "horizontal_m" in scene:
        lines.append(f"水平间距约 {scene['horizontal_m']*100:.1f} cm")
    lines.append("彩色与深度独立识别，外参未标定。仅观察，未执行动作。")
    return "\n".join(lines)
