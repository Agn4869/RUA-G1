"""Render a silent diagnostic MP4 from an exported transfer episode. Leaves RGB files untouched."""

from pathlib import Path
import argparse
import json
import av
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import pyarrow.parquet as pq


def export(folder, dest):
    info = json.loads((folder.parent / "info.json").read_text())
    if info.get("profile") not in ("transfer", "paced"):
        raise ValueError("requires transfer recording")
    fps = info["fps"]
    rows = pq.read_table(folder / "frames.parquet").to_pylist()
    origin = np.asarray(rows[0]["bottle_pose"][:2])
    blue = "#8bc9ff"
    mint = "#65e1bc"
    white = "#f0f4f8"
    muted = "#adc1ce"
    bg = "#101923"

    def font(size):
        for f in ("C:/Windows/Fonts/segoeui.ttf", "DejaVuSans.ttf"):
            try:
                return ImageFont.truetype(f, size)
            except OSError:
                pass
        return ImageFont.load_default(size=size)

    small = font(16)
    label = font(19)
    big = font(24)

    def frame(row):
        img = Image.new("RGB", (960, 640), bg)
        draw = ImageDraw.Draw(img)

        def text(x, y, msg, color=white, style=label):
            draw.text((x, y), msg, font=style, fill=color)

        text(20, 9, "G1   /   REVO2     +     MUJOCO", white, big)
        text(465, 13, "SIMULATION     /     " + row["phase"].upper(), mint)
        text(829, 13, f"{row['timestamp']:05.2f} s", white)
        for i, key in enumerate(info["cameras"]):
            x = 20 + i * 468
            text(
                x,
                52,
                ("01     HEAD    /    D435i", "02     THIRD VIEW")[i],
                muted,
                small,
            )
            with Image.open(folder / row["observation.images." + key]) as camera:
                img.paste(camera.resize((452, 339), Image.Resampling.LANCZOS), (x, 78))
        distance = np.linalg.norm(np.asarray(row["bottle_pose"][:2]) - origin) * 1000
        for k, (tag, v) in enumerate(
            [
                ("CYCLE", str(row["cycle"])),
                ("RELATIVE TURN", f"{row['turn_rad']/(2*np.pi):.3f} rev"),
                ("CAP RISE", f"{1000*row['lift_m']:.1f} mm"),
                ("BASE DRIFT", f"{distance:.1f} mm"),
                ("THREAD", "RELEASED" if row["released"] else "ENGAGED"),
            ]
        ):
            x = 20 + 184 * k
            text(x, 432, tag, muted, small)
            text(x, 453, v, mint if k == 4 and row["released"] else white, big)
        for i, side in enumerate(("LEFT", "RIGHT")):
            x = 20 + i * 468
            text(x, 505, side + "    /    NORMALIZED TOUCH", muted, small)
            for j, name in enumerate(("Thumb", "Index", "Middle", "Ring", "Pinky")):
                p = row["observation.state"][26 + i * 5 + j]
                a = x + 91 * j
                text(a, 534, name, white, small)
                draw.rectangle((a, 562, a + 78, 571), fill="#293946")
                if p > 0:
                    draw.rectangle((a, 562, a + 78 * p, 571), fill=(blue, mint)[i])
                text(a, 578, f"{p:.2f}", (blue, mint)[i], small)
        draw.rectangle((20, 614, 940, 617), fill="#374553")
        draw.rectangle(
            (20, 614, 20 + 920 * (row["frame_index"] + 1) / len(rows), 617), fill=mint
        )
        return img

    with av.open(str(dest), "w") as container:
        stream = container.add_stream("libx264", rate=fps)
        stream.width, stream.height = 960, 640
        stream.pix_fmt = "yuv420p"
        stream.options = {"preset": "veryfast", "crf": "18"}
        for row in rows:
            picture = frame(row)
            for pkt in stream.encode(av.VideoFrame.from_image(picture)):
                container.mux(pkt)
        for pkt in stream.encode():
            container.mux(pkt)
    with av.open(str(dest)) as v:
        if sum(1 for _ in v.decode(video=0)) != len(rows):
            raise ValueError("encoded frame count")
    print(len(rows), len(rows) / fps)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("episode", type=Path)
    parser.add_argument("dest", type=Path)
    args = parser.parse_args()
    export(args.episode, args.dest)
