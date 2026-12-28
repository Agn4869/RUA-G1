"""Portable Colab loader. Pass directly to torch.utils.data.DataLoader."""
from bisect import bisect_right
import json
from pathlib import Path

import numpy as np
import pyarrow.parquet as pq
from PIL import Image


class Revo2Dataset:
    """RGB CHW float32 [0,1], radian targets, episode-local action chunks."""

    def __init__(self, root, chunk_size=16):
        if chunk_size < 1:
            raise ValueError("chunk_size must be positive")
        root = Path(root)
        self.info = json.loads((root / "info.json").read_text())
        self.chunk_size = chunk_size
        self.ends = []
        self.episodes = []
        total = 0
        for i in range(self.info["episodes"]):
            folder = root / f"episode_{i:06}"
            table = pq.read_table(folder / "frames.parquet")
            data = table.to_pydict()
            for key in ("action", "observation.state"):
                data[key] = np.asarray(data[key], dtype=np.float32)
            self.episodes.append((folder, data))
            total += len(table)
            self.ends.append(total)

    def __len__(self):
        return self.ends[-1] if self.ends else 0

    def __getitem__(self, index):
        if not 0 <= index < len(self):
            raise IndexError(index)
        episode = bisect_right(self.ends, index)
        folder, data = self.episodes[episode]
        frame = index - (self.ends[episode - 1] if episode else 0)
        actions = data["action"]
        steps = np.arange(frame, frame + self.chunk_size)
        sample = {
            "task": data["task"][frame],
            "observation.state": data["observation.state"][frame],
            "action": actions[np.minimum(steps, len(actions) - 1)],
            "action_is_pad": steps >= len(actions),
        }
        for camera in self.info["cameras"]:
            key = "observation.images." + camera
            with Image.open(folder / data[key][frame]) as image:
                rgb = np.asarray(image.convert("RGB"), dtype=np.float32)
                sample[key] = np.ascontiguousarray(rgb.transpose(2, 0, 1)) / 255
        return sample
