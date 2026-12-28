"""Local MuJoCo-only ACT rollout. No teacher actions, DDS or robot transport."""

import argparse, json, sys
from pathlib import Path
import os
# Conda MKL and PyTorch can otherwise load competing OpenMP runtimes on Windows.
if sys.platform == "win32":
    os.environ.setdefault("MKL_THREADING_LAYER", "SEQUENTIAL")
import torch
import numpy as np
import mujoco as mj

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim.revo2 import FPS, ARMS, HANDS, TIPS
from sim.revo2_paced import Paced
from revo2_act import ACT, CAMERAS, resize


class Policy:
    def __init__(self, checkpoint, device="cpu"):
        ck = torch.load(checkpoint, map_location="cpu", weights_only=True)
        info = self.info = ck["info"]
        if (
            ck["version"] != 1
            or info["profile"] != "paced"
            or info["fps"] != FPS
            or info["cameras"] != CAMERAS
            or info["action"] != ARMS + HANDS
            or info["state"] != ARMS + HANDS + ["touch." + t for t in TIPS]
            or info["rgb_shape"] != [240, 320, 3]
            or info["pressure_full_scale_n"] != 15
        ):
            raise ValueError("Checkpoint incompatible with paced scene")
        self.device = device
        self.net = ACT(ck["chunk"])
        self.net.load_state_dict(ck["weights"])
        self.net.to(device).eval()

    @torch.inference_mode()
    def predict(self, head, third_view, state):
        images = np.stack([head, third_view])
        if (
            images.dtype != np.uint8
            or images.shape != (2, 240, 320, 3)
            or np.shape(state) != (36,)
        ):
            raise ValueError(
                "Expected two 240x320 RGB uint8 frames and 36 state values"
            )
        x = resize(torch.from_numpy(images).permute(0, 3, 1, 2).float() / 255)
        s = torch.as_tensor(state, dtype=torch.float32)
        y, _ = self.net(x[None].to(self.device), s[None].to(self.device))
        result = y[0].cpu().numpy()
        if not np.isfinite(result).all():
            raise ValueError("non-finite ACT prediction")
        return result


def run(policy, params, steps=600, replan=4):
    if not 1 <= replan <= policy.net.k or steps < 1:
        raise ValueError("invalid rollout length")
    scene = Paced(profile=policy.info["calibration"])
    scene.reset(**params)
    delta = np.repeat([scene.arm_speed, scene.finger_speed], [14, 12]) / FPS
    commands = []
    states = []
    turns = []
    queries = 0
    clipped = 0
    scene.reason = "timeout"
    with mj.Renderer(scene.m, 240, 320) as renderer:
        for i in range(steps):
            if i % replan == 0:
                images = []
                for key in CAMERAS:
                    renderer.update_scene(scene.d, camera=key)
                    images.append(renderer.render().copy())
                chunk = policy.predict(*images, scene.state)
                queries += 1
            raw = chunk[i % replan]
            prev = scene.last_action
            goal = np.clip(raw, *scene.limits.T)
            cmd = prev + np.clip(goal - prev, -delta, delta)
            clipped += int(np.max(abs(cmd - raw)) > 1e-6)
            commands.append(cmd)
            states.append(scene.state.copy())
            scene.d.ctrl[:] = cmd
            scene.tick("policy")
            turns.append(scene.rotation)
            if scene.success:
                scene.reason = "done"
                break
            if (
                scene.drift >= 0.015
                or scene.tilt >= 0.12
                or scene.max_yaw >= 0.35
                or scene.max_lost >= 5
                or max(scene.measured_peak[:14]) >= 1.5
                or max(scene.measured_peak[14:]) >= 2.2685
            ):
                scene.reason = "stability_or_speed"
                break
    result = scene.metrics()
    del result["cycles"]
    result.update(
        params=params,
        queries=queries,
        steps=len(commands),
        replan=replan,
        clipped_steps=clipped,
        max_turn_rad=max(turns),
    )
    return result, dict(
        state=np.asarray(states), action=np.asarray(commands), turn=np.asarray(turns)
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("checkpoint", type=Path)
    p.add_argument(
        "--episode",
        type=Path,
        help="Use only the initial physics parameters in episode.json",
    )
    p.add_argument("--out", type=Path, default=Path("runs/act_rollout"))
    p.add_argument("--steps", type=int, default=600)
    p.add_argument("--replan", type=int, default=4)
    args = p.parse_args()
    torch.set_num_threads(2)
    params = (
        json.loads((args.episode / "episode.json").read_text())["params"]
        if args.episode
        else {}
    )
    result, trace = run(Policy(args.checkpoint), params, args.steps, args.replan)
    result["checkpoint"] = args.checkpoint.name
    args.out.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.out / "trace.npz", **trace)
    (args.out / "result.json").write_text(json.dumps(result, indent=2))
    print(
        {
            k: result[k]
            for k in [
                "success",
                "reason",
                "seconds",
                "max_turn_rad",
                "lift_m",
                "queries",
            ]
        }
    )
