"""Offline paired trial: teacher vs the same references without left contact."""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from sim.revo2 import TIPS
from sim.revo2_transfer import Transfer


def evaluate(episodes, seed, output, breakaway, drag):
    rng = np.random.default_rng(seed)
    teacher = Transfer()
    control = Transfer()
    # Both masks must be zero. The model only collides on the pads.
    for tip in TIPS[:5]:
        pad = control.m.geom(tip + "_touch_link_visual_0")
        pad.contype[0] = 0
        pad.conaffinity[0] = 0
    output.parent.mkdir(exist_ok=True, parents=True)
    with output.open("x", encoding="utf8") as stream:
        for i in range(episodes):
            params = dict(
                x=rng.uniform(0.30, 0.40),
                y=rng.uniform(-0.05, 0.05),
                damping=rng.uniform(0.004, 0.010),
                friction=rng.uniform(1, 1.6),
                breakaway=breakaway,
                drag=drag,
            )
            teacher.reset(**params)
            actions = []
            teacher.record = lambda env, phase: actions.append(env.d.ctrl.copy())
            teacher.run_skill("unscrew_cap")
            control.reset(**params)
            # Do not score this arm using the teacher's required left-contact gate.
            # Measure actual motion instead, including any premature loss of the bottle.
            control.reason = "replayed"
            for target in actions:
                control.d.ctrl[:] = target
                control.tick("counterfactual")
                if control.tilt > 0.5 or control.drift > 0.08:
                    control.reason = "bottle_left_workspace"
                    break
            assert max(control.peak_touch[:5]) == 0
            comparison = control.metrics()
            for key in ("success", "cycles", "max_lost_frames", "hold_frames"):
                comparison.pop(key)
            comparison["thread_released"] = control.released
            result = dict(
                episode=i,
                params=params,
                teacher=teacher.metrics(),
                without_left_contact=comparison,
            )
            stream.write(json.dumps(result) + "\n")
            stream.flush()
            print(
                i,
                teacher.success,
                round(teacher.drift * 1000, 2),
                round(control.drift * 1000, 2),
                round(control.tilt, 3),
                control.released,
                flush=True,
            )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--episodes", type=int, default=3)
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--out", type=Path, default=ROOT / "runs/transfer_ablation.jsonl")
    p.add_argument("--breakaway", type=float, default=0.045)
    p.add_argument("--drag", type=float, default=0.012)
    args = p.parse_args()
    if args.episodes < 1:
        p.error("--episodes must be positive")
    evaluate(args.episodes, args.seed, args.out, args.breakaway, args.drag)
