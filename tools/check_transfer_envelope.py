"""Held-out simulation trials. Record failures too. No render or Orin transport."""

import argparse
from pathlib import Path
import json
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim.revo2_transfer import Transfer


def run(n, seed, path):
    rng = np.random.default_rng(seed)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf8") as log:
        for i in range(n):
            # Stress ranges, not a distribution fitted to measured hardware.
            calibration = dict(
                mass_kg=rng.uniform(0.32, 0.64),
                table_friction=rng.uniform(0.45, 1.25),
                turns=rng.uniform(1.5, 2),
                pitch_m=rng.uniform(0.003, 0.005),
                breakaway_nm=rng.uniform(0.045, 0.22),
                running_nm=rng.uniform(0.01, 0.04),
            )
            params = dict(
                x=rng.uniform(0.3, 0.4),
                y=rng.uniform(-0.05, 0.05),
                damping=rng.uniform(0.004, 0.01),
                friction=rng.uniform(0.8, 1.6),
            )
            scene = Transfer(profile=calibration)
            scene.reset(**params)
            scene.run_skill("unscrew_cap")
            entry = dict(
                episode=i,
                seed=seed,
                profile=calibration,
                params=params,
                **scene.metrics()
            )
            log.write(json.dumps(entry) + "\n")
            log.flush()
            print(i + 1, n, scene.success, scene.reason, flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--episodes", type=int, default=6)
    parser.add_argument("--seed", type=int, default=2026)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if args.episodes < 1:
        parser.error("--episodes must be positive")
    run(args.episodes, args.seed, args.out)
