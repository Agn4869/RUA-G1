"""Reproducible, headless offline benchmark, including unsuccessful episodes."""

import argparse
import csv
from pathlib import Path
from collections import Counter
from agent_sim import Agent


def batch(start, count, target):
    sim = Agent(seed=start)
    stats = Counter()
    with Path(target).open("w", newline="", encoding="utf-8-sig") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "seed",
                "can_x_m",
                "can_y_m",
                "basket_x_m",
                "basket_y_m",
                "two_hand",
                "lift_m",
                "released",
                "stable_s",
                "center_error_m",
                "time_s",
                "success",
                "reason",
            ]
        )
        for seed in range(start, start + count):
            sim.reset(seed)
            ok = sim.run()
            stats[sim.reason] += 1
            writer.writerow(
                [
                    seed,
                    *sim.initial[:2],
                    *sim.initial_basket[:2],
                    int(sim.grasped),
                    round(sim.max_lift, 5),
                    int(sim.released),
                    round(sim.stable, 3),
                    sim.bin_error,
                    round(sim.d.time, 3),
                    int(ok),
                    sim.reason,
                ]
            )
            f.flush()
    sim.close()
    return stats


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--seed", type=int, default=1000)
    p.add_argument("--runs", type=int, default=10)
    p.add_argument("--out", default="agent_trials.csv")
    args = p.parse_args()
    print(batch(args.seed, args.runs, args.out))
