import time
import json
from collections import Counter


class Ticks:
    def __init__(self):
        self.prev = None
        self.last_progress = None
        self.max_gap_ns = 0
        self.counts = Counter()

    def advance(self, msg, log=None):
        t = msg.tick
        if type(t) is not int or t <= 0:
            raise ValueError("INVALID_TICK")
        now = time.monotonic_ns()
        pose = tuple((m.q, m.dq) for m in msg.motor_state[:29])
        crc = getattr(msg, "crc", None)
        kind = "first"
        row = dict(tick=t, arrival_ns=now, crc=crc)
        if self.prev:
            old, last, q, check = self.prev
            kind = (
                "forward"
                if t > old
                else "backwards" if t < old else "same_changed" if pose != q else "same_unchanged"
            )
            row.update(gap_ns=now - last, delta=t - old, crc_changed=crc != check)
        if kind in ("first", "forward"):
            if self.last_progress is not None:
                self.max_gap_ns = max(self.max_gap_ns, now - self.last_progress)
            self.last_progress = now
        self.prev = t, now, pose, crc
        self.counts[kind] += 1
        if log:
            log.write(json.dumps(dict(row, kind=kind)) + "\n")
        if kind == "backwards":
            raise ValueError("TICK_REGRESSION")
        return kind in ("first", "forward")


def main():
    import argparse
    import threading

    p = argparse.ArgumentParser()
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument("--archive")
    mode.add_argument("--interface")
    p.add_argument("--seconds", type=int, default=60, choices=range(1, 601), metavar="1..600")
    p.add_argument("--out", default="ticks.jsonl")
    args = p.parse_args()
    if args.archive:
        with open(args.archive, encoding="utf-8-sig") as f:
            data = json.load(f)
        a, b = data["lowstate"], data["tick_details"]
        print(
            json.dumps(
                dict(
                    source="archive_summary",
                    samples=a["samples"],
                    repeated=b["same_as_previous"],
                    changed=b["equal_tick_changed_q_or_dq"],
                    backwards=b["backwards"],
                    fraction=b["same_as_previous"] / a["samples"],
                )
            )
        )
        return
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

    ChannelFactoryInitialize(0, args.interface)
    sub = ChannelSubscriber("rt/lowstate", LowState_)
    stats, failed = Ticks(), threading.Event()
    with open(args.out, "x", encoding="utf8") as log:

        def collect(msg):
            try:
                stats.advance(msg, log)
            except Exception as exc:
                print("FAULT", exc, flush=True)
                failed.set()

        try:
            sub.Init(collect, 32)
            failed.wait(args.seconds)
        finally:
            sub.Close()
    silence = time.monotonic_ns() - (stats.last_progress or 0)
    print(
        json.dumps(
            dict(
                counts=stats.counts,
                max_progress_gap_ns=stats.max_gap_ns,
                final_silence_ns=silence if stats.last_progress else None,
            )
        )
    )
    if (
        failed.is_set()
        or not stats.counts["forward"]
        or max(stats.max_gap_ns, silence) >= 120_000_000
    ):
        raise SystemExit(2)


if __name__ == "__main__":
    main()
