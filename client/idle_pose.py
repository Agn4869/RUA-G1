"""A local reference for display and simulation only. Never writes a command."""

import json, math, time, statistics
from pathlib import Path

PROFILE = Path(__file__).resolve().parents[1] / "audit" / "idle_g1.json"


def vector(v):
    if (
        not isinstance(v, (list, tuple))
        or len(v) != 29
        or not all(type(x) in (float, int) and math.isfinite(x) for x in v)
    ):
        raise ValueError("29 轴数据不完整")
    return list(v)


def load():
    try:
        obj = json.loads(PROFILE.read_text(encoding="utf8"))
        if obj.get("mode") == "regular" and obj.get("source") in ("operator", "fsm501"):
            return vector(obj["q"])
    except (ValueError, TypeError, AttributeError, KeyError, OSError):
        pass
    return None


class Recorder:
    def __init__(self):
        self.rows = []
        self.active = False

    def start(self):
        self.rows = []
        self.active = True
        self.started = time.monotonic()

    def feed(self, state, now=None):
        if not self.active:
            return None
        now = time.monotonic() if now is None else now
        b = state.get("body") or {}
        if (
            now - self.started > 15
            or state.get("busy")
            or state.get("latched")
            or state.get("holding")
            or b.get("estop")
            or any(b.get("faults") or [])
        ):
            self.active = False
            raise ValueError("采集已取消，请检查状态并保持静止")
        if (
            b.get("fsm_id") not in (501, None)
            or b.get("balance_mode") not in (0, None)
            or b.get("standing") is False
        ):
            self.active = False
            raise ValueError("当前不是常规运动静止状态")
        try:
            q = vector(b.get("q"))
            dq = vector(b.get("dq"))
            tick = int(b["tick"])
        except (KeyError, TypeError, ValueError):
            self.rows = []
            return None
        if self.rows:
            last = self.rows[-1]
            if tick == last[1]:
                return None
            if tick < last[1] or now - last[0] > 0.65:
                self.rows = []
        if max(map(abs, dq)) > 0.12:
            self.rows = []
            return None
        self.rows.append((now, tick, q, b.get("fsm_id")))
        if len(self.rows) < 6 or now - self.rows[0][0] < 1.5:
            return None
        columns = list(zip(*(row[2] for row in self.rows)))
        if any(max(col) - min(col) > 0.012 for col in columns):
            self.rows = self.rows[-1:]
            return None
        self.active = False
        return dict(
            mode="regular",
            source="fsm501" if all(row[3] == 501 for row in self.rows) else "operator",
            tick=tick,
            samples=len(self.rows),
            time=time.strftime("%Y-%m-%d %H:%M:%S"),
            q=[statistics.median(col) for col in columns],
        )


def save(profile):
    PROFILE.parent.mkdir(exist_ok=True, parents=True)
    tmp = PROFILE.with_suffix(".tmp")
    tmp.write_text(json.dumps(profile, ensure_ascii=False), encoding="utf8")
    tmp.replace(PROFILE)
