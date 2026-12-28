"""Read-only dev7 input. No command channel."""

import math
import threading
import time
from .ticks import Ticks


BODY_FEEDBACK_TIMEOUT = 0.5


def channel_timeout(key):
    return BODY_FEEDBACK_TIMEOUT if key == "body" else 0.120


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


class HardwareIO:
    validated = writable = False
    configuration_sha256 = None

    def __init__(self, config):
        require(
            config.get("mode") == "readonly"
            and config.get("source") == "lowstate"
            and all(
                config.get(k) is False
                for k in ("commissioned_site", "enable_motion", "enable_loco", "enable_posture")
            ),
            "READONLY_REQUIRED",
        )
        self.cfg = config
        self.reader = self.site = None
        self.done = threading.Event()
        self.ticks = Ticks()
        self.alerts = {}
        self.last = {}
        self.lock = threading.Lock()

    def subscribe(self, body, hand, camera, estop):
        require(not self.done.is_set() and self.site is None, "SESSION_CLOSED_OR_BUSY")
        from tongyuan_rua.platforms.unitree_g1.model import DRIVES
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
        from g1_measured import Sensors

        self.site = Sensors(self.cfg)

        def fail(reason="ESTOP"):
            if not self.done.is_set():
                if len(self.alerts) >= 32:
                    self.alerts.clear()
                self.alerts[str(reason)] = time.monotonic()
                estop(str(reason))

        def guard(fn):
            def call(*args, **kw):
                if self.done.is_set():
                    return
                try:
                    fn(*args, **kw)
                except Exception as exc:
                    fail(exc)

            return call

        def record(key, stamp, result):
            require(result is True, "REJECTED:" + key)
            with self.lock:
                self.last[key] = stamp

        @guard
        def receive(msg):
            health = self.site.health(msg)
            motors = msg.motor_state[:29]
            require(len(motors) == 29 and health["crc_ok"] is True, "HEALTH")
            require(all(math.isfinite(m.q) and math.isfinite(m.dq) for m in motors), "BAD_POSITION")
            stamp = health["stamp"]
            require(0 <= time.monotonic() - stamp < BODY_FEEDBACK_TIMEOUT, "BODY_AGE")
            if not self.ticks.advance(msg):
                return
            record(
                "body",
                stamp,
                body(
                    msg,
                    **{
                        k: health[k]
                        for k in ("stamp", "standing", "estop", "faults", "temperature_c", "fsm_id")
                    },
                ),
            )

        @guard
        def fingers(side, raw, stamp, drives, pad_n=None):
            require(
                0 <= time.monotonic() - stamp < 0.120 and stamp > self.last.get(side, 0),
                "HAND_STALE",
            )
            require(side in ("left", "right") and set(drives) == set(DRIVES), "DRIVES")
            axes = [drives[k] for k in DRIVES]
            fields = {k: [a[k] for a in axes] for k in ("q", "dq")}
            if all("current_a" in a for a in axes):
                fields["current_a"] = [a["current_a"] for a in axes]
            if self.cfg["calibrated_pad_force"] is True and pad_n is not None:
                fields["pad_n"] = pad_n
            record(side, stamp, hand(side, raw=raw, stamp=stamp, **fields))

        @guard
        def image(name, **kw):
            stamp = kw["stamp"]
            if kw.get("split") in ("rgb", "depth"):
                require(0 <= time.monotonic()-stamp < .120, "FRAME_STALE")
                record(name, stamp, camera(name, **kw))
                return
            require(
                0 <= time.monotonic() - stamp < 0.120 and stamp > self.last.get(name, 0),
                "FRAME_STALE",
            )
            require(
                abs(kw.get("tf_stamp", stamp) - stamp) <= 0.020
                and abs(kw["depth_stamp"] - stamp) <= 0.010,
                "IMAGE_SKEW",
            )
            record(name, stamp, camera(name, **kw))

        required = {"body", *self.cfg.get("cameras", {})}
        if self.cfg["end_effector"] == "brainco_revo2":
            required.update(("left", "right"))

        def watch():
            start = time.monotonic()
            reported = set()
            while not self.done.wait(0.01):
                with self.lock:
                    now = time.monotonic()
                    stale = [
                        k
                        for k in required
                        if (now - self.last[k] >= channel_timeout(k) if k in self.last else now - start >= 5)
                    ]
                for key in set(stale) - reported:
                    fail("STALE:" + key)
                reported = set(stale)

        try:
            ChannelFactoryInitialize(self.site.domain, self.site.interface)
            self.reader = ChannelSubscriber("rt/lowstate", LowState_)

            self.reader.Init(receive, 32)
            self.site.start_streams(fingers, image, fail)
            threading.Thread(target=watch, daemon=True).start()
        except BaseException:
            self.close()
            raise

    def close(self):
        self.done.set()
        reader, site = self.reader, self.site
        self.reader = self.site = None
        try:
            if reader is not None:
                reader.Close()
        finally:
            if site is not None:
                site.close()
