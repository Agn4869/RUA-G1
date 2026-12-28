"""No DDS or ROS endpoints. Packet, timeout and bridge tests use recording sinks."""

import sys
import time
import threading
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "orin"), str(ROOT / "audit/testdeps")]
from g1_control import Runner, packet, plan, Hand, TOPIC, DRIVES
from g1_measured import Sensors, camera_clock, rectify
from g1_lab import Lab, Data
from tongyuan_g1_site import HardwareIO


class Clock:
    t = 10.0

    def now(self):
        return self.t

    def sleep(self, dt):
        self.t += dt


class Recording:
    def __init__(self, clock, stop=None):
        self.clock, self.stop = clock, stop
        self.frames = []

    def send(self, a, b):
        self.frames.append((self.clock.now(), a, b))
        if self.stop and len(self.frames) == 110:
            self.stop.set()


def body(now):
    return dict(
        q=[0.0] * 29,
        dq=[0.0] * 29,
        temperature_c=[26.0] * 29,
        mode_pr=0,
        stamp=now,
        faults=[0] * 29,
        rpy=[0.0, 0.0, 0.0],
        standing=None,
        fsm_id=None,
    )


class Limits:
    drives = {"left": [1.0] * 6, "right": [1.0] * 6}

    def validate(self, q):
        if max(map(abs, q)) > 1:
            raise ValueError("JOINT_LIMIT")


ARM = dict(kind="arm", delta={"left": [0.12] + [0.0] * 6, "right": [0.0] * 6 + [-0.1]})
HAND = dict(kind="hand", side="left", opening=0.0)


class LabTests(unittest.TestCase):
    def test_no_monitor_any_posture(self):
        cfg = yaml.safe_load((ROOT / "orin/g1_site_template.yaml").read_bytes())
        for f in ("g1_measured.py", "tongyuan_g1_site/__init__.py", "../run_orin_container.sh"):
            text = (ROOT / "orin" / f).read_text(encoding="utf8")
            self.assertNotIn("health.sock", text)
            self.assertNotIn("monitor_uid", text)
        site = Sensors.__new__(Sensors)
        site.crc = NS(Crc=lambda msg: msg.crc)
        msg = NS(
            motor_state=[NS(q=0.0, dq=0.0, temperature=[28, 30], motorstate=0)] * 29,
            crc=123,
            tick=4,
            mode_pr=1,
            imu_state=NS(rpy=[0.5, 0.3, 0.1]),
        )
        h = site.health(msg)
        self.assertIsNone(h["standing"])
        self.assertIsNone(h["fsm_id"])
        data = Data()
        data.body_cb(msg, **h)
        self.assertEqual(len(data.state()["body"]["q"]), 29)
        with self.assertRaisesRegex(ValueError, "BODY_FAULT"):
            plan(ARM, data.body, {}, None, time.monotonic())

    def test_d435i(self):
        rs = NS(
            timestamp_domain=NS(global_time=1),
            distortion=NS(brown_conrady=1, modified_brown_conrady=2),
        )
        frame = NS(get_frame_timestamp_domain=lambda: 0)
        with self.assertWarns(RuntimeWarning):
            self.assertEqual(camera_clock(frame, rs, 10.0), (10.0, "arrival"))
        intr = NS(
            fx=40.0,
            fy=40.0,
            ppx=16.0,
            ppy=12.0,
            width=32,
            height=24,
            model=1,
            coeffs=[0.1, 0.0, 0.0, 0.0, 0.0],
        )
        with self.assertWarns(RuntimeWarning):
            rgb, dep, K, method = rectify(
                np.zeros((24, 32, 3), np.uint8), np.ones((24, 32), np.float32), intr, rs
            )
        self.assertEqual(method, "opencv_brown")
        self.assertEqual(rgb.shape[:2], dep.shape)

    def test_only_upper_and_weight(self):
        self.assertEqual(TOPIC, "rt/arm_sdk")
        msg = NS(motor_cmd=[NS() for i in range(35)])
        packet(lambda: msg, NS(Crc=lambda m: 123), list(range(17)), 0.25)
        self.assertEqual([i for i, m in enumerate(msg.motor_cmd) if vars(m)], list(range(12, 30)))
        self.assertEqual(vars(msg.motor_cmd[29]), {"q": 0.25})
        self.assertEqual(msg.motor_cmd[28].q, 16)
        self.assertEqual(msg.crc, 123)

    def test_limits(self):
        b = body(10.0)
        for req in [
            dict(kind="arm", delta={"left": [0.501] * 7}),
            dict(kind="arm", delta={"leg": [0.01] * 7}),
            dict(kind="arm", delta={"right": [float("nan")] * 7}),
            dict(HAND, opening=1.1),
        ]:
            with self.assertRaises(ValueError):
                plan(req, b, {}, Limits(), 10.0)
        for bad in [
            dict(rpy=[0.17, 0.0, 0.0]),
            dict(stamp=8.9),
            dict(estop=True),
            dict(dq=[7.501] * 29),
            dict(faults=[1] * 29),
        ]:
            with self.assertRaises(ValueError):
                plan(ARM, dict(b, **bad), {}, Limits(), 10.0)
        b["q"][15] = 0.98
        with self.assertRaisesRegex(ValueError, "JOINT_LIMIT"):
            plan(ARM, b, {}, Limits(), 10.0)

    def simulate(self, kind, interrupt=False, drop=False, disconnect=False):
        clock = Clock()
        stop = threading.Event()
        output = Recording(clock, stop if interrupt else None)

        def read():
            b = body(10.0 if disconnect else clock.now())
            h = dict(left=dict(q=[0.0] * 6, dq=[0.0] * 6, stamp=clock.now()))
            if output.frames:
                _, a, x = output.frames[-1]
                if kind == "arm":
                    b["q"][12:] = a
                else:
                    h["left"]["q"] = x
            return b, h

        runner = Runner(read, output, output, clock.now, clock.sleep)
        action = ARM if kind == "arm" else HAND
        p = plan(action, *read(), Limits(), clock.now())
        run = lambda: runner.run(p, stop, (lambda: 10.0) if drop else clock.now)
        if interrupt or drop or disconnect:
            with self.assertRaisesRegex(ValueError, "STOP_OR_TIMEOUT|BODY_TIMEOUT"):
                run()
        else:
            run()
        return output.frames

    def test_arm_rate_and_exit(self):
        frames = self.simulate("arm")
        self.assertEqual(frames[-1][2], 0.0)
        self.assertEqual(max(w for t, q, w in frames), 1.0)
        self.assertAlmostEqual(max(q[3] for t,q,w in frames), 0.12)
        self.assertAlmostEqual(frames[-1][1][3], 0.0)
        for (a, x, _), (b, y, _) in zip(frames, frames[1:]):
            self.assertLessEqual(max(abs(i - j) for i, j in zip(x, y)), 0.4 * (b - a) + 1e-9)

    def test_stop_and_stale_release(self):
        for cause in ("interrupt", "drop", "disconnect"):
            frames = self.simulate("arm", **{cause: True})
            self.assertEqual(frames[-1][2], 0.0)
            self.assertTrue(all(q == frames[-1][1] for t, q, w in frames[-20:]))
            self.assertTrue(all(a[2] > b[2] for a, b in zip(frames[-21:], frames[-20:])))

    def test_hand_rate(self):
        frames = self.simulate("hand")
        self.assertEqual(frames[-1][2], [0.5] * 6)
        for (a, side, x), (b, _, y) in zip(frames, frames[1:]):
            self.assertEqual(side, "left")
            self.assertLessEqual(max(abs(i - j) for i, j in zip(x, y)), 0.6 * (b - a) + 1e-9)

    def test_dry_run_never_dispatches(self):
        data = Data()
        data.body = body(time.monotonic())
        lab = Lab(data, Limits())
        preview = lab.rpc("step", dict(action=ARM), False)
        self.assertTrue(preview["dry_run"])
        self.assertIsNone(lab.worker)
        with self.assertRaises(ValueError):
            lab.rpc("step", dict(action=ARM, dry_run=False), False)
        lab.rpc("stop", {}, False)
        self.assertTrue(lab.stop.is_set())
