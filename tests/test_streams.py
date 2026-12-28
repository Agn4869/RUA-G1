"""HardwareIO callback contract, isolated from robot network and all real devices."""

import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest.mock import patch
import time
import yaml
import threading

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "orin"))
from tongyuan_g1_site import HardwareIO
from tongyuan_rua.platforms.unitree_g1.model import DRIVES


class CallbackTests(unittest.TestCase):
    def setUp(self):
        cfg = yaml.safe_load((ROOT / "orin/g1_site_template.yaml").read_bytes())
        self.io = HardwareIO(cfg)
        self.addCleanup(self.io.close)
        self.events = []
        self.errors = []
        self.trip = threading.Event()

        class Sub:
            def __init__(self, topic, cls):
                if topic != "rt/lowstate":
                    raise ValueError(topic)

            def Init(self, fn, queue):
                self.receive = fn

            def Close(self):
                pass

        def streams(hand, camera, fault):
            self.hand, self.camera = hand, camera

        site = Obj(
            domain=0,
            interface="test",
            start_health=lambda f: None,
            start_streams=streams,
            close=lambda: None,
            health=lambda msg: msg.health,
        )
        modules = {
            "unitree_sdk2py.core.channel": Obj(
                ChannelFactoryInitialize=lambda *a: None, ChannelSubscriber=Sub
            ),
            "unitree_sdk2py.idl.unitree_hg.msg.dds_": Obj(LowState_=object),
        }

        def record(key, **kwargs):
            self.events.append((key, kwargs))
            return bool(kwargs.get("stamp"))

        def fail(reason):
            self.errors.append(reason)
            self.trip.set()

        with patch.dict(sys.modules, modules), patch("g1_measured.Sensors", lambda c: site):
            self.io.subscribe(record, record, record, fail)

    def test_tick_does_not_renew(self):
        stamp = time.monotonic()
        msg = Obj(
            tick=10,
            mode_pr=0,
            imu_state=Obj(rpy=[0.0] * 3),
            motor_state=[Obj(q=0.0, dq=0.0, motorstate=0) for _ in range(29)],
            health=dict(
                crc_ok=True,
                standing=True,
                estop=False,
                fsm_id=501,
                faults=[0] * 29,
                temperature_c=[20.0] * 29,
                stamp=stamp,
            ),
        )
        self.io.reader.receive(msg)
        msg.motor_state[8].dq = 0.01
        msg.health["stamp"] = time.monotonic()
        self.io.reader.receive(msg)
        self.assertEqual(len(self.events), 1)
        self.assertEqual(self.io.ticks.counts["same_changed"], 1)
        self.assertEqual(self.io.last["body"], stamp)
        self.assertTrue(self.trip.wait(1))
        self.assertEqual(self.errors, ["STALE:body"])

    def test_hands_order_and_optional_fields(self):
        axes = {
            name: dict(q=i / 100, dq=0.0, current_a=0.01)
            for i, name in reversed(list(enumerate(DRIVES)))
        }
        for side in ("left", "right"):
            self.hand(side, 1, time.monotonic(), axes, pad_n=[1] * 5)
        self.assertEqual([k for k, v in self.events], ["left", "right"])
        for _, fields in self.events:
            self.assertEqual(fields["q"], [i / 100 for i in range(6)])
            self.assertEqual(fields["current_a"], [0.01] * 6)
            self.assertNotIn("pad_n", fields)
        self.assertTrue(self.trip.wait(1))
        self.assertIn("STALE:", self.errors[0])

    def test_camera_freeze(self):
        stamp = time.monotonic()
        self.camera("head", stamp=stamp, tf_stamp=stamp, depth_stamp=stamp)
        self.assertTrue(self.trip.wait(1))
        self.assertEqual(self.errors, ["STALE:head"])
        self.camera("head", stamp=stamp, tf_stamp=stamp, depth_stamp=stamp)
        self.assertEqual(len(self.events), 1)

    def test_camera_skew(self):
        stamp = time.monotonic()
        self.camera("head", stamp=stamp, tf_stamp=stamp - 0.021, depth_stamp=stamp)
        self.assertEqual(self.errors, ["IMAGE_SKEW"])
        self.assertFalse(self.events)
