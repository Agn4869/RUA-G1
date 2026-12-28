import unittest
import sys
import time
from pathlib import Path
from types import SimpleNamespace as Obj
from unittest.mock import patch
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "orin"))
from tongyuan_g1_site import HardwareIO, Ticks
from tongyuan_rua.platforms.unitree_g1.site import contract
from tongyuan_rua.platforms.unitree_g1.model import DRIVES
from g1_measured import joint_sample, monotonic_from_wall
import g1_bridge


class Checks(unittest.TestCase):
    def setUp(self):
        self.cfg = yaml.safe_load((ROOT / "orin/g1_site_template.yaml").read_bytes())

    def test_sensor_deadlines(self):
        from tongyuan_g1_site import BODY_FEEDBACK_TIMEOUT, channel_timeout
        from g1_control import ROUTE_BODY_TIMEOUT
        self.assertEqual(channel_timeout("body"),ROUTE_BODY_TIMEOUT)
        self.assertEqual(BODY_FEEDBACK_TIMEOUT,.5)
        for key in ("head","left","right"):
            self.assertEqual(channel_timeout(key),.12)

    def test_contract(self):
        io = HardwareIO(self.cfg)
        contract(io, {"subscribe": 4, "close": 0})
        self.assertFalse(io.writable or io.validated or hasattr(io, "publish_guarded"))
        io.close()
        io.close()

    def test_switches(self):
        for key in ("commissioned_site", "enable_motion", "enable_loco", "enable_posture"):
            self.assertIs(self.cfg[key], False)
            with self.assertRaises(ValueError):
                HardwareIO(dict(self.cfg, **{key: True}))
        with self.assertRaises(ValueError):
            HardwareIO(dict(self.cfg, mode="motion"))

    def test_ticks(self):
        stats = Ticks()
        msg = Obj(tick=4, motor_state=[Obj(q=0.0, dq=0.0)] * 29)
        self.assertTrue(stats.advance(msg))
        self.assertFalse(stats.advance(msg))
        msg.motor_state[0].dq = 0.02
        self.assertFalse(stats.advance(msg))
        self.assertEqual(stats.counts["same_changed"], 1)
        msg.tick = 5
        self.assertTrue(stats.advance(msg))
        msg.tick = 2
        with self.assertRaisesRegex(ValueError, "REGRESSION"):
            stats.advance(msg)

    def test_hands(self):
        sec, ns = divmod(time.time_ns(), 10**9)
        msg = Obj(
            header=Obj(stamp=Obj(sec=sec, nanosec=ns)),
            name=list(reversed(DRIVES)),
            position=list(range(6)),
            velocity=list(range(6)),
        )
        names = dict(zip(DRIVES, DRIVES))
        self.assertEqual(joint_sample(msg, names)[2][DRIVES[0]]["q"], 5)
        msg.velocity = []
        with self.assertRaises(ValueError):
            joint_sample(msg, names)

    def test_clock(self):
        for t in [time.time() - 1, time.time() + 1]:
            with self.assertRaises(ValueError):
                monotonic_from_wall(t)

    def test_callback_isolation(self):
        import g1_measured

        site = Obj(
            domain=0,
            interface="test",
            start_health=lambda f: None,
            start_streams=lambda *args: None,
            close=lambda: None,
        )

        class Sub:
            def __init__(self, topic, cls):
                assert topic == "rt/lowstate"

            def Init(self, cb, n):
                self.receive = cb

            def Close(self):
                pass

        modules = {
            "unitree_sdk2py.core.channel": Obj(
                ChannelFactoryInitialize=lambda *a: None, ChannelSubscriber=Sub
            ),
            "unitree_sdk2py.idl.unitree_hg.msg.dds_": Obj(LowState_=object),
        }
        errors = []
        with patch.dict(sys.modules, modules), patch.object(g1_measured, "Sensors", lambda c: site):
            io = HardwareIO(self.cfg)
            self.addCleanup(io.close)
            io.subscribe(None, None, None, errors.append)
            site.health = lambda msg: dict(crc_ok=False)
            io.reader.receive(Obj(motor_state=[None] * 29, mode_pr=0))
            self.assertEqual(errors, ["HEALTH"])
            self.assertFalse(io.done.is_set())
            self.assertIn("HEALTH", io.alerts)
            self.assertNotIn("body", io.last)
