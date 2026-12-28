import time
import unittest
from test_lab import ARM, Limits, body, Clock, Recording
from g1_control import guard, plan, BodySpeedError
from g1_lab import Lab, Data


class SpeedGuard(unittest.TestCase):
    def test_independent_thresholds(self):
        b = body(10)
        b["dq"][4] = -1.5
        self.assertEqual(plan(ARM,b,{},Limits(),10)["speed"], .4)
        b["dq"][5] = 1.5001
        b["dq"][23] = -1.71
        with self.assertRaises(BodySpeedError) as ctx:
            guard(b,10,"motion")
        self.assertEqual(ctx.exception.sample["axes"], [23])
        self.assertEqual(ctx.exception.sample["peak"], 1.71)
        self.assertEqual(ctx.exception.sample["axis"], 23)
        b["dq"][2] = float("nan")
        with self.assertRaisesRegex(ValueError,"VECTOR"):
            guard(b,10)

    def test_all_phases_joint_limits(self):
        active = ("takeover","motion","settle","holding","return","handoff","freeze","fault_handoff")
        for phase in active + ("preflight","before_start","walking","after_stop","reset","hand","idle"):
            with self.subTest(phase=phase):
                b = body(10)
                b["dq"][9] = 1.6941
                self.assertEqual(guard(b,10,phase)["limit"],7.5)
                b["dq"] = [-7.5]*12 + [1.5 if phase in active else 7.5]*17
                guard(b,10,phase)
                for axis in range(29):
                    value = b["dq"][axis]
                    b["dq"][axis] = value * 1.0001
                    with self.assertRaises(BodySpeedError) as caught:
                        guard(b,10,phase)
                    self.assertEqual(caught.exception.sample["axes"],[axis])
                    self.assertEqual(caught.exception.sample["limit"],abs(value))
                    b["dq"][axis] = value

    def test_waist_balance_before_and_during_arm_control(self):
        b = body(10)
        b["dq"][13] = 2.5843138694763184
        self.assertEqual(guard(b,10,"walking")["limit"],7.5)
        plan(ARM,b,{},Limits(),10)
        with self.assertRaises(BodySpeedError) as ctx:
            plan(ARM,b,{},Limits(),10,held=b["q"][12:])
        self.assertEqual(ctx.exception.sample["axis"],13)
        self.assertEqual(ctx.exception.sample["limit"],1.5)

    def test_trip_release_and_manual_reset(self):
        data = Data()
        clock = Clock()
        out = Recording(clock)
        lab = Lab(data, Limits(), arm=out)
        def read():
            b = body(clock.now())
            b["tick"] = 77
            if len(out.frames)>=4:
                b["dq"][23] = -1.77
            return b, {}
        lab.runner.read = read
        lab.runner.clock, lab.runner.sleep = clock.now, clock.sleep
        lab.last_beat = clock.now()
        lab.job = "fake"
        lab.execute(plan(ARM, body(10), {}, Limits(), 10))
        state = lab.rpc("state",{},False)
        self.assertEqual(state["last_error"],"BODY_SPEED")
        self.assertTrue(state["latched"])
        self.assertEqual(state["speed_peak"],dict(axis=23,dq=-1.77,peak=1.77,limit=1.5,
                                                axes=[23],tick=77,phase="takeover"))
        self.assertEqual(out.frames[-1][-1],0)
        n=len(out.frames)
        req=dict(lock_id=state["lock_id"])
        data.body = body(time.monotonic())
        with self.assertRaises(ValueError):
            lab.rpc("reset",req,False)
        lab.job="busy"
        with self.assertRaises(ValueError):
            lab.rpc("reset",req,True)
        lab.job=None
        lab.halt()
        req = {}  # No lock id or extra handshake required.
        data.body["dq"][0]=7.501
        with self.assertRaises(BodySpeedError):
            lab.rpc("reset",req,True)
        self.assertTrue(lab.stop.is_set())
        data.body=body(time.monotonic())
        lab.pending=("ticket",ARM,time.monotonic())
        lab.rpc("reset",req,True)
        self.assertFalse(lab.stop.is_set())
        self.assertEqual(lab.pending,(None,None,0))
        self.assertEqual(n,len(out.frames))
        self.assertIsNone(lab.worker)
