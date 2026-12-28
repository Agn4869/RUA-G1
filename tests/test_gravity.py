"""No SDK, network or actuators. Fake 100 Hz clock and recording publisher."""
import math
import threading
import unittest
from types import SimpleNamespace as NS
import numpy as np
from test_lab import ROOT, ARM, Clock, Limits, body
from g1_control import UpperGravity, Arm, Runner, packet, TORQUE_CAP, plan

MODEL = ROOT/"assets/walk/g1_29dof_rev_1_0.urdf"


def pose(pitch):
    q = [0.]*29
    q[15] = q[22] = pitch
    q[18] = q[25] = math.pi/2
    return q


def factory():
    return NS(motor_cmd=[NS() for _ in range(35)])


CRC = NS(Crc=lambda msg: 1)


class GravityTests(unittest.TestCase):
    def test_split(self):
        from g1_lab import make_gravity,gravity_settings
        q=pose(-math.pi/2)
        old=make_gravity(dict(gravity_gain=.5,gravity_waist_gain=.5),MODEL,5)
        g=make_gravity(dict(gravity_arm_gain=.5,gravity_waist_gain=0),MODEL,5)
        self.assertNotEqual(old.torque(q)[2],0)
        self.assertEqual(make_gravity({},MODEL,5).torque(q),g.torque(q))
        self.assertEqual(make_gravity(dict(gravity_gain=.5),MODEL,5).torque(q),g.torque(q))
        self.assertIsNone(make_gravity(dict(gravity_arm_gain=0),MODEL,5))
        self.assertEqual(g.torque(q)[:3],[0]*3)
        self.assertEqual(g.torque(q)[3:],old.torque(q)[3:])
        self.assertEqual(gravity_settings(NS(gravity=g)),dict(gravity_gain=.5,
                         gravity_arm_gain=.5,gravity_waist_gain=0))
        for field in ("gravity_arm_gain","gravity_waist_gain"):
            with self.assertRaises(ValueError):
                make_gravity({field:1.01},MODEL,5)
        with self.assertRaises(ValueError):
            make_gravity(dict(gravity_arm_gain=.5),MODEL,4)

    def test_after_release(self):
        from g1_lab import post_release
        clock=Clock()
        cancel=threading.Event()
        def read():
            b=body(clock.now())
            b["rpy"][0]=.025
            b["dq"][0]=.17
            return b,{}
        record=post_release(read,clock.now(),cancel,clock.now,clock.sleep)
        self.assertEqual(record["status"],"complete")
        self.assertEqual(record["duration_s"],5)
        self.assertGreaterEqual(len(record["samples"]),499)
        self.assertEqual(record["samples"][-1]["imu_rpy_rad"][0],.025)
        self.assertEqual(record["samples"][0]["dq29_rad_s"][0],.17)
        cancel.set()
        self.assertEqual(post_release(read,clock.now(),cancel,clock.now,clock.sleep)["samples"],[])

    def test_direction(self):
        g = UpperGravity(MODEL,1)
        down = g.torque(pose(0))
        up = g.torque(pose(-math.pi/2))
        for i in (3,10):
            self.assertLess(abs(down[i]),.2)
            self.assertAlmostEqual(up[i],-6.13975,places=4)
            self.assertAlmostEqual(up[i+3],-1.79777,places=4)
        self.assertAlmostEqual(up[4],-up[11],places=5)
        self.assertAlmostEqual(up[2],-13.2034,places=4)
        self.assertEqual(up[0],0)
        for gain in (0.,.5,.8):
            np.testing.assert_allclose(UpperGravity(MODEL,gain).torque(pose(-math.pi/2)),np.array(up)*gain)

    def test_caps_slots_and_invalid(self):
        for gain in (-1,1.01,float("nan"),True):
            with self.assertRaisesRegex(ValueError,"GRAVITY_GAIN"):
                UpperGravity(MODEL,gain)
        with self.assertRaisesRegex(ValueError,"GRAVITY_MODEL"):
            UpperGravity(__file__,.5)
        for w in (1,.7,0):
            msg = packet(factory,CRC,[0.]*17,w,[1000.,-1000.]*8+[1000.])
            for i,m in enumerate(msg.motor_cmd):
                if 12<=i<=28:
                    self.assertEqual(m.tau,(-1)**i*w*TORQUE_CAP[i-12])
                elif i==29:
                    self.assertEqual(vars(m),{"q":w})
                else:
                    self.assertFalse(vars(m))

    def test_sensor_and_fault_ramp(self):
        clock = Clock()
        arm = Arm.__new__(Arm)
        arm.gravity = UpperGravity(MODEL,.5)
        frames = []
        def record(msg, **kw):
            m = msg.motor_cmd
            frames.append((clock.now(),m[29].q,[x.tau for x in m[12:29]]))
            return True
        arm.pub,arm.factory,arm.crc = NS(Write=record),factory,CRC
        def read():
            b = body(clock.now())
            b["mode_machine"] = 5
            if len(frames)>=50:
                b["q"][15] = -.04
            if len(frames)>=110:
                b["dq"][15] = 1.7
            return b,{}
        runner = Runner(read,arm,None,clock.now,clock.sleep)
        action = plan(ARM,*read(),Limits(),clock.now())
        with self.assertRaisesRegex(ValueError,"BODY_SPEED"):
            runner.run(action,threading.Event(),clock.now)
        self.assertEqual(len(arm.writes),len(frames))
        for write, (_,weight,torques) in zip(arm.writes,frames):
            self.assertEqual(write["tau_nm"],torques)
            self.assertEqual(write["weight"],weight)
        for row in runner.trace:
            self.assertEqual(len(row["imu_rpy_rad"]),3)
            self.assertEqual(len(row["q29_rad"]),29)
            self.assertEqual(len(row["dq29_rad_s"]),29)
        self.assertAlmostEqual(frames[-1][0]-frames[109][0],4.,delta=.025)
        self.assertEqual(frames[-1][1:],(0.,[0.]*17))
        self.assertTrue(all(a[1]>=b[1] for a,b in zip(frames[109:],frames[110:])))
        initial = np.array(arm.gravity.torque([0.]*29))
        final = np.array(arm.gravity.torque(read()[0]["q"]))
        self.assertNotAlmostEqual(initial[3],final[3])
        for i,(_,w,torques) in enumerate(frames):
            np.testing.assert_allclose(torques,w*(initial if i<50 else final),atol=1e-10)

