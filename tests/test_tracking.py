import math
import threading
import unittest
from test_lab import body, Clock, Recording, Limits
from g1_control import plan, Runner


class TrackingTests(unittest.TestCase):
    def test_stationary_feedback(self):
        clock=Clock()
        sink=Recording(clock)
        def read():
            b=body(clock.now())
            b["tick"]=len(sink.frames)
            b["q"][23]=math.radians(-12.37)
            return b,{}
        a=dict(kind="arm",delta=dict(right=[0,math.radians(-13.),0,0,0,0,0]))
        p=plan(a,*read(),Limits(),clock.now())
        r=Runner(read,sink,None,clock.now,clock.sleep)
        with self.assertRaisesRegex(ValueError,"TRACKING"):
            r.run(p,threading.Event(),clock.now)
        t=r.tracking
        self.assertEqual((t["axis"],t["phase"],t["weight"]),(23,"settle",1.0))
        self.assertAlmostEqual(t["actual"],p["start"][11])
        self.assertGreater(t["error"],.06)
        self.assertEqual(t["command"],t["target"])
        self.assertEqual(t["command"],r.trace[-1]["cmd_rad"][11])
        self.assertEqual(sink.frames[-1][-1],0.0)
        self.assertEqual(r.trace[0]["weight"],0.0)

    def test_transient_lag_only_logged(self):
        clock=Clock()
        sink=Recording(clock)
        def read():
            b=body(clock.now())
            if sink.frames:
                b["q"][12:]=sink.frames[-1][1]
                if len(sink.frames)==20:
                    b["q"][16]+=.18
                if len(sink.frames)==110:
                    b["q"][23]+=.23
            return b,{}
        p=plan(dict(kind="arm",delta=dict(right=[0,.12,0,0,0,0,0])),*read(),Limits(),clock.now())
        r=Runner(read,sink,None,clock.now,clock.sleep)
        r.run(p,threading.Event(),clock.now)
        self.assertEqual((r.tracking["axis"],r.tracking["phase"]),(23,"motion"))
        self.assertAlmostEqual(r.tracking["error"],.23)
        self.assertEqual(sink.frames[-1][-1],0.)
