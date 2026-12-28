"""No SDK writers. Recorded positions follow the previous command."""
import threading
import unittest
import time
from test_lab import body, Limits, Clock, Recording, ARM
from g1_control import Runner, plan
from g1_lab import Data, Lab, HoldSession


class HoldTests(unittest.TestCase):
    def exercise(self, ending):
        clock = Clock()
        out = Recording(clock)
        session = HoldSession(threading.Lock())
        stop = threading.Event()
        seen = []
        def read():
            b = body(clock.now())
            if out.frames:
                b['q'][12:] = out.frames[-1][1]
            if session.ready():
                seen.append(clock.now())
                if len(seen) == 10:
                    if ending == 'release':
                        session.release.set()
                    elif ending == 'estop':
                        stop.set()
                if len(seen) >= 10:
                    if ending == 'tracking':
                        b['q'][23] += .21
                    if ending == 'stale':
                        b['stamp'] -= 2
                    if ending == 'speed':
                        b['dq'][12] = 1.6
                    if ending == 'tilt':
                        b['rpy'][0] = .2
                if clock.now()-seen[0]>10.1:
                    raise AssertionError("hold never exited")
            b['dq'][9] = 1.6941
            return b, {}
        def beat():
            return seen[0] if seen and ending=='disconnect' else clock.now()
        r = Runner(read,out,None,clock.now,clock.sleep)
        p = plan(ARM,*read(),Limits(),clock.now())
        if ending == 'release':
            r.run(p,stop,beat,session)
        else:
            errors=dict(tilt="TILT",speed="BODY_SPEED",stale="BODY_TIMEOUT",tracking="TRACKING",
                        disconnect="STOP_OR_TIMEOUT",estop="STOP_OR_TIMEOUT")
            with self.assertRaisesRegex(ValueError,errors[ending]):
                r.run(p,stop,beat,session)
        if ending=="disconnect":
            elapsed=[(t-seen[0],q,w) for t,q,w in out.frames if t>=seen[0]]
            self.assertAlmostEqual(elapsed[-1][0],10.,delta=.04)
            self.assertTrue(all(q==p["target"] for t,q,w in elapsed))
            self.assertTrue(all(w==1. for t,q,w in elapsed if t<6.))
            self.assertAlmostEqual(next(w for t,q,w in elapsed if t>=8.),.5,delta=.015)
        self.assertGreaterEqual(len(seen),10)
        self.assertEqual(out.frames[-1][2],0)
        final = p["start"] if ending == "release" else p["target"]
        self.assertTrue(all(q==final for t,q,w in out.frames[-20:]))
        self.assertTrue(all(x[2]>y[2] for x,y in zip(out.frames[-21:],out.frames[-20:])))

    def test_hold_exits(self):
        for ending in ("release","estop","disconnect","tracking","stale","speed","tilt"):
            with self.subTest(ending=ending):
                self.exercise(ending)

    def test_session(self):
        data = Data()
        out = Recording(type("C",(),{"now":staticmethod(time.monotonic)})())
        def read():
            b=body(time.monotonic())
            if out.frames:
                b['q'][12:] = out.frames[-1][1]
            return b,{}
        data.read=read
        lab=Lab(data,Limits(),arm=out)
        action=dict(kind="arm",hold=True,delta=dict(right=[0,.07,0,0,0,0,0]))
        def submit(**kw):
            args=dict(action=action,**kw)
            ticket=lab.rpc("step",args,True)["ticket"]
            return lab.rpc("step",dict(args,dry_run=False,ticket=ticket),True)
        job=submit()["job"]
        def wait(revision):
            until=time.monotonic()+4
            while time.monotonic()<until:
                reply=lab.rpc('beat',dict(job=job),True)
                if reply['holding_revision']==revision:
                    return
                self.assertTrue(reply["busy"],reply)
                time.sleep(.03)
            self.fail("No arrival")
        try:
            wait(1)
            self.assertTrue(lab.rpc("state",{},False)["holding"])
            for valid,who in [(False,job),(True,'other')]:
                with self.assertRaises(ValueError):
                    lab.rpc("release",dict(job=who),valid)
                with self.assertRaises(ValueError):
                    lab.rpc("step",dict(job=who,action=action),valid)
            idx=len(out.frames)
            self.assertEqual(submit(job=job)["job"],job)
            wait(2)
            self.assertAlmostEqual(out.frames[-1][1][11],.14)
            self.assertTrue(all(w==1. for t,q,w in out.frames[idx:]))
            lab.rpc("release",dict(job=job),True)
            phases=set()
            end=time.monotonic()+9
            while lab.job and time.monotonic()<end:
                lab.rpc('beat',dict(job=job),True)
                status=lab.rpc("state",{},False)["return_status"]
                if status: phases.add(status["phase"])
                time.sleep(.04)
            lab.worker.join(1)
            self.assertEqual(phases, {"return","handoff"})
            self.assertAlmostEqual(out.frames[-1][1][11],0)
            self.assertIsNone(lab.job)
            self.assertEqual(out.frames[-1][2],0)
            self.assertFalse(lab.stop.is_set())
            with self.assertRaises(ValueError):
                submit(job=job)
        finally:
            lab.halt()
            lab.worker.join(2)
