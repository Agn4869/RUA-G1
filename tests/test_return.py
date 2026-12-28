"""Check command and hand-back sequencing without any SDK or hardware."""
import threading
import unittest
from test_lab import body, Limits, Clock, Recording
from g1_control import plan, Runner, RETURN_SPEED, HANDOFF_TIME
from g1_lab import HoldSession


class ReturnTests(unittest.TestCase):
    def simulate(self, fault=None, manual=False):
        clock = Clock()
        out = Recording(clock)
        stop = threading.Event()
        session = HoldSession(threading.Lock()) if manual else None
        start = -.225
        failure = []
        def read():
            b = body(clock.now())
            b['q'][23] = start
            if out.frames:
                b['q'][12:] = out.frames[-1][1]
            if session and session.ready():
                session.release.set()
            event = runner.return_status
            if event and fault and event['phase'] == fault[0] and event["progress"] >= .4:
                if not failure:
                    failure.append(len(out.frames))
                if fault[1]=="stop":
                    stop.set()
                elif fault[1]=="stale":
                    b['stamp'] -= 3
                elif fault[1]=="tracking":
                    b['q'][23] += .21
            return b,{}
        runner = Runner(read,out,None,clock.now,clock.sleep)
        def beat():
            return clock.now()-3.01 if failure and fault[1]=="network" else clock.now()
        p=plan(dict(kind="arm",delta=dict(right=[0,-.23,0,0,0,0,0])),
               *read(),Limits(),clock.now())
        if fault:
            with self.assertRaisesRegex(ValueError,{"stale":"BODY_TIMEOUT","tracking":"TRACKING",
                    "network":"STOP_OR_TIMEOUT","stop":"STOP_OR_TIMEOUT"}[fault[1]]):
                runner.run(p,stop,beat,session)
            self.assertTrue(failure)
            k=failure[0]
            if fault[1]=="network":
                self.assertAlmostEqual(out.frames[-1][0]-out.frames[k][0],7.,delta=.02)
                self.assertTrue(all(w==out.frames[k-1][2] for _,_,w in out.frames[k:k+300]))
                self.assertTrue(all(a[2]>=b[2] for a,b in zip(out.frames[k-1:],out.frames[k:])))
            else:
                if fault[1]!="stop":
                    self.assertAlmostEqual(out.frames[-1][0]-out.frames[k][0],4.,delta=.02)
                    self.assertTrue(all(a[2]>=b[2] for a,b in zip(out.frames[k-1:],out.frames[k:])))
                    k += 1
                else:
                    self.assertEqual(len(out.frames)-k,20)
                self.assertTrue(all(a[2]>b[2] for a,b in zip(out.frames[k-1:],out.frames[k:])))
            self.assertTrue(all(q==out.frames[k-1][1] for t,q,w in out.frames[k:]))

        else:
            frames=out.frames
            runner.run(p,stop,beat,session)
            low=min(range(len(frames)),key=lambda i:frames[i][1][11])
            self.assertAlmostEqual(frames[low][1][11],start-.23)
            fading=next(i for i in range(low,len(frames)) if frames[i][2]<1.)
            self.assertTrue(all(q==p['start'] for t,q,w in frames[fading:]))
            self.assertGreaterEqual(frames[-1][0]-frames[fading-1][0], HANDOFF_TIME-1e-6)
            for (ta,qa,wa),(tb,qb,wb) in zip(frames[low:],frames[low+1:]):
                self.assertGreaterEqual(qb[11]-qa[11],-1e-10)
                self.assertLessEqual(abs(qb[11]-qa[11]),RETURN_SPEED*(tb-ta)+1e-9)
                self.assertLessEqual(wb,wa+1e-10)
        self.assertEqual(out.frames[-1][2],0)
        self.assertIsNone(runner.return_status)

    def test_normal(self):
        for manual in (False,True):
            self.simulate(manual=manual)

    def test_interruptions(self):
        for phase in ("return","handoff"):
            for error in ("stop","network","tracking","stale"):
                with self.subTest(phase=phase,error=error):
                    self.simulate((phase,error),manual=True)
