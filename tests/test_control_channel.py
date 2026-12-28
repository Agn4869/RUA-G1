"""Offline tests only. No DDS, hardware, SSH or model API."""
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch
from test_lab import Clock, Recording, Limits, body
from test_grasp_api import action, scene
from g1_control import plan, Runner
from g1_lab import Lab, Data, make_server
from grasp_execution import assess_arrival
from lab_panel import post, control_worker


class ControlChannelTests(unittest.TestCase):
    def test_single_connection_and_separate_camera_fault(self):
        lab = Lab(Data(), Limits())
        lab.job = lab.challenge = "offline"
        lab.last_beat = time.monotonic()
        with make_server(lab, SimpleNamespace(), "reader", "writer", 0) as server:
            thread = threading.Thread(target=server.serve_forever, args=(.01,), daemon=True)
            thread.start()
            try:
                def run(channel):
                    for i in range(20):
                        reply = post(server.server_port, "reader", "beat", dict(job="offline"),
                                     "writer", .5, channel)
                        self.assertFalse(reply["latched"])
                        if not i:
                            sock = channel.sock
                            self.assertIsNotNone(sock)
                        self.assertIs(sock, channel.sock)
                        lab.fault("STALE:head")
                control_worker(server.server_port, run)
                self.assertEqual(lab.beat_count, 20)
            finally:
                server.shutdown()

    def test_heartbeat_boundary(self):
        from agent.heartbeat import beats, HEARTBEAT_TIMEOUT
        lab=Lab(Data(), Limits())
        self.assertEqual(HEARTBEAT_TIMEOUT,lab.active_timeout)
        lab.job=lab.challenge="test"
        lab.last_beat=10.
        with patch("g1_lab.time.monotonic",return_value=13.):
            self.assertFalse(lab.rpc("beat",dict(job="test"),True)["latched"])
        clock=Clock()
        class Cancel:
            is_set=lambda self:False
            wait=lambda self,t:clock.sleep(t)
        def lost():
            raise TimeoutError
        start=clock.now()
        with self.assertRaisesRegex(ValueError,"HEARTBEAT_TIMEOUT"):
            next(beats(Cancel(),lost,clock=clock.now))
        self.assertAlmostEqual(clock.now()-start,3.25)

    def test_gap_frozen_and_not_rearmed(self):
        lab = Lab(Data(), Limits())
        lab.job = lab.challenge = "test"
        self.assertEqual(lab.active_timeout,3.)
        lab.last_beat = 10.
        with patch("g1_lab.time.monotonic",return_value=13.01):
            self.assertTrue(lab.rpc("beat",dict(job="test"),True)["latched"])
        lab.halt("CLIENT_BEAT_ERROR")
        lab.rpc("beat",dict(job="test"),True)
        self.assertEqual(lab.error,"HEARTBEAT_TIMEOUT")
        self.assertEqual(lab.beat_stats(),dict(count=0,peak_ms=3010.,fault_ms=3010.,limit_ms=3000))
        self.assertEqual(lab.last_beat,10.)

    def test_concurrent_beat_and_first_failure_before_release(self):
        clock = Clock()
        out = Recording(clock)
        lab = Lab(Data(),Limits())
        def read():
            b=body(clock.now())
            if out.frames:
                b["q"][12:]=out.frames[-1][1]
            return b,{}
        def beat():
            clock.sleep(.00001)
            if len(out.frames)>40:
                return clock.now()-3.01
            return clock.now()
        def release(q,w):
            self.assertEqual(lab.error,"HEARTBEAT_TIMEOUT")
            lab.halt("CLIENT_BEAT_ERROR")
            out.send(q,w)
        out.release=release
        runner=Runner(read,out,None,clock.now,clock.sleep)
        runner.on_fault=lab.control_fault
        p=plan(action(),*read(),Limits(),clock.now())
        with self.assertRaisesRegex(ValueError,"STOP_OR_TIMEOUT"):
            runner.run(p,lab.stop,beat)
        self.assertGreater(len(out.frames),40)
        self.assertEqual(out.frames[-1][2],0.)
        self.assertEqual(lab.error,"HEARTBEAT_TIMEOUT")

    def test_no_progress_on_missing_depth_or_sideways_slip(self):
        c=scene()
        now=dict(scene(),valid_frames=5,rgb_available=True)
        can=now["targets"]["can"]
        can["status"]="unstable"
        self.assertFalse(assess_arrival(2,c,now)[0])
        can["status"]="candidate"
        can["torso_m"][0]+=.03
        self.assertFalse(assess_arrival(3,c,now)[0])
        can["torso_m"][0]-=.03
        can["torso_m"][2]+=.035
        self.assertTrue(assess_arrival(3,c,now)[0])
        self.assertFalse(assess_arrival(4,c,now)[0])
        can["torso_m"]=[.50,.1,.20]
        self.assertTrue(assess_arrival(4,c,now)[0])
        self.assertFalse(assess_arrival(5,c,now)[0])

    def test_disconnect_while_taking_over(self):
        for interrupt in (None, "stop", "speed"):
            with self.subTest(interrupt=interrupt):
                clock=Clock()
                sink=Recording(clock)
                lab=Lab(Data(),Limits(),arm=sink)
                lab.job=lab.challenge="job"
                lab.last_beat=clock.now()
                def read():
                    b=body(clock.now())
                    n=len(sink.frames)
                    if n==30 and not lab.stop.is_set():
                        lab.rpc("disconnect",dict(job="job"),True)
                    if n==80:
                        if interrupt=="stop":
                            lab.rpc("stop",{},False)
                        elif interrupt=="speed":
                            b["dq"][16]=1.7
                    return b,{}
                r=lab.runner
                r.read,r.clock,r.sleep=read,clock.now,clock.sleep
                p=plan(action(),*read(),Limits(),clock.now())
                with self.assertRaisesRegex(ValueError,"BODY_SPEED" if interrupt=="speed" else "STOP_OR_TIMEOUT"):
                    r.run(p,lab.stop,clock.now)
                f=sink.frames
                self.assertTrue(lab.stop.is_set())
                self.assertTrue(all(q==f[29][1] and w<=f[29][2] for _,q,w in f[30:]))
                self.assertAlmostEqual(f[29][2],.30)
                self.assertEqual(f[-1][2],0.)
                if interrupt=="speed":
                    self.assertAlmostEqual(f[-1][0]-f[80][0],4.,delta=.03)
                    self.assertEqual(lab.error,"BODY_SPEED")
                elif interrupt=="stop":
                    self.assertLess(f[-1][0]-f[30][0],1.)
                else:
                    self.assertAlmostEqual(f[-1][0]-f[30][0],7.,delta=.02)
                    self.assertAlmostEqual(f[530][2],.15,delta=.002)
                    self.assertTrue(all(w==f[29][2] for _,_,w in f[30:330]))
                    self.assertTrue(all(a[2]>=b[2] for a,b in zip(f[29:],f[30:])))
