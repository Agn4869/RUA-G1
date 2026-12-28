"""Synthetic feedback only. No physical publisher or hardware transport."""
import json
import os
import tempfile
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
from test_lab import ARM, Clock, Limits, Recording, body
from g1_control import ThermalMonitor, plan, guard
from g1_lab import Lab, Data


class FaultHandoff(unittest.TestCase):
    def test_distinct_frames_same_axis(self):
        monitor = ThermalMonitor()
        b = body(1)
        b["temperature_c"][9] = 80
        b["temperature_c"][15] = 75
        for tick in (1, 1, 1, 2, 2):
            b["tick"] = tick
            self.assertIsNone(monitor.check(b))
        b["temperature_c"][15] = 74
        b["tick"] = 3
        self.assertIsNone(monitor.check(b))
        b["temperature_c"][16] = 76
        for tick in (4, 5, 6):
            b["tick"] = tick
            alarm = monitor.check(b)
            self.assertEqual(bool(alarm), tick == 6)
        self.assertEqual((alarm["axis"], alarm["value"], alarm["frames"]), (16, 76, 3))

    def test_hardware_channels(self):
        m = ThermalMonitor()
        b = body(1)
        b["casing_c"] = [40]*29
        b["winding_c"] = [45]*29
        b["temperature_c"][8] = b["winding_c"][8] = 90
        self.assertIsNone(m.check(b))
        b["casing_c"][8] = 85
        b["winding_c"][8] = 125
        for tick in range(5):
            b["tick"] = tick
            self.assertIsNone(m.check(b))
        for tick in range(5,8):
            b["tick"] = tick
            b["winding_c"][28] = 120
            alarm = m.check(b)
            self.assertEqual(bool(alarm),tick==7)
        self.assertEqual((alarm["axis"], alarm["value"]), (28,120))

    def test_three_fast_ticks_between_servo_reads(self):
        data = Data()
        lab = Lab(data,Limits())
        lab.job = "holding"
        for tick in range(4):
            b = body(10+tick*.002)
            b["temperature_c"][12] = 75 if tick<3 else 30
            msg = SimpleNamespace(mode_pr=0,tick=tick,imu_state=SimpleNamespace(rpy=[0]*3),
                   motor_state=[SimpleNamespace(q=0.,dq=0.) for _ in range(29)])
            data.body_cb(msg,stamp=b["stamp"],temperature_c=b["temperature_c"])
            self.assertEqual(lab.stop.is_set(),tick>=2)
        self.assertEqual(lab.error,"TEMPERATURE")
        self.assertEqual(lab.runner.temperature_fault["tick"],2)
        self.assertEqual(lab.runner.temperature_fault["axis"],12)
        self.assertFalse(lab.runner.emergency.is_set())

    def test_restart_needs_manual_reset(self):
        with tempfile.TemporaryDirectory() as root:
            path = Path(root)/"lock.json"
            lab = Lab(Data(),Limits())
            lab.restore_lock(path)
            lab.halt()
            other = Lab(Data(),Limits())
            other.restore_lock(path)
            self.assertTrue(other.stop.is_set())
            self.assertEqual(other.error,"OPERATOR_STOP")
            other.data.body = body(time.monotonic())
            other.rpc("reset",{},True)
            self.assertFalse(path.exists())
            self.assertFalse(other.stop.is_set())

    def test_transport_failure_during_handoff(self):
        for persistent in (False,True):
            clock = Clock()
            out = Recording(clock)
            lab = Lab(Data(),Limits(),arm=out)
            lab.job = "mock"
            lab.last_beat = clock.now()
            failures = []
            def release(q,w):
                if len(out.frames)==290 and (persistent or len(failures)<20):
                    failures.append(clock.now())
                    raise OSError("lost transport")
                out.send(q,w)
            def read():
                b=body(clock.now())
                if out.frames:
                    b["q"][12:]=out.frames[-1][1]
                if len(out.frames)>=110:
                    b["dq"][16]=1.65
                return b,{}
            out.release=release
            lab.runner.read=read
            lab.runner.clock,lab.runner.sleep=clock.now,clock.sleep
            with tempfile.TemporaryDirectory() as d:
                path=Path(d)/"lock.json"
                lab.restore_lock(path)
                lab.execute(plan(ARM,body(clock.now()),{},Limits(),clock.now()))
                new=Lab(Data(),Limits())
                new.restore_lock(path)
                self.assertTrue(new.stop.is_set())
                self.assertEqual(new.runner.speed_peak["axis"],16)
                self.assertEqual(new.error,lab.error)
            self.assertTrue(lab.stop.is_set())
            if persistent:
                self.assertEqual(lab.error,"RELEASE_UNCONFIRMED_CHECK_PHYSICAL_STOP")
                self.assertGreaterEqual(failures[-1]-failures[0],4.)
                self.assertEqual(len(out.frames),290)
            else:
                self.assertEqual(lab.error,"BODY_SPEED")
                self.assertAlmostEqual(out.frames[-1][0]-out.frames[110][0],4.2,delta=.02)
                self.assertEqual(out.frames[-1][2],0.)
                self.assertTrue(all(0<=a[2]-b[2]<.005 for a,b in zip(out.frames[110:],out.frames[111:])))

    def test_exit(self):
        for fault in ("TEMPERATURE","TILT","TORSO_TILT","BODY_SPEED","BODY_AGE","ARM_WRITE_FAILED","RX_LOST","manual","hardware"):
            with self.subTest(fault=fault):
                self.exercise(fault)

    def exercise(self, fault):
        c = Clock()
        sink = Recording(c)
        lab = Lab(Data(), Limits(), arm=sink)
        if fault == "ARM_WRITE_FAILED":
            sink.release = sink.send
            def send(q,w):
                if len(sink.frames)==110:
                    raise ValueError("ARM_WRITE_FAILED")
                sink.release(q,w)
            sink.send=send
        lab.last_beat = c.now()
        lab.job = "mock"
        def read():
            b = body(c.now())
            n = len(sink.frames)
            b["tick"] = n
            if n:
                b["q"][12:] = sink.frames[-1][1]
            if n>=110:
                if fault in ("TEMPERATURE","manual"):
                    b["temperature_c"][15] = 76
                elif fault=="hardware":
                    b["faults"][13] = 1
                elif fault=="TILT":
                    b["rpy"][1] = .2
                elif fault=="TORSO_TILT":
                    b["q"][13] = .21
                elif fault=="BODY_SPEED":
                    b["dq"][18] = 1.6
                elif fault=="RX_LOST":
                    raise OSError("RX_LOST")
                elif fault=="ARM_WRITE_FAILED":
                    pass
                elif n==110:
                    lab.fault("BODY_AGE")
            if fault=="manual" and n==150:
                lab.rpc("stop",{},False)
            return b,{}
        lab.runner.read = read
        lab.runner.clock,lab.runner.sleep = c.now,c.sleep
        with tempfile.TemporaryDirectory() as root, patch.dict(os.environ,RUA_TRACE_DIR=root):
            lab.execute(plan(ARM,body(c.now()),{},Limits(),c.now()))
            log = json.loads(next(Path(root).glob("tracking-*.json")).read_text())
        state = lab.rpc("state",{},False)
        self.assertTrue(state["latched"])
        self.assertFalse(state["busy"])
        if fault in ("TEMPERATURE","BODY_SPEED","TILT","TORSO_TILT","hardware"):
            self.assertEqual(state["fault_sample"],log["fault_sample"])
            self.assertIsNotNone(state["fault_sample"])
        if fault=="TEMPERATURE":
            self.assertEqual(log["temperature_fault"],state["temperature_fault"])
            self.assertEqual(log["temperature_fault"]["axis"],15)
            self.assertEqual(log["temperature_fault"]["value"],76)
            self.assertEqual(log["samples"][-1]["phase"],"fault_handoff")
            self.assertEqual(log["samples"][-1]["weight"],0)
        frames = sink.frames[112 if fault in ("TEMPERATURE","manual") else 110:]
        self.assertEqual(frames[-1][2],0.)
        self.assertTrue(all(q==frames[0][1] for _,q,_ in frames))
        self.assertTrue(all(a[2]>=b[2] for a,b in zip(frames,frames[1:])))
        elapsed = frames[-1][0]-frames[0][0]
        if fault in ("manual","hardware"):
            self.assertLess(elapsed,1.)
        else:
            self.assertEqual(state["last_error"],fault)
            self.assertAlmostEqual(elapsed,4.,delta=.02)
            self.assertAlmostEqual(frames[200][2],.5,delta=.01)
