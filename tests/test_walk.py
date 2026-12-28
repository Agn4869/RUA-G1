"""Synthetic SDK only. Never initialize Unitree, DDS or a network interface."""
import threading
import time
import unittest
from unittest.mock import patch
from types import SimpleNamespace
from test_lab import body, ARM, Clock
from g1_control import walk_parameters, walk_pulse
from g1_lab import Lab, Data, HoldSession, make_server


class FakeLoco:
    def __init__(self):
        self.fsm=(0,501)
        self.calls=[]
        self.sent=threading.Event()
        self.stopped=threading.Event()
        self.block=None
        self.failure=False

    def GetFsmId(self):
        return self.fsm

    def SetVelocity(self,*args):
        self.calls.append(args)
        self.sent.set()
        if self.block:
            self.block.wait(2)
        if self.failure:
            raise TimeoutError("lost reply")
        return 0

    def StopMove(self):
        self.calls.append("stop")
        self.stopped.set()


class BlockedDriver:
    def __init__(self):
        self.braked=threading.Event()
    def SetTimeout(self,t):
        self.timeout=t
    def GetFsmId(self):
        return (0,501) if self.timeout==1.5 else (3104,None)
    def SetVelocity(self,*args):
        if not self.braked.wait(1.2):
            raise TimeoutError("no brake")
        return 0
    def StopMove(self):
        self.braked.set()
        return 0


class WalkTests(unittest.TestCase):
    def test_worker_stop_lane(self):
        from g1_control import IsolatedLoco
        loco=IsolatedLoco(0,"offline",factory=BlockedDriver)
        try:
            self.assertEqual(loco.GetFsmId(),(0,501))
            result=[]
            t=threading.Thread(target=lambda:result.append(loco.SetVelocity(.2,0.,0.,1.)))
            t.start()
            time.sleep(.1)
            self.assertEqual(loco.StopMove(),0)
            t.join(1)
            self.assertEqual(result,[0])
            with self.assertRaisesRegex(ValueError,"WALK_CANCELLED"):
                loco.SetVelocity(.2,0.,0.,1.)
        finally:
            loco.close()
        self.assertFalse(loco.worker.is_alive())

    def setUp(self):
        self.loco=FakeLoco()
        self.lab=Lab(Data(),None,arm=SimpleNamespace(weight=0.),loco=self.loco)
        self.lab.data.read=lambda:(body(time.monotonic()),{})
        self.req=dict(direction="forward")

    def test_brake_before_delayed_ack(self):
        from g1_control import IsolatedLoco
        loco=IsolatedLoco(0,"offline",factory=BlockedDriver)
        try:
            start=time.monotonic()
            self.assertTrue(walk_pulse(loco,(.2,0.,0.,.5),lambda:(body(time.monotonic()),{}),
                        threading.Event(),lambda:True,lambda _:None)["settled"])
            self.assertAlmostEqual(time.monotonic()-start,1.4,delta=.28)
        finally:
            loco.close()

    def test_walking_feedback_window_and_limits(self):
        from g1_control import guard,BodySpeedError
        b=body(10)
        b["dq"][11]=5.311
        guard(b,10,"walking")
        guard(b,10,"before_start")
        b["dq"][11]=7.5
        guard(b,10,"walking")
        b["dq"][13]=2.5843138694763184
        guard(b,10,"walking")
        b["dq"][12]=7.51
        with self.assertRaises(BodySpeedError) as caught:
            guard(b,10,"walking")
        self.assertEqual(caught.exception.sample["axis"],12)
        self.assertEqual(caught.exception.sample["limit"],7.5)
        b["dq"][12]=1.5
        b["dq"][11]=7.51
        with self.assertRaises(BodySpeedError) as caught:
            guard(b,10,"walking")
        self.assertEqual(caught.exception.sample["limit"],7.5)
        for delay in (.49,.5):
            clock=Clock()
            def go():
                return walk_pulse(self.loco,(.2,0.,0.,.5),lambda:(body(clock.now()-delay),{}),
                    threading.Event(),lambda:True,lambda _:None,clock.now,clock.sleep)
            if delay<.5:
                self.assertTrue(go()["settled"])
            else:
                with self.assertRaisesRegex(ValueError,"BODY_TIMEOUT"):
                    go()

    def test_probe_and_retry(self):
        self.assertEqual(self.lab.rpc("fsm",{},False)["fsm_id"],501)
        self.assertEqual(self.loco.calls,[])
        clock=Clock()
        with patch.object(self.loco,"GetFsmId",side_effect=[(3104,None),(0,501),(0,501)]):
            walk_pulse(self.loco,walk_parameters(self.req),lambda:(body(clock.now()),{}),
                       threading.Event(),lambda:True,lambda phase:None,clock.now,clock.sleep)
        self.assertEqual(self.loco.calls,[(.2,0.,0.,1.),"stop"])

    def test_fsm_failure_stage(self):
        with patch.object(self.loco,"GetFsmId",return_value=(0,1)) as query:
            with self.assertRaisesRegex(ValueError,"WALK_FSM"):
                self.lab.rpc("walk",self.req,True)
            self.assertEqual(query.call_count,1)
            self.assertEqual(self.lab.runner.fault_sample["phase"],"before_start")
            self.assertEqual(self.lab.runner.fault_sample["fsm_id"],1)
            self.assertEqual(self.loco.calls,[])
        self.lab.rpc("reset",{},True)
        with patch.object(self.loco,"GetFsmId",side_effect=[(0,501)]+[(3104,None)]*3),patch("g1_lab.WALK_SETTLE",0):
            with self.assertRaisesRegex(ValueError,"WALK_FSM"):
                self.lab.rpc("walk",dict(direction="forward",duration=.5),True)
            self.assertEqual(self.lab.runner.fault_sample["phase"],"after_stop")
            self.assertEqual(self.lab.runner.fault_sample["code"],3104)
            self.assertEqual(self.loco.calls,[(.2,0.,0.,.5),"stop"])

    def test_range(self):
        for req in [dict(vx=.251),dict(vyaw=-.401),dict(vy=.001,vx=.2),dict(vx=.1,vyaw=.1),
                    dict(vx=True),dict(vx=float("nan")),dict(direction="left",duration=1.51),
                    dict(vx=.1,duration=.49),dict(direction="left",vx=0),{},dict(direction="repeat")]:
            with self.subTest(req=req),self.assertRaises(ValueError):
                self.lab.rpc("walk",req,True)
        self.assertEqual(self.loco.calls,[])
        self.assertEqual(walk_parameters(dict(vx=-.25,duration=.5)),(-.25,0,0,.5))
        self.assertEqual(walk_parameters(dict(vyaw=.4,duration=1.5)),(0,0,.4,1.5))

    def test_one_pulse_then_settle(self):
        for name,pair in zip(("forward","backward","left","right"),((.2,0),(-.2,0),(0,.35),(0,-.35))):
            clock=Clock()
            phases=[]
            loco=FakeLoco()
            walk_pulse(loco,walk_parameters(dict(direction=name)),lambda:(body(clock.now()),{}),
                       threading.Event(),lambda:True,lambda p:phases.append((p,clock.now())),clock.now,clock.sleep)
            self.assertEqual(loco.calls,[(pair[0],0.,pair[1],1.),"stop"])
            self.assertAlmostEqual(phases[1][1]-phases[0][1],1.)
            self.assertAlmostEqual(clock.now()-phases[2][1],.9)

    def test_refusal(self):
        lab=self.lab
        for key,bad in (("job","active"),("session",HoldSession(threading.Lock())),("loco",None)):
            with patch.object(lab,key,bad),self.assertRaises(ValueError):
                lab.rpc("walk",self.req,True)
        with self.assertRaises(ValueError):
            lab.rpc("walk",self.req,False)
        for weight in (.01,None):
            with patch.object(lab.runner.arm,"weight",weight),self.assertRaisesRegex(ValueError,"ARM_NOT_RELEASED"):
                lab.rpc("walk",self.req,True)
        for fsm in [(1,501),(0,0),(0,None)]:
            with patch.object(self.loco,"fsm",fsm),self.assertRaisesRegex(ValueError,"WALK_FSM"):
                lab.rpc("walk",self.req,True)
            self.assertTrue(lab.stop.is_set())
            lab.rpc("reset",{},True)
        for bad in (dict(stamp=0),dict(rpy=[.17,0,0]),dict(faults=[1]*29)):
            with patch.object(lab.data,"read",return_value=(dict(body(time.monotonic()),**bad),{})),self.assertRaises(ValueError):
                lab.rpc("walk",self.req,True)
            self.assertTrue(lab.stop.is_set())
            lab.rpc("reset",{},True)
        self.assertFalse(lab.job)
        self.assertEqual(self.loco.calls,[])

    def test_disconnect_during_pulse(self):
        with self.assertRaisesRegex(ValueError,"WALK_DISCONNECTED"):
            self.lab.rpc("walk",self.req,True,lambda:not self.loco.sent.is_set())
        self.assertEqual(self.loco.calls[-1],"stop")
        self.assertTrue(self.lab.stop.is_set())

    def test_set_velocity_timeout(self):
        self.loco.failure=True
        with self.assertRaises(TimeoutError):
            self.lab.rpc("walk",self.req,True)
        self.assertTrue(self.lab.stop.is_set())
        self.assertEqual(self.loco.calls[-1],"stop")

    def test_failed_stop_latches(self):
        self.loco.failure=True
        with patch.object(self.loco,"StopMove",return_value=-1),self.assertRaisesRegex(ValueError,"WALK_STOP_FAILED"):
            self.lab.rpc("walk",self.req,True)
        self.assertTrue(self.lab.stop.is_set())

    def test_stop_while_velocity_rpc_blocked(self):
        lab,loco=self.lab,self.loco
        loco.block=threading.Event()
        errors=[]
        def run():
            try:
                lab.rpc("walk",self.req,True)
            except Exception as exc:
                errors.append(str(exc))
        thread=threading.Thread(target=run)
        thread.start()
        try:
            self.assertTrue(loco.sent.wait(1))
            with self.assertRaisesRegex(ValueError,"WALK_BUSY"):
                lab.rpc("step",dict(action=ARM),True)
            with self.assertRaises(ValueError):
                lab.rpc("walk",self.req,True)
            lab.rpc("stop",{},False)
            self.assertTrue(loco.stopped.is_set())
            self.assertTrue(lab.stop.is_set())
            self.assertTrue(thread.is_alive())
        finally:
            loco.block.set()
            thread.join(3)
        self.assertEqual(errors,["WALK_STOPPED"])
        self.assertEqual(loco.calls.count("stop"),2)
        self.assertFalse(lab.job)

    def test_http_disconnect(self):
        import http.client
        lab=self.lab
        with make_server(lab,None,"reader","key",port=0) as server:
            thread=threading.Thread(target=server.serve_forever,args=(.01,),daemon=True)
            thread.start()
            c=http.client.HTTPConnection("127.0.0.1",server.server_port,timeout=2)
            try:
                c.request("POST","/walk",b'{"direction":"forward","duration":1.5}',
                          {"Authorization":"Bearer reader","X-Step":"key"})
                self.assertTrue(self.loco.sent.wait(1))
                c.close()
                self.assertTrue(self.loco.stopped.wait(.6))
                self.assertTrue(lab.walk_done.wait(2))
                self.assertEqual(lab.error,"WALK_DISCONNECTED")
                self.assertTrue(lab.stop.is_set())
            finally:
                c.close()
                server.shutdown()
                thread.join()

    def test_walk_protections(self):
        for fault in ("TEMPERATURE","BODY_SPEED"):
            with self.subTest(fault=fault),patch("g1_lab.WALK_SETTLE",0):
                count = 0
                def read():
                    nonlocal count
                    b = body(time.monotonic())
                    if self.loco.sent.is_set():
                        count += 1
                        b["tick"] = count
                        if fault=="TEMPERATURE":
                            b["temperature_c"][18]=76
                        else:
                            b["dq"][18]=7.51
                    return b,{}
                self.loco.sent.clear()
                self.lab.data.read=read
                with self.assertRaisesRegex(ValueError,fault):
                    self.lab.rpc("walk",self.req,True)
                self.assertEqual(count,3 if fault=="TEMPERATURE" else 1)
                self.assertEqual(self.loco.calls[-1],"stop")
                state=self.lab.rpc("state",{},False)
                self.assertTrue(state["latched"])
                self.assertEqual(state["last_error"],fault)
                self.assertEqual(state["fault_sample"]["axis"],18)
                self.loco.sent.clear()
                self.lab.rpc("reset",{},True)

    def test_tilt_during_pulse(self):
        def read():
            b=body(time.monotonic())
            if self.loco.sent.is_set():
                b["rpy"][0]=.17
            return b,{}
        self.lab.data.read=read
        with self.assertRaisesRegex(ValueError,"TILT"):
            self.lab.rpc("walk",self.req,True)
        self.assertEqual(self.loco.calls[-1],"stop")
        self.assertTrue(self.lab.stop.is_set())

    def test_block_arms_through_settling(self):
        t=threading.Thread(target=lambda:self.lab.rpc("walk",dict(direction="right",duration=.5),True))
        t.start()
        self.assertTrue(self.loco.stopped.wait(1))
        with self.assertRaisesRegex(ValueError,"WALK_BUSY"):
            self.lab.rpc("step",dict(action=ARM),True)
        t.join(2)
        self.assertFalse(self.lab.stop.is_set())
        self.assertFalse(self.lab.walking)
