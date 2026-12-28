import sys
import time
import threading
import unittest
from pathlib import Path
from unittest.mock import patch
from test_lab import Clock, Recording, Limits, body
from g1_control import plan, Runner
from g1_lab import Lab, Data
from agent.grasp_policy import decide

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"client"))
from grasp_execution import execute_grasp

def action():
    return dict(kind="grasp",initial=[0.]*29,nodes=[[v]*14 for v in [.14,.32,.38,.28,.16,.15,.17]])

def scene():
    return dict(plane=[0.,0.,1.,-.05],targets={k:dict(status="candidate",torso_m=[x,.1,.02])
                                              for k,x in (("can",.32),("basket",.5))})


class GraspTests(unittest.TestCase):
    def test_model_bounds(self):
        decision=dict(tool="plan_grasp",opening_mm=100,height_mm=20,shift_mm=2,reason="检查接触")
        def ask():
            return decide(lambda *args:decision,scene(),[])
        self.assertEqual(ask()[0]["shift"],.002)
        for k,x in (("shift_mm",20),("tool","execute_grasp"),("code","anything")):
            with self.assertRaises(ValueError):
                with patch.dict(decision,{k:x}):
                    ask()

    def test_no_default_grasp(self):
        data=Data()
        lab=Lab(data,Limits())
        data.body=body(time.monotonic())
        with self.assertRaisesRegex(ValueError,"GRASP_DISABLED"):
            lab.rpc("step",dict(action=action(),dry_run=True),True)

    def test_route(self):
        for failure in (False,True):
            clock=Clock()
            out=Recording(clock)
            def read():
                b=body(clock.now())
                if out.frames:
                    b["q"][12:]=out.frames[-1][1]
                return b,{}
            p=plan(action(),*read(),Limits(),clock.now())
            self.assertEqual(p["grasp_route"][-1],p["start"])
            self.assertEqual(p["grasp_route"][p["turn"]:],list(reversed([p["start"]]+p["grasp_route"][:p["turn"]-1])))
            runner=Runner(read,out,None,clock.now,clock.sleep)
            def run():
                runner.run(p,threading.Event(),lambda:clock.now()-(3.01 if failure and len(out.frames)>120 else .40))
            if failure:
                with self.assertRaisesRegex(ValueError,"STOP_OR_TIMEOUT"):
                    run()
            else:
                run()
                self.assertAlmostEqual(out.frames[-1][1][3],0.)
            self.assertEqual(out.frames[-1][2],0.)
            self.assertTrue(all(q[:3]==[0.]*3 for t,q,w in out.frames))

    def test_scene_change(self):
        fresh=scene()
        fresh["targets"]["can"]["torso_m"][0]+=.03
        with patch("grasp_execution.observe_scene",return_value=fresh):
            with self.assertRaisesRegex(ValueError,"移动"):
                execute_grasp(scene(),lambda *a: self.fail(),lambda:False,lambda t:None,time.monotonic()+5)

    def test_handshake(self):
        candidate=dict(scene(),q=action()["initial"],nodes=[[0.]*14 for _ in range(16)])
        calls=[]
        def call(kind,**kw):
            calls.append(kind)
            if kind=="state":
                return dict(busy=False,latched=False,arm_enabled=True,grasp_enabled=True,staged_grasp=True)
            if kind=="step":
                if kw["dry_run"]:
                    return dict(ticket="ok",dry_run=True,plan=dict(limits_verified=True,grasp_route=[1]*5,stage_ends=[1,2,3,4,5],topic="rt/arm_sdk"))
                self.assertEqual(kw["ticket"],"ok")
                return dict(job=1)
            return dict(busy=False,latched=False)
        with patch("grasp_execution.observe_scene",return_value=scene()):
            self.assertTrue(execute_grasp(candidate,call,lambda:False,lambda t:None,time.monotonic()+5,lambda job:self.assertEqual(job,1))["grasp_cycle"])
        self.assertEqual(calls,["state","step","step","beat"])


class ApprovalTest(unittest.TestCase):
    def test_camera_only_does_not_stop(self):
        lab = Lab(Data(),Limits())
        lab.job = "x"
        for reason in ("STALE:head","FRAME_STALE","IMAGE_SKEW"):
            lab.fault(reason)
            self.assertFalse(lab.stop.is_set())
            self.assertIsNone(lab.error)
        self.assertEqual(lab.rpc("state",{},False)["camera_stale"],["rgb","depth"])
        lab.fault("STALE:body")
        lab.fault("STALE:head")
        lab.rpc("stop",{},False)
        self.assertTrue(lab.stop.is_set())
        self.assertEqual(lab.error,"STALE:body")

    def test_five_stages(self):
        from g1_lab import StageGate
        lab = Lab(Data(),Limits())
        lab.gate = StageGate(lab.lock)
        lab.job = "job"
        clock = Clock()
        robot = Recording(clock)
        def read():
            b = body(clock.now())
            if robot.frames:
                b["q"][12:]=robot.frames[-1][1]
            return b,{}
        a = action()
        a["nodes"] = [[v]*14 for v in [.25,.1,.15,.13,.11,.1,.05,.1,.2,.15,.1,.08,.07,.04,.01,0]]
        p = plan(a,*read(),Limits(),clock.now())
        self.assertEqual(len(p["stage_ends"]),5)
        self.assertGreater(len(p["grasp_route"]),16)
        p["_gate"] = lab.gate
        approved = []
        def sleep(dt):
            clock.sleep(dt)
            if not lab.gate.waiting:
                return
            stage = lab.gate.stage
            req = dict(job="job",stage=stage+1)
            self.assertAlmostEqual(robot.frames[-1][1][3],a["nodes"][[4,5,6,9][stage-1]][0])
            lab.last_beat=time.monotonic()
            lab.fault("STALE:head")
            self.assertFalse(lab.stop.is_set())
            lab.data.image=None
            self.assertTrue(lab.data.stale_channels())
            for invalid,allow in ((req,False),(dict(req,job="old"),True),(dict(req,stage=stage+2),True)):
                with self.assertRaises(ValueError):
                    lab.rpc("approve",invalid,allow)
            self.assertTrue(lab.gate.waiting)
            approved.append(lab.rpc("approve",req,True)["approved"])
            with self.assertRaisesRegex(ValueError,"STAGE_CHANGED"):
                lab.rpc("approve",req,True)
        Runner(read,robot,None,clock.now,sleep).run(p,lab.stop,clock.now)
        self.assertEqual(approved,[2,3,4,5])
        self.assertEqual(robot.frames[-1][2],0.)

    def test_hold_into_partial_and_back(self):
        data=Data()
        out=Recording(Clock())
        def read():
            b=body(time.monotonic())
            if out.frames:
                b["q"][12:]=out.frames[-1][1]
            return b,{}
        data.read=read
        lab=Lab(data,Limits(),arm=out)
        lab.grasp_enabled=True
        def send(a,**kw):
            req=dict(action=a,**kw)
            ticket=lab.rpc("step",req,True)["ticket"]
            return lab.rpc("step",dict(req,dry_run=False,ticket=ticket),True)
        job=send(dict(kind="arm",hold=True,delta=dict(left=[.02]*7)))["job"]
        def wait(cond):
            until=time.monotonic()+6
            while time.monotonic()<until:
                b=lab.rpc("beat",dict(job=job),True)
                self.assertFalse(b["latched"],b)
                if cond(b):
                    return
                time.sleep(.02)
            self.fail("missed boundary")
        try:
            wait(lambda b:b["holding_revision"]==1)
            start=read()[0]["q"]
            a=dict(kind="grasp",through=3,initial=start,nodes=[[v]*14 for v in [.01,.02,.03,.04,.05,.06,.07]])
            data.image={"stamp":time.monotonic()}
            with self.assertRaises(ValueError):
                send(a,job="foreign")
            self.assertEqual(send(a,job=job)["job"],job)
            for stage in (1,2,3):
                wait(lambda b:lab.gate and lab.gate.waiting and lab.gate.stage==stage)
                lab.fault("STALE:head")
                data.image={"stamp":time.monotonic()}
                with self.assertRaises(ValueError):
                    lab.rpc("release",dict(job=job),True)
                if stage==3:
                    with self.assertRaisesRegex(ValueError,"STAGE_CHANGED"):
                        lab.rpc("approve",dict(job=job,stage=4),True)
                lab.rpc("approve",dict(job=job,stage=stage+1 if stage<3 else 0),True)
            wait(lambda b:b["holding_revision"]==2)
            self.assertIsNone(lab.gate)
            self.assertEqual(read()[0]["q"],start)
            self.assertFalse(lab.stop.is_set())
            self.assertTrue(all(q[:3]==[0.]*3 for _,q,_ in out.frames))
        finally:
            lab.halt()
            lab.worker.join(2)

    def test_arrival_checks(self):
        from grasp_execution import assess_arrival
        c = scene()
        now = scene()
        now.update(valid_frames=5,rgb_available=True,rgb_xywh={"can":[2,3,4,4]})
        self.assertTrue(assess_arrival(1,c,now)[0])
        self.assertFalse(assess_arrival(3,c,now)[0])
        now["targets"]["basket"]["torso_m"][1]+=.04
        self.assertFalse(assess_arrival(2,c,now)[0])
        now["rgb_available"]=False
        self.assertFalse(assess_arrival(1,c,now)[0])

    def test_join_preserves_heartbeat_owner(self):
        candidate=dict(scene(),q=action()["initial"],nodes=action()["nodes"],through=3)
        sent=[]
        def call(path,**kw):
            if path=="state":
                return dict(busy=True,holding=True,latched=False,arm_enabled=True,
                            grasp_enabled=True,grasp_prefix=True,staged_grasp=True)
            self.assertEqual(path,"step")
            self.assertEqual(kw["job"],"owner")
            self.assertEqual(kw["action"]["through"],3)
            if kw["dry_run"]:
                return dict(ticket="ok",dry_run=True,plan=dict(limits_verified=True,grasp_route=[1]*6,
                            through=3,stage_ends=[1,2,3],topic="rt/arm_sdk"))
            return dict(job="owner")
        with patch("grasp_execution.observe_scene",return_value=scene()):
            result=execute_grasp(candidate,call,lambda:False,lambda _:None,time.monotonic()+5,sent.append,"owner")
        self.assertTrue(result["joined"])
        self.assertEqual(sent,["owner"])
