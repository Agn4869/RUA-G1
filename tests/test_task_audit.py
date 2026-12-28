"""Only fixture poses, mock HTTP and temporary audit directories."""
import io
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch, Mock
from types import SimpleNamespace
from contextlib import redirect_stderr

ROOT=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(ROOT/"client"),str(ROOT/"client/desk")]
from agent.live_agent import single_arm,decide_step
from agent.run_audit import RunAudit
import test_grasp_tools
import ai_settings as ai


class TaskChecks(unittest.TestCase):
    def test_measured_legs_and_waist_are_baked_per_frame(self):
        import numpy as np
        from agent import live_agent as live
        scene,q=test_grasp_tools.PreviewTests().recorded_pose()
        full=live.mj.MjModel.from_xml_path(str(live.sim.virtual.XML))
        reference=live.mj.MjData(full)
        for offset in (0.,.04):
            pose=np.array(q,float)
            pose[:15]+=offset
            m,d,*_=live.step_model({},pose)
            reference.qpos[-29:]=pose
            live.mj.mj_forward(full,reference)
            live.check_step(m,d,[pose[15:]]*2)
            for i in range(1,16):
                name=full.body(full.jnt_bodyid[i]).name
                np.testing.assert_allclose(d.body(name).xpos,reference.body(name).xpos,atol=1e-6)
                np.testing.assert_allclose(d.body(name).xmat,reference.body(name).xmat,atol=1e-6)

    def test_live_trace_download(self):
        import test_lab
        from g1_trace import trace_chunk,TraceStream,History
        with tempfile.TemporaryDirectory() as base,patch.dict(os.environ,RUA_AGENT_AUDIT_DIR=base):
            run=RunAudit("live","离线动作")
            trace_id="a"*32
            stream=TraceStream(base,trace_id)
            h=History(stream,"feedback")
            for i in range(2100):
                h.append(dict(tick=i,imu_rpy_rad=[0]*3,q29_rad=[0]*29,dq29_rad_s=[0]*29))
            stream.emit("write",dict(tau_nm=[0]*17,weight=0))
            stream.emit("post_release",dict(duration_s=5,samples=[]))
            stream.close()
            stream.worker.join(5)
            self.assertEqual(len(h),1800)
            for n in (1,2):
                run.round(n).link_trace(dict(trace_id=trace_id,stamp=n),lambda req:trace_chunk(base,req))
            run.downloads[trace_id].join(5)
            rows=[json.loads(x) for x in next(run.path.glob("arm-*.jsonl")).read_text().splitlines()]
            self.assertEqual(len(rows),2102)
            self.assertEqual(rows[0]["tick"],0)
            self.assertEqual(rows[-1]["duration_s"],5)
            with self.assertRaises(ValueError):
                trace_chunk(base,dict(id="../site.yaml"))

    def test_long_hold_trace_to_desktop(self):
        import time
        from test_gravity import Arm, UpperGravity, MODEL, factory, CRC, Clock, Limits, body, ARM
        from g1_lab import Lab, Data
        clock=Clock()
        arm=Arm.__new__(Arm)
        arm.gravity=UpperGravity(MODEL,.5,0.)
        frames=[]
        def write(msg,**kw):
            frames.append([m.q for m in msg.motor_cmd[12:29]])
            return True
        arm.pub,arm.factory,arm.crc=SimpleNamespace(Write=write),factory,CRC
        data=Data()
        lab=Lab(data,Limits(),arm=arm)
        lab.runner.clock,lab.runner.sleep=clock.now,clock.sleep
        def real_time():
            return dict(body(time.monotonic()),tick=time.monotonic_ns(),mode_machine=5),{}
        def read():
            lab.last_beat=clock.now()
            b=dict(body(clock.now()),mode_machine=5,tick=len(frames))
            if frames:
                b["q"][12:]=frames[-1]
            if lab.session.ready() and len(frames)>2000:
                lab.session.release.set()
            return b,{}
        data.read=real_time
        lab.runner.read=read
        with tempfile.TemporaryDirectory() as path,patch.dict(os.environ,RUA_TRACE_DIR=path,RUA_AGENT_AUDIT_DIR=path):
            run=RunAudit("live","offline")
            req=dict(action=dict(ARM,hold=True))
            ticket=lab.rpc("step",req,True)["ticket"]
            accepted=lab.rpc("step",dict(req,dry_run=False,ticket=ticket),True)
            run.round(1).link_trace(accepted,lambda r:lab.rpc("trace",r,False))
            lab.worker.join(15)
            self.assertFalse(lab.worker.is_alive())
            self.assertIsNone(lab.error)
            run.downloads[accepted["trace_id"]].join(15)
            rows=[json.loads(x) for x in next(run.path.glob("arm-*.jsonl")).read_text().splitlines()]
            w=[x for x in rows if x["event"]=="write"]
            self.assertEqual(len(w),len(frames))
            self.assertGreater(len(w),2000)
            self.assertFalse(any(w[-1]["tau_nm"]))
            self.assertTrue(all(not any(v["tau_nm"][:3]) for v in w))
            self.assertTrue(any(any(v["tau_nm"][3:]) for v in w))
            self.assertEqual(rows[1]["phase"],"takeover")
            self.assertEqual(rows[-1]["event"],"post_release")
            self.assertEqual(rows[-1]["duration_s"],5.)
            self.assertGreater(len(rows[-1]["samples"]),100)
            self.assertNotIn(accepted["job"],(run.path/"events.jsonl").read_text("utf8"))

    def test_scope(self):
        for text in ("双手先抬右手","右手和另一只手","左臂和右臂","两只手用左手配合","双臂先动左手","抓目标"):
            self.assertIsNone(single_arm(text))
        for text,side in (("右手挽起篮子","right"),("左臂微调","left"),("伸出右胳膊","right")):
            self.assertEqual(single_arm(text),side)

    def test_joint_and_ik_lock(self):
        scene,q=test_grasp_tools.PreviewTests().recorded_pose()
        for text,locked in (("右手挽起篮子","left"),("左臂抬高","right")):
            held=list(q[12:])
            held[3 if locked=="left" else 10]+=.01
            def move(prompt,packet,schema):
                return dict(tool="move_joints_delta",left_deg=[2]*7,right_deg=[2]*7)
            decision=decide_step(text,scene,q,move,held)
            self.assertEqual(decision["action"]["delta"][locked],[0]*7)
            def palm(prompt,packet,schema):
                left,right=packet["palm_mm"]
                return dict(tool="move_palms_to",left_xyz_mm=[left[0]+15,*left[1:]],
                            right_xyz_mm=[right[0]+15,*right[1:]])
            decision=decide_step(text,scene,q,palm,held)
            delta=decision["action"]["delta"]
            self.assertEqual(delta[locked],[0]*7)
            self.assertTrue(any(delta[decision["active_arm"]]))
            def empty(prompt,packet,schema):
                msg = move(prompt,packet,schema)
                msg[locked+"_deg"]=[]
                return msg
            self.assertEqual(decide_step(text,scene,q,empty,held)["action"]["delta"][locked],[0]*7)

    def test_replay(self):
        scene,q=test_grasp_tools.PreviewTests().recorded_pose()
        with tempfile.TemporaryDirectory() as base,patch.dict(os.environ,RUA_AGENT_AUDIT_DIR=base):
            run=RunAudit("live","右手靠近")
            trace=run.round(1)
            trace.event("observation",image=b"rgbd")
            def model(*args):
                return dict(tool="move_joints_delta",reason="先抬手",
                            plan_steps=["定位","接近","复核"],current_step=2,
                            left_deg=[8]*7,right_deg=[1]+[0]*6)
            decide_step("右手靠近",scene,q,model,audit=trace)
            with patch("agent.live_agent.check_step",side_effect=ValueError("单步自碰撞 · test")):
                with self.assertRaisesRegex(ValueError,"自碰撞"):
                    decide_step("右手靠近",scene,q,model,audit=run.round(2))
            with redirect_stderr(io.StringIO()) as log,self.assertRaisesRegex(ValueError,"HTTP 429"):
                decide_step("右手靠近",scene,q,Mock(side_effect=ValueError("HTTP 429")),audit=run.round(3))
            self.assertIn("HTTP 429",log.getvalue())
            self.assertEqual((run.path/"round-001.jpg").read_bytes(),b"rgbd")
            events=[json.loads(x) for x in (run.path/"events.jsonl").read_text("utf8").splitlines()]
            by={x["event"]:x for x in events}
            self.assertEqual(by["decision"]["decision"]["action"]["delta"]["left"],[0]*7)
            self.assertEqual(by["model_reply"]["reply"]["left_deg"],[8]*7)
            self.assertEqual(by["decision"]["collision_check"],"passed")
            self.assertEqual(next(x["collision_check"] for x in events if x["round"]==2 and x["event"]=="rejected"),"failed")
            self.assertGreaterEqual(by["model_error"]["seconds"],0)

    def test_api_errors(self):
        key="sk-SecretFixture123456"
        cfg=SimpleNamespace(base_url="https://example.invalid/v1",protocol="chat",model="offline")
        with patch.object(ai.http.client,"HTTPSConnection") as http,patch.object(ai,"_http_event"):
            response=http.return_value.getresponse.return_value
            response.status=429
            response.read.return_value=json.dumps({"error":{"message":"quota exhausted "+key}}).encode()
            with self.assertRaisesRegex(ai.SettingsError,"HTTP 429.*quota exhausted") as ex:
                ai._call(cfg,key,"test")
            self.assertNotIn(key,str(ex.exception))
            http.return_value.getresponse.side_effect=TimeoutError()
            with self.assertRaisesRegex(ai.SettingsError,"超时.*35"):
                ai._call(cfg,key,"test")
        with patch.object(ai,"load_config",return_value=cfg),patch.object(ai,"_saved_key",return_value=key),patch.object(ai,"_call",return_value='{"current_step":"x"}'):
            with self.assertRaisesRegex(ai.InvalidReply,"current_step"):
                ai.get_transport()("prompt",{},{"properties":{"current_step":{"type":"integer"}}})

