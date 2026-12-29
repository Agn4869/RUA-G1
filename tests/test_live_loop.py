"""Local Qt agent test: recording sink, fake model, no network beyond loopback."""
import sys
import time
import threading
import unittest
from unittest.mock import patch, Mock
from types import SimpleNamespace as NS
from test_lab import ROOT, body, Limits, Recording
from g1_lab import Lab,Data,make_server

sys.path[:0]=[str(ROOT/"client"),str(ROOT/"client/desk")]
from agent.live_agent import decide_step, G1Client
from lab_shell import Shell
import lab_panel as ui
import test_grasp_tools as fixtures


class ContactPath(unittest.TestCase):
    """Synthetic signed distances in mm at successive MuJoCo samples."""
    def check_path(self, *samples):
        import numpy as np
        from agent import live_agent as live
        model = NS(ngeom=3, body_dofnum=[1]*3, geom_bodyid=[0,1,2],
                   geom_contype=[1]*3, geom=lambda i: NS(name=str(i), id=1))
        data = NS(qpos=np.zeros(1))

        def forward(m,d):
            contacts = samples[round(d.qpos[0]*256)]
            d.contact = [NS(geom=(a,b), dist=mm/1000) for a,b,mm in contacts]

        points = [np.array([i/256]) for i in range(len(samples))]
        with patch.object(live.mj,"mj_forward",forward), patch.object(
                live.mj,"mj_name2id",return_value=-1), patch.object(
                live.mj,"mj_geomDistance",return_value=.05):
            live.check_step(model,data,points)

    def test_new_contact_including_exact_touch(self):
        for mm in (0,-.001,-4,-5):
            with self.subTest(mm=mm), self.assertRaisesRegex(ValueError,"单步自碰撞"):
                self.check_path([],[(0,1,mm)])

    def test_escape_or_hold(self):
        self.check_path([(0,1,-6)],[(0,1,-6)],[(1,0,-3)],[(0,1,0)],[])

    def test_deeper_than_previous_even_if_shallower_than_start(self):
        for depths in ((-6,-6.8),(-6,-3,-3.01),(0,-.001)):
            with self.subTest(depths=depths), self.assertRaisesRegex(ValueError,"单步自碰撞"):
                self.check_path(*[[(0,1,x)] for x in depths])

    def test_separation_revokes_exception(self):
        for gap in ([],[(0,1,.01)]):
            for mm in (0,-6):
                with self.subTest(gap=gap,mm=mm), self.assertRaisesRegex(ValueError,"单步自碰撞"):
                    self.check_path([(0,1,-6)],gap,[(0,1,mm)])

    def test_mujoco_intermediate_contact(self):
        import numpy as np
        from agent import live_agent as live
        wrists = "".join(
            f'<geom name="{side}_wrist_pitch_link_{suffix}" pos="{x} 0 1" size=".01" contype="0" conaffinity="0"/>'
            for side,x in (("left",-1),("right",1)) for suffix in ("shell","visual"))
        m = live.mj.MjModel.from_xml_string(f"""<mujoco><worldbody>
            {wrists}<geom name="torso" size=".01"/>
            <body><joint type="slide" axis="1 0 0"/><geom name="arm" size=".01"/></body>
            </worldbody></mujoco>""")
        d = live.mj.MjData(m)
        def path(*x):
            live.check_step(m,d,[np.array([v]) for v in x])
        path(.014,.03)
        with self.assertRaisesRegex(ValueError,"单步自碰撞"):
            path(-.03,.03)  # Both endpoints clear, intersection in between.
        with self.assertRaisesRegex(ValueError,"单步自碰撞"):
            path(.014,.03,.017)

    def test_deepest_point_per_pair(self):
        self.check_path([(0,1,-6),(0,1,-1)],[(1,0,-5)])
        with self.assertRaisesRegex(ValueError,"单步自碰撞"):
            self.check_path([(0,1,-6)],[(0,1,-7),(0,1,-2)])
        with self.assertRaisesRegex(ValueError,"单步自碰撞"):
            self.check_path([(0,1,-6)],[(0,1,-5),(0,2,0)])


class LiveLoop(unittest.TestCase):
    def test_idle_after_interruption(self):
        from shared_skills import LiveSkills
        idle = dict(body=body(1), busy=False, holding=False, latched=False)
        r = NS(st=idle, online=True, live_task=None, running=False, releasing=False,
               pending=set(), release_btn=Mock())
        panel = NS(r=r, sim=None, pause=Mock(), release=Mock(), record=Mock(),
                   status=Mock(), sync=Mock())
        panel.status.text.return_value = "动作中断"
        LiveSkills.live_event(panel,"动作中断","故障","error")
        panel.record.reset_mock()
        LiveSkills.sync(panel)
        for change in (dict(latched=True),dict(busy=True),dict(holding=True),
                       dict(body=None),dict(last_error="TEMPERATURE"),dict(return_status={"weight":.4})):
            r.st = dict(idle,**change)
            LiveSkills.sync(panel)
        panel.record.assert_not_called()
        r.st = idle.copy()
        LiveSkills.sync(panel)
        LiveSkills.sync(panel)
        panel.record.assert_called_once_with("等待任务","真机已空闲 · 未恢复中断的任务","idle")

    def test_walk_after_hold(self):
        self.exercise("walk")

    def test_loop(self):
        self.exercise("release")

    def test_slow_model_keeps_hold(self):
        self.exercise("slow")

    def test_reobserve_without_releasing_or_reauthorizing(self):
        self.exercise("drift")

    def test_estop(self):
        self.exercise("stop")

    def test_decline(self):
        self.exercise("decline")

    def test_pause_during_inference(self):
        self.exercise("pause")

    def test_live_limit(self):
        scene,q=fixtures.PreviewTests().recorded_pose()
        scene["table_front_m"]=.19
        decision=decide_step("move",scene,q,lambda *_:dict(tool="move_joints_delta",left_deg=[0]*6+[25],right_deg=[0]*7))
        self.assertEqual(decision["action"]["delta"]["left"][-1],.25)
        self.assertTrue(decision["action"]["hold"])

    def exercise(self, mode):
        scene,q = fixtures.PreviewTests().recorded_pose()
        scene["table_front_m"]=.19
        scene["rgb_available"]=True
        scene["targets"].pop("basket")
        out=Recording(NS(now=time.monotonic))
        data=Data()
        drift=[0.]
        def read():
            b=body(time.monotonic())
            b.update(q=list(q),tick=len(out.frames))
            if out.frames:
                b["q"][12:]=out.frames[-1][1]
            b["q"][15]+=drift[0]
            return b,{}
        data.read=read
        lab=Lab(data,Limits(),arm=out)
        if mode=="walk":
            from test_walk import FakeLoco
            lab.loco=FakeLoco()
            data.lidar.snapshot=lambda:dict(ranges_mm=dict(front=360,left=750,back=None,right=1500))
            out.weight=0.
            def push(angles, weight):
                out.weight=weight
                Recording.send(out,angles,weight)
            out.send=push
        server=make_server(lab,NS(ticks=NS(counts={})),"mock","writer",0)
        threading.Thread(target=server.serve_forever,args=(.01,),daemon=True).start()
        app=ui.QApplication.instance() or ui.QApplication(["offline","-platform","offscreen"])
        panel=ui.LabPanel()
        panel.host.clear()
        panel.active=True
        panel.cancel=threading.Event()
        panel.began=time.monotonic()
        panel.port=server.server_port
        panel.token="mock"
        panel.step_token="writer"
        panel.model_policy=False
        panel.policy_config="mock"
        panel.twin.render_pose=lambda *a,**kw:None
        panel.feedback.start=lambda *a:None
        events=[]
        beat_times=[]
        pauses=[]
        previews=[]
        writes=[]
        original_post=ui.post
        def post(port,token,path,*args,**kwargs):
            if path=="beat":
                beat_times.append(time.monotonic())
                if mode=="slow" and len(beat_times) in (2,3):
                    raise TimeoutError("simulated loss")
            reply=original_post(port,token,path,*args,**kwargs)
            if mode=="drift" and path=="step":
                if args[0]["dry_run"]:
                    previews.append(len(events))
                    if len(previews) in (2,6):
                        reply["plan"]["start"][3]+=.006
                else:
                    writes.append(len(events))
            return reply
        pictures=[]
        resume=threading.Event()
        missing=[True] if mode=="pause" else []
        def sample(read_frame,on_image):
            if missing:
                missing.pop()
                return dict(rgb_available=False)
            pictures.append(bytes([len(pictures)+1]))
            on_image(pictures[-1])
            return scene
        plans=[["确认空间","调整左臂","回到起姿"],["确认空间","微调肩部","回到起姿"]]
        def model(prompt,packet,schema):
            if mode in ("release","slow"):
                n=len(events)
                self.assertEqual(packet["plan_steps"],plans[n-1] if n else [])
                self.assertEqual(packet["completed_steps"],plans[1][:max(0,n-1)])
                self.assertIn("current_step",schema["required"])
            events.append((len(out.frames),packet["holding"],packet["arm_deg"][0][0]))
            if mode=="walk":
                self.assertIn("walk",schema["properties"]["tool"]["enum"])
                self.assertEqual(packet["lidar_mm"]["front"],360)
                if len(events)==2:
                    return dict(tool="walk",direction="left",reason="test")
                if len(events)==3:
                    return dict(tool="done",reason="test")
            if mode=="slow" and len(events)==2:
                i,j=len(out.frames),len(beat_times)
                time.sleep(3.4)
                pauses.append((out.frames[i:],beat_times[j:]))
            if mode=="pause":
                if len(events)<9:
                    return dict(tool="observe",reason="more data")
                resume.wait(10)
            if mode=="drift":
                if len(events)==3:
                    drift[0]=.017
                if len(events)==6:
                    return dict(tool="release",reason="test")
                return dict(tool="move_joints_delta",left_deg=[1]+[0]*6,right_deg=[0]*7,reason="test")
            progress=dict(plan_steps=plans[min(1,len(events)-1)],current_step=len(events))
            if len(events)==3:
                return dict(tool="release",reason="test",**progress)
            return dict(tool="move_joints_delta",left_deg=[1]+[0]*6,right_deg=[0]*7,reason="test",**progress)
        def wait(predicate,limit=45):
            until=time.monotonic()+limit
            while time.monotonic()<until:
                app.processEvents()
                if predicate():return
                time.sleep(.01)
            self.fail((events,panel.live_task,panel.result.text(),lab.error))
        ai=NS(load_config=lambda:"mock",get_transport=lambda **kw:model)
        try:
            wait(lambda:panel.online)
            with patch.object(ui,"post",post),patch.dict(sys.modules,{"ai_settings":ai}),patch("agent.rgbd.observe_rgbd",sample),patch.object(
                    ui.QMessageBox,"question",return_value=ui.QMessageBox.No if mode=="decline" else ui.QMessageBox.Yes) as authorize:
                shell=Mock(real=panel)
                # This fixture exercises the general task route, after the hand router.
                shell.hand_agent.submit.return_value=False
                shell.ask_general=Shell.ask_general.__get__(shell)
                from shared_skills import LiveSkills
                sidebar=LiveSkills(shell)
                sidebar.log.setPlainText("上次任务")
                self.assertTrue(sidebar.picker.isHidden())
                sidebar.joints.click()
                self.assertFalse(sidebar.picker.isHidden())
                sidebar.joints.click()
                stages=[]
                panel.activity.connect(lambda status,*_:stages.append(status))
                shell.pages.currentIndex.return_value=1
                shell.entry.text.return_value="把可乐罐放进果篮"
                if mode=="walk":
                    self.assertIn("前 0.36 m",panel.lidar_hint.text())
                    self.assertIn("后 —",panel.lidar_hint.text())
                    panel.walk_permission.click()
                    panel.debug_tabs.setCurrentIndex(2)
                    self.assertTrue(panel.walk_buttons["forward"].isEnabled())
                    panel.walk_buttons["forward"].click()
                    self.assertFalse(panel.walk_buttons["right"].isEnabled())
                    wait(lambda:not panel.running and not panel.st.get("busy"))
                    self.assertEqual(lab.loco.calls,[(.2,0.,0.,1.),"stop"])
                    self.assertFalse(panel.ai_walk.isChecked())
                    panel.ai_walk.click()
                    shell.entry.text.return_value="先微调手臂，再左转一步"
                shell.permission_label.return_value="在线"
                Shell.ask(shell)
                self.assertEqual(authorize.call_count,1)
                if mode=="decline":
                    self.assertIsNone(panel.live_task)
                    self.assertFalse(events or pictures or out.frames)
                    return
                self.assertTrue(panel.live_task)
                self.assertTrue(sidebar.pause.isEnabled())
                self.assertNotIn("上次任务",sidebar.log.toPlainText())
                if mode=="pause":
                    wait(lambda:len(events)==9)
                    shell.entry.text.return_value="暂停"
                    Shell.ask(shell)
                    resume.set()
                    wait(lambda:"scene" not in panel.pending)
                    self.assertIsNone(panel.live_task)
                    self.assertEqual(authorize.call_count,1)
                    self.assertFalse(out.frames)
                    self.assertEqual(len(pictures),9)
                    return
                if mode=="stop":
                    wait(lambda:len(out.frames)>10)
                    panel.stop()
                    wait(lambda:lab.stop.is_set() and not panel.running and not lab.job)
                    self.assertIsNone(panel.live_task)
                    self.assertEqual(len(events),1)
                    self.assertEqual(out.frames[-1][2],0.)
                    return
                wait(lambda:panel.live_task is None and not panel.running)
                if mode=="walk":
                    self.assertEqual(lab.loco.calls,[(.2,0.,0.,1.),"stop",(0.,0.,.35,1.),"stop"],
                                     (events,stages,panel.result.text(),lab.error))
                    self.assertEqual([x[1] for x in events],[False,True,False])
                    self.assertEqual(len(pictures),3)
                    self.assertEqual(authorize.call_count,1)
                    self.assertEqual(out.weight,0.)
                    return
                if mode=="drift":
                    self.assertIn("姿态变化重算",sidebar.log.toPlainText())
                    self.assertEqual(writes,[2,5],(events,previews,panel.result.text(),lab.error))
                    self.assertEqual(len(pictures),6)
                    self.assertEqual(authorize.call_count,1)
                    self.assertEqual([x[1] for x in events],[False,False,True,True,True,True])
                    self.assertAlmostEqual(events[3][2]-events[2][2],.974,delta=.02)
                    self.assertTrue(all(w==1. for _,q,w in out.frames[events[2][0]:events[5][0]]))
                    self.assertFalse(lab.stop.is_set())
                    self.assertEqual(out.frames[-1][2],0.)
                    return
                self.assertFalse(sidebar.pause.isEnabled())
                self.assertIn("第 1 轮 · 正在制定计划",stages)
                self.assertIn("第 2 轮 · 模型思考中",stages)
                card=sidebar.plan_card
                self.assertEqual([row.text() for row in card.rows[:3]],
                                 ["✅   确认空间","✅   微调肩部","●   回到起姿"])
                card.toggle.click()
                self.assertTrue(card.rows[0].isHidden())
                card.toggle.click()
                self.assertFalse(card.rows[0].isHidden())
                self.assertIn("原地保持中 · Hold 100%",stages)
                for label in ("observe","move_joints_delta","test","自碰撞及双腕间距检查通过","肩俯仰 +1.00°","已下发","已到位保持","release","已回位并释放"):
                    self.assertIn(label,sidebar.log.toPlainText())
                self.assertEqual(len(events),3,(events,panel.result.text(),lab.error))
                self.assertEqual(authorize.call_count,1)
                self.assertEqual(len(pictures),3)
                self.assertEqual([x[1] for x in events],[False,True,True])
                self.assertAlmostEqual(events[-1][2]-events[0][2],2.,delta=.02)
                self.assertEqual(out.frames[-1][2],0.)
                self.assertFalse(lab.stop.is_set())
                if mode=="slow":
                    frames,times=pauses[0]
                    self.assertGreater(len(frames),100)
                    self.assertTrue(all(w==1. and q==frames[0][1] for _,q,w in frames))
                    self.assertGreaterEqual(len(times),11)
                    self.assertLessEqual(len(times),15)
                    self.assertTrue(all(w==1. for _,q,w in out.frames[events[1][0]:events[2][0]]))
        finally:
            resume.set()
            panel.timer.stop()
            lab.halt()
            if lab.worker:lab.worker.join(2)
            server.shutdown()
            server.server_close()

    def test_table_collision(self):
        scene,q=fixtures.PreviewTests().recorded_pose()
        scene.update(table_front_m=.01,plane=[0.,0.,1.,0.])
        move=lambda *_:dict(tool="move_joints_delta",left_deg=[1]+[0]*6,right_deg=[0]*7)
        self.assertIn("action",decide_step("move",scene,q,move))
        with self.assertRaisesRegex(ValueError,"碰桌"):
            decide_step("move",scene,q,move,ignore_table=False)

    def test_client_observes_distinct_frames(self):
        client=G1Client.__new__(G1Client)
        client.job=None
        client._palm_xyz_in_torso=lambda q:([0]*3,[0]*3)
        calls=[]
        def request(path):
            calls.append(path)
            if path=="state":
                return dict(body=dict(tick=1,q=[0.]*29),camera=True)
            return dict(depth_raw=len(calls))
        client._post=request
        result,image=client.observe()
        self.assertEqual(result["q_rad"],[0.]*29)
        self.assertEqual(calls,["state"]+["frame"]*5+([] if not image else ["state"]))
        calls.clear()
        def capture(read_frame,on_image):
            on_image(b"fixture")
            return {}
        with patch("agent.live_agent.observe_rgbd", capture):
            client.observe()
        self.assertEqual(calls,["state","state"])

    def test_release_waits_for_job_exit(self):
        client=G1Client.__new__(G1Client)
        client.job="active"
        client._beat_stop=threading.Event()
        client._status={"busy":True,"holding_revision":1}
        def request(path,params,use_step):
            self.assertFalse(client._beat_stop.is_set())
            client._status={"busy":False}
            return {"releasing":True}
        client._post=request
        self.assertTrue(client.release()["releasing"])
        self.assertTrue(client._beat_stop.is_set())
        self.assertIsNone(client.job)
