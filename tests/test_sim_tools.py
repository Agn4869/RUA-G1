"""Offline camera, tool selection, physical step and fresh observation."""
import sys
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"sim"))
from agent_sim import Agent
from tool_loop import SimLoop


class SimToolTests(unittest.TestCase):
    def test_joint_editor_preview_hold_and_release(self):
        import numpy as np
        a=Agent(seed=881442)
        self.addCleanup(a.close)
        loop=SimLoop(a,"",None)
        home=a.ref.copy()
        delta=np.zeros(14)
        delta[7]=np.radians(-4.)
        loop.prepare_delta(delta)
        self.assertEqual(a.now,0.)
        np.testing.assert_allclose(a.ref,home)
        for returning in (False,True):
            if returning:
                loop.manual_step(0,0,None)
            for _ in range(250):
                if loop.phase!="moving":
                    break
                loop.tick()
            self.assertEqual(loop.phase,"observe",loop.note)
            np.testing.assert_allclose(a.ref,home if returning else home+delta,atol=1e-7)
        with self.assertRaisesRegex(ValueError,"无效"):
            loop.prepare_delta(np.full(14,.51))

    def test_camera_feedback(self):
        a=Agent(seed=7)
        self.addCleanup(a.close)
        pictures=[]
        packets=[]
        def factory(image):
            pictures.append(image)
            def model(prompt,packet,schema):
                packets.append(packet)
                steps=["确认姿态","调整角度","复核"]
                if len(packets)==3:
                    return dict(tool="done",reason="已复核",plan_steps=steps,current_step=4)
                correction=-2 if packet["arm_deg"][0][0]>16 else 1
                return dict(tool="move_joints_delta",left_deg=[correction]+[0]*6,right_deg=[0]*7,reason="纠偏",
                            plan_steps=steps,current_step=len(packets))
            return model
        loop=SimLoop(a,"移动后复核",factory)
        with patch.object(a,"plan",side_effect=AssertionError("legacy policy")):
            for _ in range(3):
                loop.accept(loop.request()())
                for i in range(300):
                    if loop.phase!="moving":
                        break
                    loop.tick()
        self.assertEqual(loop.phase,"end")
        self.assertEqual(len(set(pictures)),3)
        self.assertEqual(packets[2]["completed_steps"],["确认姿态"])
        self.assertEqual(loop.plan["completed_steps"],loop.plan["plan_steps"])
        self.assertEqual([p["holding"] for p in packets],[False,True,True])
        self.assertLess(packets[1]["arm_deg"][0][0],packets[0]["arm_deg"][0][0]-1.5)
        self.assertGreater(packets[2]["arm_deg"][0][0],packets[1]["arm_deg"][0][0]+.5)
        self.assertNotIn("targets_mm", packets[0])
        self.assertEqual(packets[0]["geometry"],"simulation")
        self.assertFalse(a.collisions)

    def test_small_palm_command_from_idle(self):
        a=Agent(seed=881442)
        self.addCleanup(a.close)
        def model(prompt,packet,schema):
            left,right=packet["palm_mm"]
            return dict(tool="move_palms_to",left_xyz_mm=[left[0],left[1],left[2]+20],
                        right_xyz_mm=right,reason="只抬左手")
        loop=SimLoop(a,"只抬左掌",lambda image:model)
        before=a.d.site("left_tcp").xpos.copy()
        decision=loop.request()()
        self.assertEqual(decision["tool"],"move_palms_to",decision)
        self.assertEqual(decision["action"]["delta"]["right"],[0.]*7)
        loop.accept(decision)
        for _ in range(250):
            loop.tick()
            if loop.phase!="moving":
                break
        self.assertEqual(loop.phase,"observe",loop.note)
        self.assertGreater(a.d.site("left_tcp").xpos[2]-before[2],.005)
        self.assertFalse(a.collisions)
