"""Offline RGB-D queries. No credentials, robot or model calls."""
import base64
import json
import unittest

import cv2
import jsonschema
import numpy as np

from agent.rgbd import measure, observe_rgbd, paired_scene
from agent.spatial import ORIGIN, R


class RGBD(unittest.TestCase):
    def setUp(self):
        self.z = np.full((21,31),.5,dtype="<f4")
        self.k = [[30,0,15],[0,30,10],[0,0,1]]
        self.rgb = np.zeros((54,96,3),np.uint8)

    def test_native_pair(self):
        data = dict(rgb_jpeg=base64.b64encode(cv2.imencode(".jpg",self.rgb)[1]).decode(),
                    depth_f32le_m=base64.b64encode(self.z).decode(),shape=self.z.shape,
                    depth_K=self.k,rgb_stamp=5.,depth_stamp=5.02,registered=False)
        frames = iter([dict(data,depth_stamp=3.),data])
        images = []
        scene = observe_rgbd(lambda:next(frames),on_image=images.append)
        self.assertFalse(scene["registered"])
        self.assertEqual(len(images),1)
        composite = cv2.imdecode(np.frombuffer(images[0],np.uint8),1)
        self.assertGreater(composite.shape[0],composite.shape[1])
        pts = measure(scene,[[500,500],[1000,0],[0,1000]])
        np.testing.assert_allclose(pts[0]["xyz_mm"],(ORIGIN+R[:,0]*.5)*1000,atol=.051)
        self.assertEqual(pts[1]["pixel"],[30,0])
        self.assertEqual(pts[2]["pixel"],[0,20])
        self.assertLess(pts[1]["xyz_mm"][1],pts[0]["xyz_mm"][1])

    def test_invalid(self):
        self.z[10,15]=np.nan
        self.z[:,6:]=np.where(np.isnan(self.z[:,6:]),0,1.)
        scene,_=paired_scene(self.rgb,self.z,self.k)
        for point in measure(scene,[[500,500],[200,500]]):
            self.assertIn("error",point)
            self.assertNotIn("xyz_mm",point)
        for points in ([],[[True,0]],[[-1,1]],[[1001,0]],[[np.nan,0]],[[5,6]]*13):
            with self.assertRaises(ValueError):
                measure(scene,points)

    def test_revise_remaining_plan(self):
        from agent.live_agent import update_plan
        steps=["观察","测距","接近","复核"]
        first=update_plan({},dict(plan_steps=steps,current_step=1,tool="measure"))
        second=update_plan(first,dict(plan_steps=steps,current_step=2,tool="observe"))
        new=["观察","重测边界","绕过隔板","接近","复核"]
        plan=update_plan(second,dict(plan_steps=new,current_step=3,tool="move_palms_to"))
        self.assertEqual(plan["completed_steps"],new[:2])
        self.assertEqual(plan["plan_steps"],new)
        for invalid,cursor in ((steps,3),(new,1),(new,6),(new,True),(new[:2],1),(new*2,4)):
            self.assertEqual(update_plan(plan,dict(plan_steps=invalid,current_step=cursor,
                                                 tool="observe")),plan)
        done=update_plan(plan,dict(plan_steps=new,current_step=6,tool="done"))
        self.assertEqual(done["completed_steps"],new)

    def test_measure_then_move(self):
        from test_grasp_tools import PreviewTests
        from agent.live_agent import decide_step
        _,q=PreviewTests().recorded_pose()
        scene,_=paired_scene(self.rgb,self.z,self.k)
        self.z.fill(5)
        seen=[]
        def model(prompt,packet,schema):
            seen.append(json.loads(json.dumps(packet,allow_nan=False)))
            reply=dict(tool="measure",plan_steps=["测量目标","调整左臂","检查位置"],
                       current_step=len(seen),points_uv=[[500,500]],hold=True,reason="定位",
                       left_xyz_mm=[],right_xyz_mm=[],left_deg=[],right_deg=[])
            if len(seen)==2:
                self.assertEqual(packet["plan_steps"],reply["plan_steps"])
                self.assertEqual(packet["current_step"],1)
                self.assertEqual(packet["measurements"][0][0]["depth_mm"],500)
                reply.update(tool="move_joints_delta",points_uv=[],left_deg=[1]+[0]*6,right_deg=[0]*7)
            jsonschema.validate(reply,schema)
            return reply
        scene.update(targets={"can":{}},table_front_m=.01,plane=[0.,0.,1.,0.])
        step=decide_step("观察任意物体",scene,q,model)
        self.assertEqual(step["completed_steps"],["测量目标"])
        self.assertTrue(step["action"]["hold"])
        self.assertEqual(len(seen),2)
        self.assertFalse(set(seen[0]) & {"targets_mm","plane_m","table_front_m","_measure"})
        self.assertFalse(seen[0]["measurements"])
