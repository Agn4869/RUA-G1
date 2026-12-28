import unittest
import numpy as np
from agent.grasp_tools import Snapshot, evaluate_grasp, run_preview, plan_grasp, simulate_grasp


class PreviewTests(unittest.TestCase):
    def test_missing_data(self):
        with self.assertRaises(ValueError):
            Snapshot({}, np.zeros(29))
        with self.assertRaises(ValueError):
            Snapshot({}, np.zeros(28))

    def test_feedback(self):
        cfg = dict(opening=.103,height=.023,shift=0.)
        result = dict(reason="提前碰罐",passed=False,palms=[False,False])
        self.assertGreater(evaluate_grasp(result,cfg)["opening"],cfg["opening"])
        result.update(reason="碰到桌面或桌沿")
        self.assertGreater(evaluate_grasp(result,cfg)["height"],cfg["height"])
        result.update(passed=True)
        self.assertIsNone(evaluate_grasp(result,cfg))

    def test_snapshot_no_hardware(self):
        scene = dict(frame="torso_link",plane=[0.,0.,1.,-.05],
                     targets={k:dict(status="candidate",torso_m=p) for k,p in
                              [("can",[.351,.09,.008]),("basket",[.522,-.132,.117])]})
        q = np.zeros(29)
        q[15:] = [.29,.22,0,.98,.07,.04,0,.29,-.22,.04,.98,-.13,.05,0]
        report,images = run_preview(scene,q)
        self.assertFalse(report["motion_authorized"])
        self.assertEqual(report["execute_grasp"],"禁止执行")
        self.assertLessEqual(len(report["trials"]),3)
        self.assertTrue(report["trials"][0]["reason"])
        self.assertFalse(images)

    def recorded_pose(self):
        # Recorded pose that previously produced a wrist-pitch shell collision.
        q = [-0.34327933192253113, -0.03750583156943321, 0.02051638439297676, 0.6149643659591675, -0.31503772735595703, 0.05940328910946846, -0.35258549451828003, 0.04693981260061264, -0.023931317031383514, 0.6273214221000671, -0.3385986089706421, -0.07202383875846863, 0.003026568330824375, 0.004717586096376181, -0.029760094359517097, 0.29127660393714905, 0.21376262605190277, -0.016538230702280998, 0.9784161448478699, 0.12859073281288147, 0.01973801851272583, 0.0003954794374294579, 0.2908092141151428, -0.21541644632816315, 0.021523669362068176, 0.9784401059150696, -0.1389690786600113, 0.030655648559331894, 0.0007789746159687638]
        scene = {'plane': [-0.01219141323241575, 0.013811627787381703, 0.9998302897898521, -0.04599176651718751], 'frame': 'torso_link', 'targets': {'can': {'hits': 5, 'status': 'candidate', 'range_m': [0.00365, 0.00294, 0.00429], 'torso_m': [0.33321, 0.05844, 0.01516]}, 'basket': {'hits': 5, 'status': 'candidate', 'range_m': [0.0028, 0.00203, 0.00656], 'torso_m': [0.53925, -0.14157, 0.12251]}}}
        return scene,q

    def test_ai_draft(self):
        from agent.live_agent import draft_step, G1Client
        scene,q = self.recorded_pose()
        scene["table_front_m"]=.19
        def model(prompt,packet,schema):
            self.assertEqual(set(packet),{"instruction","holding","palm_mm","arm_deg","geometry","registered","measurements","history","lidar_mm","plan_steps","completed_steps","current_step","active_arm"})
            return dict(tool="move_palms",hold=True,left_xyz_mm=[335,160,42],right_xyz_mm=[335,-45,42])
        step = draft_step("靠近",scene,q,model)
        self.assertTrue(step["hold"])
        self.assertNotEqual(step["delta"]["left"],step["delta"]["right"])
        self.assertLessEqual(np.max(np.abs(list(step["delta"].values()))),.25)
        with self.assertRaises(ValueError):
            draft_step("无效",scene,q,lambda *_:dict(tool="move_delta",left_deg=[float("nan")]*7,right_deg=[0]*7))
        client = G1Client.__new__(G1Client)
        client.dry_run = True
        for path in ("step","release","stop","reset","beat"):
            with self.assertRaises(ValueError):
                client._post(path,{"dry_run":False})

    def test_approved_stage_nodes(self):
        scene,q = self.recorded_pose()
        scene["targets"]["basket"]["torso_m"][:2]=[.525,-.12]
        c = {}
        report,_ = run_preview(scene,q,candidate=c)
        self.assertTrue(report["trials"][-1]["passed"])
        self.assertFalse(report["motion_authorized"])
        self.assertEqual(len(c["nodes"]),16)
        a,trial,b = np.asarray(c["nodes"][5:8])
        fraction = np.dot(trial-a,b-a)/np.dot(b-a,b-a)
        self.assertTrue(0 < fraction < 1)
        np.testing.assert_allclose(trial,a+fraction*(b-a))

    def test_wrist_clearance(self):
        scene,q = self.recorded_pose()
        snapshot = Snapshot(scene, q)
        result, _ = simulate_grasp(snapshot, plan_grasp(snapshot, height=.027))
        self.assertGreater(result['lift_mm'], 150)
        self.assertGreater(result['wrist_gap_mm'],3.)
        self.assertGreater(result['clearance_mm'],20.)
        self.assertNotIn('碰撞',result['reason'])

        from agent.grasp_tools import stage_session
        from unittest.mock import patch
        with patch("agent.grasp_tools.render_frames", side_effect=lambda s,f,c,r:f):
            stages = list(stage_session(scene,q))
        self.assertEqual([r['step'] for r,_ in stages], list(range(1,7)))
        self.assertTrue(all(not r['motion_authorized'] for r,_ in stages))
        for (prior,frames),(_,following) in zip(stages,stages[1:]):
            self.assertTrue(prior['step_ok'])
            self.assertFalse(prior['passed'])
            np.testing.assert_array_equal(frames[-1],following[0])
        self.assertGreaterEqual(stages[2][0]['lift_mm'],35)
        self.assertEqual(stages[-1][0]['passed'],result['passed'])

    def test_failed_drop_retains_only_verified_nodes(self):
        scene,q=self.recorded_pose()
        candidate={}
        report,_=run_preview(scene,q,candidate=candidate)
        self.assertFalse(report["trials"][-1]["passed"])
        self.assertIn(candidate["through"],(3,4))
        self.assertEqual(len(candidate["nodes"]),{3:7,4:10}[candidate["through"]])
        self.assertFalse(report["motion_authorized"])
