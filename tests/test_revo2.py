import unittest
import numpy as np
from sim.revo2 import Revo2, HANDS, TURN, LIFT
from agent.live_agent import Revo2Agent


class RevoTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene = Revo2()
        cls.agent = Revo2Agent(cls.scene)

    def setUp(self):
        self.scene.reset()

    def test_model(self):
        m = self.scene.m
        self.assertEqual(
            [m.camera(i).name for i in range(m.ncam)], ["third_view", "head"]
        )
        self.assertEqual([m.actuator(i).name for i in range(14, m.nu)], HANDS)
        self.assertEqual(m.nsensor, 10)
        self.assertEqual(self.scene.state.shape, (36,))
        self.assertFalse(self.scene.success)
        self.scene.d.joint("lift").qpos[0] = LIFT
        self.assertFalse(self.scene.success)
        self.scene.d.joint("lift").qpos[0] = 0
        self.scene.d.joint("turn").qpos[0] = TURN
        self.assertFalse(self.scene.success)

    def test_skill(self):
        for x, y in [(0.35, 0), (0.31, 0.04), (0.39, -0.04)]:
            s = self.scene
            s.reset(x, y)
            frames = []
            s.record = lambda env, p: frames.append((p, env.touch))
            self.assertTrue(self.agent.run_skill("unscrew_cap")["success"])
            phases, touch = zip(*frames)
            self.assertIn("rewind", phases)
            self.assertTrue((np.max(touch, axis=0) > 0).all())
            self.assertTrue(np.max(touch) <= 1 and np.min(touch) >= 0)
            self.assertTrue(self.agent.set_hand("left", 0, 0.05)["stopped"])

    def test_openarm(self):
        scene = Revo2("openarm")
        self.assertEqual(scene.m.ncam, 2)
        self.assertAlmostEqual(scene.m.geom("lid").size[0], 0.0198)
        self.assertTrue(scene.run_skill("unscrew_cap"))

    def test_invalid(self):
        with self.assertRaises(ValueError):
            self.agent.set_hand("left", 1.1)
        with self.assertRaises(ValueError):
            self.agent.run_skill("other")
