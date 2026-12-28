"""Contact-driven checks only. Never construct the Orin transport."""

import unittest

import mujoco as mj
import numpy as np

from agent.live_agent import Revo2Agent
from sim.revo2_transfer import Transfer, TURN, PITCH, LIFT


class TransferTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.agent = Revo2Agent()
        cls.s = cls.agent.scene

    def setUp(self):
        self.s.reset()

    def test_free_body(self):
        s = self.s
        self.assertIsInstance(s, Transfer)
        self.assertEqual(s.m.joint("bottle_pose").type[0], mj.mjtJoint.mjJNT_FREE)
        self.assertEqual(s.m.ncam, 2)
        self.assertEqual(s.m.nsensor, 10)
        self.assertTrue(np.all(s.m.actuator_forcelimited))
        self.assertTrue(s.d.eq_active[s.lock])
        self.assertAlmostEqual(s.m.eq_data[s.lock, 1], PITCH / (2 * np.pi))
        self.assertAlmostEqual(s.m.dof_frictionloss[s.axis], s.breakaway)
        self.assertFalse(s.success)

    def test_unsupported_lift_fails(self):
        s = self.s
        s.d.joint("turn").qpos[0] = TURN
        s.d.joint("lift").qpos[0] = LIFT + 0.01
        self.assertFalse(s.success)
        s.reset()
        for _ in range(4):
            s.tick("idle")
        self.assertLess(abs(s.rise), 0.001)
        self.assertFalse(s.released)

    def test_unscrew(self):
        s = self.s
        phases = []

        def record(env, phase):
            phases.append(phase)
            if not env.released:
                self.assertLess(
                    abs(env.rise - env.rotation * PITCH / (2 * np.pi)), 0.002
                )

        s.record = record
        result = self.agent.run_skill("unscrew_cap")
        self.assertTrue(result["success"], result)
        self.assertGreater(result["cycles"], 10)
        self.assertIn("rewind", phases)
        self.assertGreaterEqual(s.release_angle, TURN)
        self.assertTrue(s.clear)
        self.assertGreaterEqual(s.hold_frames, 4)
        self.assertLess(s.drift, 0.015)
        self.assertLess(s.peak_speed[0], 0.400001)
        self.assertLess(s.peak_speed[1], 0.600001)
        self.assertTrue(s.grasped and s.supported)
        self.assertFalse(s.d.eq_active[s.lock])
        s.reset()
        self.assertTrue(s.d.eq_active[s.lock])
        self.assertFalse(s.success)
