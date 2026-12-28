"""Paced must remain opt-in and enforce measured speeds even between camera frames."""

import unittest
import numpy as np
from sim.revo2_paced import Paced
from sim.revo2_transfer import Transfer, TURN, LIFT
from tools.collect_revo2_unscrew import make_scene


class PacedTest(unittest.TestCase):
    def test_regrasp(self):
        self.assertEqual(Transfer.arm_speed, 0.4)
        scene = make_scene("paced", "photo")
        self.assertIsInstance(scene, Paced)
        scene.reset(
            *np.random.default_rng(42).uniform(
                [0.30, -0.05, 0.004, 1], [0.40, 0.05, 0.010, 1.6]
            )
        )
        phases = []
        scene.record = lambda env, phase: phases.append(phase)
        self.assertTrue(scene.run_skill("unscrew_cap"), scene.metrics())
        self.assertGreaterEqual(scene.release_angle, TURN)
        self.assertGreaterEqual(scene.rise, LIFT)
        self.assertIn("rewind", phases)
        self.assertLess(scene.d.time, 30)
        self.assertTrue(scene.grasped and scene.supported)
        self.assertGreater(max(scene.measured_peak), 0)
        scene.d.qvel[scene.velocity_indices[0]] = 1.51
        scene.sample_velocity()
        self.assertFalse(scene.success)
        scene.reset()
        self.assertFalse(scene.measured_peak.any())
        self.assertFalse(scene.success)

    def test_unavailable_grip(self):
        with self.assertRaises(ValueError):
            make_scene("paced", "openarm")
