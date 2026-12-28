"""Offline only. Requires the desktop MuJoCo environment and local G1 assets."""

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sim"))
try:
    from agent_sim import Agent, mj, np
except ModuleNotFoundError as exc:
    if exc.name in ("mujoco", "numpy"):
        raise unittest.SkipTest("desktop MuJoCo environment required")
    raise
finally:
    sys.path.pop(0)


class AgentTest(unittest.TestCase):
    def test_rgbd_only(self):
        from unittest.mock import patch
        from agent.perception import locate

        a = Agent(seed=7)
        self.addCleanup(a.close)
        # Both image streams follow the fixed D435 mount, not the orbit viewer.
        mount = a.d.body("d435_link")
        np.testing.assert_allclose(a.camera.origin, mount.xpos, atol=1e-7)
        np.testing.assert_allclose(-a.camera.rotation[:, 2], mount.xmat.reshape(3,3)[:,0], atol=1e-7)
        self.assertEqual(a.rgb.shape[:2], a.depth.shape)
        cloud, height = a.camera.scan(a.m, a.d)
        self.assertGreater(len(cloud), 100)
        self.assertTrue(np.isfinite(cloud).all() and height > 0)
        # Ground truth is used only by this test scorer.
        for seed in (7, 8, 51):
            a.reset(seed)
            for name, estimate in (("bottle", a.can), ("basket", a.basket)):
                self.assertLess(np.linalg.norm(a.d.body(name).xpos - estimate), .003)
        for rgb, depth in ((np.zeros_like(a.rgb), a.depth),
                           (a.rgb, np.zeros_like(a.depth))):
            self.assertEqual(locate(rgb, depth, a.camera.origin, a.camera.focal, a.camera.rotation), (None, None))
            with patch.object(a.camera, "capture", return_value=(rgb, depth)):
                a.reset(51)
                self.assertEqual(a.phase, 10)
                self.assertFalse(a.run())
                self.assertEqual(a.now, 0)

    def test_head_collision_layers(self):
        a = Agent()
        m = a.m
        names = {m.geom(i).name for i in range(m.ngeom)}
        self.assertNotIn("head_link_shell", names)
        self.assertFalse(any(n.startswith("puppet_collision_head_") for n in names))
        head = m.body("head_link").id
        active = {
            m.geom(i).name
            for i in range(m.ngeom)
            if m.geom_bodyid[i] == head and (m.geom_contype[i] or m.geom_conaffinity[i])
        }
        self.assertEqual(active, {"g1_neck_shell", "g1_cranium_shell"})
        for name in active:
            self.assertEqual(m.geom(name).group[0], 3)
        for name in ("head_link", "visor", "camera_bar", "optic_0", "optic_1"):
            self.assertEqual(m.geom(name).group[0], 1)
            self.assertEqual(m.geom(name).contype[0], 0)
            self.assertEqual(m.geom(name).conaffinity[0], 0)
        self.assertFalse(any(head in m.geom_bodyid[c.geom] for c in a.d.contact))

    def test_custom_initial_pose(self):
        from agent_sim import virtual

        pose = virtual.START.copy()
        pose[15] += 0.015
        a = Agent(initial=pose)
        np.testing.assert_allclose(a.d.qpos[:14], pose[15:])
        a.step()
        self.assertLess(np.max(abs(a.d.qpos[:14] - pose[15:])), 0.01)

    def test_both_sides(self):
        a = Agent()
        self.assertEqual(a.m.njnt, 16)
        for side in ("left", "right"):
            name = side + "_rubber_hand"
            self.assertEqual(a.m.body(name).jntnum[0], 0)
            self.assertEqual(a.m.geom(name + "_visual").dataid[0], a.m.mesh(name).id)
            active = {
                g
                for g in range(a.m.ngeom)
                if a.m.geom_bodyid[g] == a.m.body(name).id
                and (a.m.geom_contype[g] or a.m.geom_conaffinity[g])
            }
            self.assertEqual(len(active), 46)
            self.assertTrue(active.issubset(a.pads))
        self.assertAlmostEqual(a.m.body("bottle").mass[0], 0.35)
        self.assertTrue(a.run(), a.reason)
        path = np.array(a.joint_path)
        a.reset(1)
        self.assertTrue(a.run(), a.reason)
        self.assertFalse(np.allclose(path, a.joint_path))
        self.assertTrue(
            a.grasped and a.lifted and a.released and a.on_floor and a.stable >= 0.4
        )

    def test_contact_near_visible_rubber(self):
        a = Agent()
        m, d = a.m, a.d
        seen = set()
        surfaces = {}
        # Points sampled on actual triangles (interior included), not only STL vertices.
        from scipy.spatial import cKDTree

        while a.phase < 7:
            a.step()
            for c in d.contact:
                if a.can_id not in c.geom:
                    continue
                for g in c.geom:
                    if g not in a.pads:
                        continue
                    side = ("left", "right")[a.pads[g]]
                    seen.add(side)
                    i = m.geom(side + "_rubber_hand_visual").id
                    k = m.geom_dataid[i]
                    start = m.mesh_vertadr[k]
                    v = m.mesh_vert[start : start + m.mesh_vertnum[k]]
                    local = (c.pos - d.geom_xpos[i]) @ d.geom_xmat[i].reshape(3, 3)
                    if k not in surfaces:
                        f = m.mesh_faceadr[k]
                        tri = v[m.mesh_face[f : f + m.mesh_facenum[k]]]
                        zone = tri.mean(axis=1) - local
                        tri = tri[np.linalg.norm(zone, axis=1) < 0.09]
                        weights = (
                            np.array(
                                [
                                    [x, y, 10 - x - y]
                                    for x in range(11)
                                    for y in range(11 - x)
                                ]
                            )
                            / 10
                        )
                        surfaces[k] = cKDTree((weights @ tri).reshape(-1, 3))
                    self.assertLess(surfaces[k].query(local)[0], 0.002)
                    body = m.geom_bodyid[g]
                    self.assertLess(
                        ((c.pos - d.xpos[body]) @ d.xmat[body].reshape(3, 3))[0], 0.064
                    )
            if a.phase in (4, 5, 6):
                self.assertTrue(all(a.palm))
        self.assertEqual(seen, {"left", "right"})

    def test_moved_can(self):
        a = Agent(seed=1)
        while a.phase == 0:
            a.step()
        a.d.joint("bottle_free").qpos[0] += 0.012
        mj.mj_forward(a.m, a.d)
        self.assertTrue(a.run(), a.reason)
        self.assertGreater(a.replans, 0)

    def test_inward_shift_stops_on_collision(self):
        a = Agent(seed=1)
        while a.phase == 0:
            a.step()
        a.d.joint("bottle_free").qpos[0] -= 0.012
        mj.mj_forward(a.m, a.d)
        self.assertFalse(a.run())
        self.assertGreater(a.replans, 0)
        self.assertTrue(a.collisions)
        self.assertFalse(a.released)

    def test_no_grip_no_success(self):
        a = Agent()
        a.press = 0.095
        self.assertFalse(a.run())
        self.assertFalse(a.grasped)
        self.assertEqual(a.phase, 10)
