"""Desktop reference: integrate no motion, compare static inverse dynamics only."""
import unittest
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj
from test_gravity import MODEL, UpperGravity, pose
from g1_control import TORQUE_CAP


class ReferenceTest(unittest.TestCase):
    def test_static_mujoco(self):
        root = ET.parse(MODEL).getroot()
        for link in root.findall("link"):
            for node in link.findall("visual")+link.findall("collision"):
                link.remove(node)
        root.remove(root.find("mujoco"))
        m = mj.MjModel.from_xml_string(ET.tostring(root,encoding="unicode"))
        self.assertEqual(m.nq,29)
        d = mj.MjData(m)
        g = UpperGravity(MODEL,1.)
        rng = np.random.default_rng(1222)
        for q in [pose(0.),pose(-np.pi/2),*rng.uniform(*m.jnt_range.T,size=(64,29))]:
            d.qpos[:] = q
            mj.mj_forward(m,d)
            expected = np.clip(d.qfrc_bias[12:],-np.asarray(TORQUE_CAP),TORQUE_CAP)
            np.testing.assert_allclose(g.torque(d.qpos.tolist()),expected,atol=1e-8,rtol=0)

