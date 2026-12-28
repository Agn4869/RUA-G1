import unittest
import numpy as np
from agent.spatial import locate, candidate, describe


class SpatialTest(unittest.TestCase):
    def test_bad_frames(self):
        for k in (None, np.zeros((3,3)), np.eye(3)):
            with self.assertRaises(ValueError):
                locate(np.zeros((480,848)), k)

    def test_partial_can(self):
        theta = np.linspace(2,4.3,400)
        arc = np.column_stack([np.cos(theta), np.sin(theta)])*.033
        a = np.linspace(0, 2*np.pi, 400)
        lid = np.column_stack([np.cos(a),np.sin(a)])*.029
        obj = candidate(np.vstack([arc,lid])+[.5,-.2], np.repeat([.07,.116],400))
        self.assertEqual(obj[0], "can")
        np.testing.assert_allclose(obj[1], [.5,-.2], atol=.001)

    def test_rim_and_spacing(self):
        theta = np.linspace(0,2*np.pi,800)
        rim = np.column_stack([.13*np.cos(theta),.15*np.sin(theta)])
        self.assertIsNone(candidate(rim, np.full(800,.145)))
        z = np.full(800,.145)
        z[:50] = .28
        self.assertEqual(candidate(rim,z)[0],"basket")
        text = describe({"targets":{"can":{"torso_m":[.4,.2,0]},
                                    "basket":{"torso_m":[.7,-.2,.1]}}})
        self.assertIn("50.0 cm",text)
