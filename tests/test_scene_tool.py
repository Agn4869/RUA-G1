import base64
import json
import unittest
from unittest.mock import patch

from agent.scene_tool import observe_scene, summary


class SceneTest(unittest.TestCase):
    def scan(self, xs, ids=range(5)):
        frames = iter(dict(depth_raw=i, depth_f32le_m=base64.b64encode(bytes(4)),
                           shape=[1,1]) for i in ids)
        found = [dict(targets={} if x is None else {"can":dict(torso_m=[x,.1,0])})
                 for x in xs]
        with patch("agent.scene_tool.time.sleep"), patch("agent.scene_tool.locate",side_effect=found):
            return observe_scene(lambda:next(frames))

    def test_median(self):
        result = self.scan([.31,.30,.31,.305,.32])
        json.dumps(result,allow_nan=False)
        self.assertIn("31.0 cm",summary(result))
        self.assertFalse(result["motion_authorized"])
        self.assertFalse(result["rgb_depth_matched"])

    def test_no_stale_results(self):
        for data in (self.scan([.3]*4+[None]), self.scan([.3]*4+[.35]),
                     self.scan([.3], [1]*5)):
            self.assertNotIn("torso_m",data["targets"]["can"])
            self.assertNotIn("horizontal_m",data)
