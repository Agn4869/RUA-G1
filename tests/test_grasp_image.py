import base64
import json
import sys
import unittest
from pathlib import Path
from unittest.mock import patch, MagicMock
import cv2
import numpy as np

from agent.scene_tool import observe_scene
from agent.grasp_policy import decide


class ImageTests(unittest.TestCase):
    def test_missing_latest_rgb(self):
        frames=iter([dict(rgb_jpeg="old",raw=1)]*4+[{}])
        with patch("agent.scene_tool.time.sleep"), patch("agent.scene_tool.color_boxes") as decode:
            scene=observe_scene(lambda:next(frames))
        decode.assert_not_called()
        self.assertFalse(scene["rgb_available"])

    def test_images(self):
        desk = str(Path(__file__).resolve().parents[1] / "client/desk")
        with patch.object(sys, "path", [desk]+sys.path):
            import secure_ai
            import ai_settings as ai
        photo = np.full((180,320,3), 125, np.uint8)
        photo[35:95,120:155] = [0,0,250]
        frame = dict(raw=17,rgb_jpeg=base64.b64encode(cv2.imencode(".jpg",photo)[1]))
        pictures = []
        with patch("agent.scene_tool.time.sleep"):
            ids=iter(range(5))
            scene = observe_scene(lambda:dict(frame,rgb_stamp=next(ids)),on_image=pictures.append)
        self.assertEqual(scene["rgb_id"],4)
        self.assertEqual(len(pictures),1)
        self.assertNotIn("rgb_jpeg",json.dumps(scene))
        scene["targets"] = {k:dict(torso_m=[.35,.1,0.]) for k in ("can","basket")}
        text = json.dumps(dict(tool="stop",opening_mm=103,height_mm=23,shift_mm=0,reason="test"))
        for protocol,host in [("chat","https://example.org/v1"),
                              ("responses","https://example.org/v1"),
                              ("responses","https://figure.jiangsuocean.cn/v1")]:
            cfg = ai.Config(host,"mock",protocol)
            conn = MagicMock()
            response = conn.getresponse.return_value
            response.status = 200
            response.read.return_value = json.dumps(dict(output_text=text,choices=[dict(message=dict(content=text))])).encode()
            message = dict(type="message",content=[dict(type="output_text",text=text)])
            event = dict(type="response.completed",response=dict(status="completed",output=[message]))
            response.readline.return_value = b"data: "+json.dumps(event).encode()
            with patch.object(ai,"load_config",return_value=cfg), patch.object(ai,"_saved_key",return_value="mock-token"), patch.object(ai.http.client,"HTTPSConnection",return_value=conn):
                fn = ai.get_transport(image=pictures[0],expected=cfg)
                for _ in range(2):
                    self.assertIsNone(decide(fn,scene,[])[0])
                self.assertEqual(conn.request.call_count,2)
                for call in conn.request.call_args_list:
                    body = json.loads(call.args[2])
                    parts = body["messages" if protocol=="chat" else "input"][0]["content"]
                    uri = parts[1]["image_url"]
                    if protocol=="chat":
                        uri = uri["url"]
                    self.assertEqual(uri,"data:image/jpeg;base64,"+base64.b64encode(pictures[0]).decode())
                    self.assertNotIn("mock-token",str(body))
