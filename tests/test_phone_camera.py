"""Loopback only. No camera, robot, cloud model or LAN listener required."""
import base64
import http.client
import io
import os
from pathlib import Path
import ssl
import sys
import tempfile
import time
import unittest
from unittest.mock import patch

import av
import numpy as np
from PIL import Image

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"client"))
from phone_camera import Receiver
from agent.rgbd import paired_scene, with_phone, measure
from agent.task_video import TaskVideo
from agent.run_audit import RunAudit


def jpeg(color):
    buf = io.BytesIO()
    Image.new("RGB",(480,320),color).save(buf,"JPEG")
    return buf.getvalue()


class PhoneCamera(unittest.TestCase):
    def setUp(self):
        self.now = 0
        self.server = Receiver("127.0.0.1",0,lambda:self.now).start()
        self.addCleanup(self.server.stop)

    def send(self, data=None, route=None, mime="image/jpeg"):
        sock = http.client.HTTPSConnection("127.0.0.1", self.server.server_port,timeout=3,
                                            context=ssl._create_unverified_context())
        try:
            sock.request("GET" if data is None else "POST",route or self.server.route,
                         data, {"Content-Type":mime})
            reply = sock.getresponse()
            return reply.status, reply.read()
        finally:
            sock.close()

    def test_pair_validate_and_expire(self):
        self.assertEqual(self.send(route="/")[0],404)
        status,page = self.send()
        self.assertEqual(status,200)
        self.assertIn(b"environment",page)
        self.assertIn(b"getUserMedia",page)
        self.assertEqual(self.send(jpeg("red"),"/wrong")[0],403)
        self.assertEqual(self.send(b"x",mime="text/plain")[0],415)
        self.assertEqual(self.send(b"bad")[0],400)
        self.assertIsNone(self.server.latest())
        for color in ("red","blue"):
            data = jpeg(color)
            self.assertEqual(self.send(data)[0],204)
            self.assertEqual(self.server.latest(),data)
        self.now = 2
        self.assertIsNone(self.server.latest())

    def test_triple_preserves_measure_and_dual_fallback(self):
        scene,pair = paired_scene(np.zeros((54,96,3),np.uint8),np.ones((54,96)),np.eye(3))
        before = measure(scene,[[500,500]])
        self.send(jpeg("red"))
        triple = with_phone(pair,self.server.latest(),scene)
        w,h = Image.open(io.BytesIO(pair)).size
        image = Image.open(io.BytesIO(triple))
        self.assertGreater(image.height,h)
        self.assertGreater(image.getpixel((w//2,h+300))[0],220)
        self.assertEqual(measure(scene,[[500,500]]),before)
        self.now = 2.1
        for unavailable in (self.server.latest(),b"bad"):
            self.assertIs(with_phone(pair,unavailable,scene),pair)

    def test_mp4_live_switch_and_finalize(self):
        with tempfile.TemporaryDirectory() as root, patch.dict(os.environ, RUA_AGENT_AUDIT_DIR=root):
            audit = RunAudit("live","offline")
            self.send(jpeg("red"))
            rec = TaskVideo(audit,self.server.latest)
            try:
                rec.label = "第 2 轮 · move_palms_to · 靠近目标"
                rec.update(dict(rgb_jpeg=base64.b64encode(jpeg("blue")),raw=1))
                time.sleep(.8)
                self.now = 3
                time.sleep(.6)
            finally:
                rec.stop()
                rec.worker.join(5)
            self.assertFalse(rec.worker.is_alive())
            with av.open(str(audit.path/"video.mp4")) as movie:
                frames = [f.to_image() for f in movie.decode(video=0)]
            self.assertGreaterEqual(len(frames),4)
            self.assertTrue(any(f.getpixel((1024,360))[0]>190 and f.getpixel((380,360))[2]>190 for f in frames))
            self.assertGreater(frames[-1].getpixel((640,360))[2],190)
            self.assertLess(frames[-1].getpixel((1024,360))[0],80)
            self.assertGreater(max(frames[-1].crop((0,678,650,720)).convert("L").getdata()),150)


    def test_workbench_task_transport_and_pause(self):
        from types import SimpleNamespace as NS
        import lab_panel as ui
        app = ui.QApplication.instance() or ui.QApplication(["offline","-platform","offscreen"])
        panel = ui.LabPanel()
        panel.timer.stop()
        panel.twin.render_pose = lambda *a,**kw: None
        panel.online = True
        panel.step_token = "offline"
        panel.cancel.clear()
        panel.phone.receiver = self.server
        self.send(jpeg("red"))
        depth = np.ones((32,48),dtype="<f4")
        frame = dict(rgb_jpeg=base64.b64encode(jpeg("blue")).decode(),raw=1,stamp=1,
                     depth_f32le_m=base64.b64encode(depth).decode(),shape=depth.shape,
                     depth_K=np.eye(3).tolist())
        def mock_post(port,token,path,*args,**kwargs):
            self.assertIn(path,("frame","state"))
            return frame if path=="frame" else dict(body=dict(q=[0.]*29))
        calls, images = {}, []
        panel.async_call = lambda name,fn: calls.update({name:fn})
        def capture(image,expected):
            images.append(Image.open(io.BytesIO(image)).height)
            return lambda *a:None
        cfg = NS(load_config=lambda:"offline",get_transport=capture)
        with tempfile.TemporaryDirectory() as root, patch.dict(os.environ,RUA_AGENT_AUDIT_DIR=root), patch.dict(
                sys.modules,ai_settings=cfg),patch.object(ui,"post",mock_post),patch.object(
                ui.QMessageBox,"question",return_value=ui.QMessageBox.Yes),patch(
                "agent.live_agent.decide_step",return_value={"tool":"done","reason":"offline"}) as decide:
            self.assertTrue(panel.begin_task("观察并报告"))
            rec = panel.live_task["video"]
            try:
                calls["scene"]()
                self.assertTrue(decide.call_args.args[1]["third_view"])
                self.now = 3
                frame["raw"] = 2
                calls["scene"]()
                self.assertFalse(decide.call_args.args[1]["third_view"])
                self.assertGreater(images[0],images[1])
                self.assertIsNotNone(rec.head)
            finally:
                panel.finish_task("暂停")
                rec.worker.join(5)
                panel.phone.receiver = None
                panel.deleteLater()
                app.processEvents()
            self.assertTrue(rec.stop_event.is_set())
            self.assertTrue((rec.audit.path/"video.mp4").is_file())

    def test_live_layouts(self):
        import lab_panel as ui
        app = ui.QApplication.instance() or ui.QApplication(["offline","-platform","offscreen"])
        panel = ui.LabPanel()
        panel.timer.stop()
        panel.twin.render_pose = lambda *a,**k:None
        panel.setAttribute(ui.Qt.WA_DontShowOnScreen)
        panel.resize(1400,800)
        panel.show()
        tiles = panel.tiles
        tiles.activate(True)
        app.processEvents()
        try:
            for idx,count in enumerate((4,2,4,4,1,0)):
                tiles.choice.setCurrentIndex(idx)
                visible = [t.geometry() for t in tiles.tiles if t.isVisible()]
                self.assertEqual(len(visible),count)
                for i,rect in enumerate(visible):
                    self.assertTrue(panel.twin.rect().contains(rect))
                    self.assertFalse(any(rect.intersects(r) for r in visible[:i]))
            tiles.choice.setCurrentIndex(0)
            tiles.open(2)
            self.assertEqual(panel.view.currentIndex(),2)
            self.assertEqual(panel.visual_tabs.currentIndex(),1)
            tiles.activate(False)
            self.assertTrue(tiles.choice.isHidden())
            self.assertFalse(tiles.timer.isActive())
        finally:
            panel.hide()
            panel.deleteLater()
            app.processEvents()
