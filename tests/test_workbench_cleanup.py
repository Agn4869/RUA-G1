"""Workbench wiring with local fixtures only. No bridge or motion requests."""
import base64
import sys
import time
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import numpy as np
from PyQt5.QtCore import Qt, QBuffer, QIODevice
from PyQt5.QtGui import QImage
from PyQt5.QtWidgets import QApplication
from test_lab import ROOT

sys.path[:0] = [str(ROOT/"client"), str(ROOT/"client/desk")]
from lab_panel import LabPanel
from lab_shell import JOINT_DRAFT, is_grasp_preview
from skydive_panel import SkydivePanel
from joint_controls import set_arm_draft


class WorkbenchTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.app = QApplication.instance() or QApplication([])

    def setUp(self):
        p = self.panel = LabPanel()
        p.timer.stop()
        p.async_call = Mock()
        sim = Mock()
        sim.agent = None
        sim.activity.release.isEnabled.return_value = False
        sky = self.sky = SkydivePanel(NS(real=p, agent=sim, emergency=Mock(),
                                        pages=NS(currentIndex=lambda: 1)))
        sky.setAttribute(Qt.WA_DontShowOnScreen)
        sky.show()
        sky.timer.stop()

    def tearDown(self):
        self.sky.hide()
        self.panel.active = self.panel.online = False
        for widget in (self.sky, self.panel):
            if widget.twin.r:
                widget.twin.r.close()
            widget.deleteLater()

    def test_shared_feed(self):
        p, sky = self.panel, self.sky
        p.active = p.online = True
        p.last = p.laststatus = time.monotonic()
        q = [0.] * 29
        p.st = {"camera": True, "body": {"q": q}}
        p.poll()
        p.async_call.assert_called_once()
        self.assertEqual(p.async_call.call_args.args[0], "multiview")
        buf = QBuffer()
        buf.open(QIODevice.WriteOnly)
        img = QImage(64, 48, QImage.Format_RGB888)
        img.fill(Qt.green)
        self.assertTrue(img.save(buf, "JPEG"))
        jpeg = bytes(buf.data())
        frame = dict(rgb_jpeg=base64.b64encode(jpeg), shape=[48,64],
                     depth_f32le_m=base64.b64encode(np.ones((48,64), "<f4").tobytes()))
        p.consume(p.generation-1, "multiview", frame, "")
        self.assertFalse(sky._frame_times)
        p.consume(p.generation, "multiview", frame, "")
        with patch.object(p.phone, "latest", return_value=jpeg), patch.object(sky.twin, "render_pose") as render:
            sky._tick()
            render.assert_called_once_with(q, None)
            self.assertIn("左掌", sky.palm_info.text())
        for tile in (sky.phone_tile, sky.rgb_tile, sky.depth_tile):
            self.assertFalse(tile._pix.isNull())
        sky.refresh(False)
        self.assertFalse(p.multi_view)
        self.assertFalse(sky._frame_times)
        p.camera_sample.emit(frame)
        self.assertIsNone(sky.rgb_tile._pix)

    def test_draft(self):
        p = self.panel
        with patch.object(p, "changed") as changed:
            set_arm_draft(p, [1.2, 0, 0, -2.3, 0, 0, 0])
            changed.assert_called_once()
            self.assertEqual(p.arm_sliders[3].value(), -23)
            self.assertEqual(p.arm_spins[0].value(), 1.2)
            with self.assertRaises(ValueError):
                set_arm_draft(p, [0]*6)

    def test_intents(self):
        self.assertEqual(JOINT_DRAFT.fullmatch("预演 右肩俯仰 +2°").groups(), ("右","肩俯仰","+2"))
        self.assertTrue(is_grasp_preview("仿真抓取果篮"))
        self.assertFalse(is_grasp_preview("把可乐罐放进果篮"))
