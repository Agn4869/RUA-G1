import base64
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch

import cv2
import numpy as np

from agent.vision_adapter import PendingFrame, detector, measure
from client.desk.task_manager import TaskManager
from navigation.diagnostics import Stream
from navigation.record import record
from navigation.rgbd import FrameBundle


def sample(depth=None, **kwargs):
    depth = np.ones((12, 16), "<f4") if depth is None else depth
    rgb = cv2.imencode(".jpg", np.zeros((12, 16, 3), np.uint8))[1]
    row = {
        "stamp": 10.0,
        "depth_stamp": 10.002,
        "raw": 1,
        "depth_raw": 2,
        "clock": "global",
        "rectification": "native",
        "coeffs": [0] * 5,
        "shape": [12, 16],
        "K": [[10, 0, 8], [0, 10, 6], [0, 0, 1]],
        "rgb_jpeg": base64.b64encode(rgb),
        "depth_f32le_m": base64.b64encode(depth),
    }
    row.update(kwargs)
    return FrameBundle.decode(row, "mock", "optical", "pose1")


class RGBD(unittest.TestCase):
    def setUp(self):
        self.d = NS(
            mask=np.ones((12, 16), np.uint8),
            class_name="fixture",
            confidence=0.9,
            bbox=(0, 0, 16, 12),
        )
        self.result = NS(image_width=16, image_height=12, detections=[self.d])

    def test_bad_pair(self):
        for bad in (
            {"clock": "arrival"},
            {"registered": False},
            {"depth_stamp": 11.0},
            {"shape": [16, 12]},
            {"rectification": "approx_modified_brown"},
            {"clock": "split"},
            {"coeffs": [1] * 5},
            {"stamp": float("nan")},
        ):
            with self.assertRaises(ValueError):
                sample(**bad)

    def test_metric(self):
        frame = sample()
        self.assertFalse(frame.depth_m.flags.writeable)
        self.assertEqual(measure(frame, self.d)["center_xyz"][2], 1.0)
        for z in (
            np.zeros((12, 16), "<f4"),
            np.full((12, 16), np.nan, "<f4"),
            np.tile(np.array([1, 2], "<f4"), (12, 8)),
        ):
            self.assertNotIn("center_xyz", measure(sample(z), self.d))
        self.d.mask = None
        self.assertEqual(measure(frame, self.d)["status"], "rejected")

    def test_stale(self):
        p = PendingFrame()
        t, _ = p.submit(sample())
        new, _ = p.submit(sample(raw=4))
        with self.assertRaises(ValueError):
            p.accept(t, self.result, "pose1")
        self.assertEqual(p.accept(new, self.result, "pose1")[0]["status"], "camera_only")
        with self.assertRaises(ValueError):
            p.accept(new, self.result, "pose1")
        t, _ = p.submit(sample())
        with self.assertRaises(ValueError):
            p.accept(t, self.result, "pose2")
        with patch("agent.vision_adapter.time.monotonic", side_effect=[1.0, 2.0]):
            t, _ = p.submit(sample())
            with self.assertRaises(ValueError):
                p.accept(t, self.result, "pose1")

    def test_missing_model(self):
        with tempfile.TemporaryDirectory() as d, self.assertRaises(FileNotFoundError):
            detector(d, d)


def node(a, *deps):
    return {
        "action_id": a,
        "task_id": "t" + a,
        "skill_id": "lift",
        "robot_id": "sim",
        "depends_on": list(deps),
        "args": {},
    }


class Graph(unittest.TestCase):
    def setUp(self):
        self.m = TaskManager("sim", {"lift"})

    def test_invalid(self):
        for nodes in (
            [node("a"), node("a")],
            [node("a", "b")],
            [node("a", "a")],
            [node("a", "b"), node("b", "a")],
            [node("a"), node("b")],
            [dict(node("a"), skill_id="not_registered")],
        ):
            with self.assertRaises(ValueError):
                self.m.revise(nodes)
            self.assertEqual(self.m.revision, 0)

    def test_append_and_edit(self):
        m = self.m
        t = m.begin_preview("a", m.revise([node("a")]))
        m.revise([node("b", "a"), node("c", "b", "a")])
        m.revise([dict(node("b", "a"), args={"x": 1})])
        self.assertFalse(m.finish((t[0], 3, "a"), "verified", "wrong"))
        self.assertTrue(m.finish(t, "verified", {"mock": True}))
        self.assertEqual([s["status"] for s in m.steps()], ["verified", "ready", "blocked"])
        with self.assertRaises(ValueError):
            m.revise([node("a")])
        with self.assertRaises(ValueError):
            m.begin_preview("b", 1)
        self.assertFalse(m.finish(t, "verified", "late"))
        m.steps()[0]["receipt"].clear()
        self.assertTrue(m.steps()[0]["receipt"])

    def test_failed_dependency(self):
        for state in ("failed", "unknown", "stopped"):
            m = TaskManager("sim", {"lift"})
            t = m.begin_preview("a", m.revise([node("a"), node("b", "a")]))
            self.assertTrue(m.finish(t, state, "mock"))
            self.assertEqual(m.steps()[1]["status"], "blocked")
            with self.assertRaises(ValueError):
                m.begin_preview("b", 1)

    def test_stop_reconnect(self):
        m = self.m
        t = m.begin_preview("a", m.revise([node("a")]))
        self.assertEqual(t, m.cancel())
        self.assertFalse(m.finish(t, "verified", "late"))
        self.assertEqual(m.steps()[0]["status"], "stopping")
        self.assertTrue(m.finish(t, "stopped", "confirmed"))
        with self.assertRaises(ValueError):
            m.revise([node("b", "a")])
        fresh = TaskManager("sim", {"lift"})
        fresh.begin_preview("a", fresh.revise([node("a")]))
        self.assertFalse(fresh.finish(t, "verified", "late"))

    def test_workbench_review(self):
        import sys

        from PyQt5.QtWidgets import (
            QApplication,
            QDialog,
            QPlainTextEdit,
            QPushButton,
            QWidget,
        )

        from client import p0_review
        from client.desk.execution_panel import ExecutionPanel

        root = Path(__file__).resolve().parents[2]
        with patch.object(sys, "path", [str(root / "client"), *sys.path]):
            from workbench import Records
        app = QApplication.instance() or QApplication([])
        host = QWidget()
        host.logs = Records()
        host.sim = NS(
            local=True, skillsPane=NS(snapshot=lambda: ("office", {"lift", "navigate"}, {}))
        )
        p0_review.attach(host)
        buttons = {b.text(): b for b in host.logs.findChildren(QPushButton)}
        with (
            tempfile.TemporaryDirectory() as tmp,
            patch.object(p0_review.QMessageBox, "warning") as warning,
        ):
            path = Path(tmp) / "report.json"
            path.write_text('{"mode":"offline","source":"mock","topics":{}}')
            combo = next((root / "client" / "desk" / "组合示例").glob("*.json"))
            with patch.object(
                p0_review.QFileDialog,
                "getOpenFileName",
                side_effect=[(str(path), ""), (str(combo), "")],
            ):
                buttons["离线诊断"].click()
                buttons["组合预演"].click()
                app.processEvents()
                warning.assert_not_called()
                self.assertIn("mock", host.findChild(QPlainTextEdit).toPlainText())
                self.assertEqual(len(host.findChild(ExecutionPanel).entries), 2)
                for d in host.findChildren(QDialog):
                    d.close()
        host.logs.close()
        host.close()

    def test_panel(self):
        from PyQt5.QtWidgets import QApplication

        from client.desk.execution_panel import ExecutionPanel

        app = QApplication.instance() or QApplication([])
        panel = ExecutionPanel()
        self.m.revise([node("a"), node("b", "a")])
        for event in self.m.events(1, "00:00"):
            panel.push(event)
        app.processEvents()
        self.assertEqual(len(panel.entries), 2)
        panel.close()


class ReadOnly(unittest.TestCase):
    def test_no_record(self):
        with self.assertRaises(PermissionError):
            record("/tmp/test", ["/cmd_vel"], 1, 100)
        with patch("navigation.record.subprocess.Popen") as start:
            with (
                patch.dict("os.environ", ROS_DISTRO="jazzy"),
                self.assertRaises((ValueError, PermissionError)),
            ):
                record("/tmp/test", ["/cmd_vel"], 1, 100, authorized=True)
            start.assert_not_called()

    def test_stationary_imu(self):
        stream = Stream()
        for x in (1.0, 3.0):
            v = NS(x=x, y=0.0, z=0.0)
            stream.add(
                NS(
                    header=NS(frame_id="imu", stamp=NS(sec=int(x), nanosec=0)),
                    angular_velocity=v,
                    linear_acceleration=v,
                ),
                int(x * 1e9) + 1000000,
                True,
                True,
            )
        r = stream.report()
        self.assertAlmostEqual(r["stationary_std_gyro_accel"][0], 2**0.5)
        self.assertEqual(r["hz"], 0.5)
        self.assertEqual(r["max_record_lag_ms"], 1.0)

    def test_stream(self):
        stream = Stream()
        for ns in (100, 200, 200, 150):
            stream.add(NS(header=NS(frame_id="lidar", stamp=NS(sec=1, nanosec=ns))), 0)
        report = stream.report()
        self.assertEqual(report["counts"]["duplicate"], 1)
        self.assertEqual(report["counts"]["out_of_order"], 1)
        self.assertIsNone(report["hz"])
        self.assertIsNone(report["max_record_lag_ms"])
        self.assertIsNone(report["offset_time_ns"])
