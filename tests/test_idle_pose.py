"""Local read-only posture sampling, including bridges without FSM telemetry."""

import unittest, sys, tempfile
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "client"))
import idle_pose

sys.path.pop(0)


class StaticTest(unittest.TestCase):
    def setUp(self):
        self.rec = idle_pose.Recorder()
        self.rec.start()
        self.b = dict(q=[0.2] * 29, dq=[0.0] * 29, tick=0, fsm_id=None)

    def feed(self, i):
        self.b["tick"] = i
        return self.rec.feed({"body": self.b}, self.rec.started + 0.2 * i)

    def test_unknown_mode_is_not_marked_verified(self):
        for i in range(9):
            obj = self.feed(i)
        self.assertEqual(obj["source"], "operator")
        with tempfile.TemporaryDirectory() as temp, patch.object(
            idle_pose, "PROFILE", Path(temp) / "idle.json"
        ):
            idle_pose.save(obj)
            self.assertEqual(idle_pose.load(), self.b["q"])

    def test_duplicate_moving_incomplete(self):
        for _ in range(10):
            self.assertIsNone(self.feed(1))
        self.b["dq"][8] = 0.3
        for i in range(10):
            self.assertIsNone(self.feed(i))
        self.b["dq"][8] = 0
        self.b["q"].pop()
        for i in range(10):
            self.assertIsNone(self.feed(i))

    def test_invalid_mode(self):
        self.b["fsm_id"] = 1
        with self.assertRaises(ValueError):
            self.feed(1)
        self.assertFalse(self.rec.active)

    def test_quiet_501(self):
        self.b["fsm_id"] = 501
        for i in range(9):
            obj = self.feed(i)
        self.assertEqual(obj["source"], "fsm501")
        self.assertEqual(obj["samples"], 9)
