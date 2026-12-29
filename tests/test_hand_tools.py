"""Offline tool contract and shared Revo trajectory tests."""
from pathlib import Path
import sys
import unittest

CLIENT = Path(__file__).resolve().parents[1] / "client"
sys.path.insert(0, str(CLIENT))
import hand_tools as tools
from hand_motion import hand_stages, PRE_GRASP


class HandTools(unittest.TestCase):
    def test_direct(self):
        self.assertEqual(tools.parse('hand_close("both", 37.5)').sides, ("left", "right"))
        for text in ['hand_close("left", False)', 'hand_close("left", 101)',
                     'hand_open("all")', 'hand_set_finger("left", "bad", 1)',
                     'hand_open(str("left"))', 'other("right")']:
            with self.assertRaises(ValueError):
                tools.parse(text)
        self.assertEqual(tools.immediate("左手停一下"), tools.hand_stop("left"))
        self.assertEqual(tools.immediate("停止双手"), tools.hand_stop("both"))

    def test_plan(self):
        step = dict(tool="hand_close", side="left", finger="none", percent=30)
        def plan(steps):
            return tools.infer(lambda *_: {"route":"hand","steps": steps}, "左手闭合30%")
        self.assertEqual(plan([step]), [tools.hand_close("left", 30)])
        for steps in ([], [step]*7, [dict(step,side="both")], [dict(step,percent=-1)],
                      [dict(step,percent=float("nan"))], [dict(step,tool="walk")],
                      [dict(step,force=1)], [dict(tool="hand_close",side="left")],
                      [step,dict(step,tool="hand_stop",percent=0)]):
            with self.assertRaises(ValueError):
                plan(steps)

    def test_semantic_route(self):
        def plan(route,steps):
            return tools.infer(lambda *_: dict(route=route,steps=steps),"握左手")
        self.assertEqual(plan("hand",[vars(tools.hand_close("left",100))]),[tools.hand_close("left",100)])
        self.assertIsNone(plan("general",[]))
        for route,steps in [("general",[vars(tools.hand_open("left"))]),("clarify",[]),("hand",[])]:
            with self.assertRaises(ValueError):
                plan(route,steps)

    def test_goals(self):
        q = [410, 700, 630, 540, 450, 360]
        def goal(call):
            cmd = call.command("left",q)
            return hand_stages(q,cmd["axis"],cmd["value"],cmd.get("pre_grasp",False))[-1]
        self.assertEqual(goal(tools.hand_open("left")), [0]*6)
        self.assertEqual(goal(tools.hand_pre_grasp("left")), list(PRE_GRASP))
        self.assertEqual(goal(tools.hand_close("both",100)), [1000]*6)
        self.assertEqual(goal(tools.hand_set_finger("left","index",30)), [410,700,300,540,450,360])
        self.assertEqual(q[2],630)

    def test_sdk_worker_compiles_without_running(self):
        parts = ["revo_pair.py","hand_motion.py","revo_live_device.py"]
        compile("\n".join((CLIENT/p).read_text(encoding="utf-8-sig") for p in parts),"worker","exec")

    def test_execution_log_saves_sdk_fields(self):
        import json
        from execution_log import Run
        cmd = tools.hand_close("left", 60).command("left", [0]*6)
        run = Run.hand(cmd)
        try:
            run.sample_frame([[100, 200, 300, 400, 500, 600], [1, 2, 3, 4, 5, 6], [10, 20, 30, 40, 50, 60], [0, 0, 2, 0, 0, 0]])
            run.finish("停止或中断", "检测到机械堵转", reason="stall")
            data = json.loads(run.path.read_text(encoding="utf8"))
            self.assertEqual(data["tool"], "hand_close")
            self.assertEqual(data["side"], "left")
            self.assertEqual(data["target"], [600]*6)
            self.assertEqual(data["actual"], [100, 200, 300, 400, 500, 600])
            self.assertEqual(data["speed"], [1, 2, 3, 4, 5, 6])
            self.assertEqual(data["current"], [10, 20, 30, 40, 50, 60])
            self.assertEqual(data["sdk_state"], [0, 0, 2, 0, 0, 0])
            self.assertEqual(data["reason"], "stall")
            self.assertEqual(data["detail"], "检测到机械堵转")
        finally:
            run.path.unlink(missing_ok=True)

    def test_device_worker_stop_ack_stale_stamp_and_idle_fault_isolation(self):
        import io, json
        src = (CLIENT / "hand_motion.py").read_text(encoding="utf-8-sig") + "\n" + (CLIENT / "revo_live_device.py").read_text(encoding="utf-8-sig")
        body = src.split("try:\n    with ExitStack()")[0]
        sent = []
        moved = []
        samples = {
            "left": [[0, 0, 0, 0, 0, 0], [0]*6, [0]*6, [0]*6],
            "right": [[1500, 0, 0, 0, 0, 0], [0]*6, [0]*6, [0]*6],
        }
        ns = {
            "__builtins__": __builtins__,
            "time": __import__("time"),
            "sys": type("S", (), {"stdin": None})(),
            "select": type("Sel", (), {"select": staticmethod(lambda r, w, x, t: (r, [], []))})(),
            "json": json,
            "check": lambda ok, msg: (_ for _ in ()).throw(RuntimeError(msg)) if not ok else None,
            "sample": lambda h, addr: samples["left"] if addr == 126 else samples["right"],
            "verify": lambda h, side: True,
            "move": lambda *a: moved.append(a),
            "stop": lambda *a: None,
            "send": lambda **kw: sent.append(kw),
        }
        import ctypes, sys as _sys, types
        orig_cdll = ctypes.CDLL
        orig_fcntl = _sys.modules.get("fcntl")
        class DummyLib:
            def __getattr__(self, name):
                return lambda *a: 0
        ctypes.CDLL = lambda *a, **kw: DummyLib()
        _sys.modules["fcntl"] = types.ModuleType("fcntl")
        try:
            exec(compile(body, "revo_live_device_test", "exec"), ns)
        finally:
            ctypes.CDLL = orig_cdll
            if orig_fcntl is None:
                _sys.modules.pop("fcntl", None)
            else:
                _sys.modules["fcntl"] = orig_fcntl

        ns["select"] = type("Sel", (), {"select": staticmethod(lambda r, w, x, t: (r, [], []))})()
        ns["sample"] = lambda h, addr: samples["left"] if addr == 126 else samples["right"]
        ns["verify"] = lambda h, side: True
        ns["move"] = lambda *a: moved.append(a)
        ns["stop"] = lambda *a: None
        ns["send"] = lambda **kw: sent.append(kw)
        lines = [
            json.dumps({"stop_motion": True, "side": "left"}) + "\n",
            json.dumps({"stamp": -1, "side": "left", "axis": -1, "value": 500, "base": [0]*6}) + "\n",
            "STOP\n",
        ]
        ns["sys"].stdin = io.StringIO("".join(lines))
        devices = {"left": (1, 126, "ttyUSB0"), "right": (2, 127, "ttyUSB1")}
        ns["run"](devices)

        reasons = [(m.get("reason"), m.get("side")) for m in sent if "error" in m]
        self.assertIn(("hardware_fault", "right"), reasons)
        self.assertIn(("user_stop", "left"), reasons)
        self.assertIn(("stale_command", "left"), reasons)
        self.assertEqual(moved, [])
        data_frames = [m["data"] for m in sent if "data" in m]
        self.assertTrue(data_frames and all("left" in f and "right" not in f for f in data_frames))
