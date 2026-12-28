"""Offline wire compatibility only. Never loads a site driver or uses a hardware endpoint."""

from pathlib import Path
from types import SimpleNamespace as NS
import secrets
import sys
import tempfile
import threading
import time
import unittest
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
WORK = ROOT / "tests" / "fixtures"
sys.path[:0] = [str(ROOT / "orin"), str(WORK)]
from g1_bridge import Bridge
from run_g1_bare import LeaseClient, ControlTier
from tongyuan_rua.platforms.unitree_g1.model import Kinematics
from tongyuan_rua.platforms.unitree_g1.safety_gate import SafetyGate


class Loopback(unittest.TestCase):
    def test_reader_and_freeze(self):
        model = Kinematics(
            WORK / "smoke_assets/g1_29dof_mode_15_brainco_hand.urdf", "brainco_revo2"
        )
        K = [[140.0, 0.0, 80.0], [0.0, 140.0, 60.0], [0.0, 0.0, 1.0]]
        mount = [[0, 0, 1, 0.06], [-1, 0, 0, 0.02], [0, -1, 0, 0.43], [0, 0, 0, 1]]
        head = dict(
            model="D435i",
            size=[160, 120],
            depth=True,
            K=K,
            parent_T_optical=mount,
            serial="synthetic",
            optical_frame="head_optical",
            registration_id="smoke",
        )
        gate = SafetyGate(model, "readonly", cameras={"head": head}, clock=time.perf_counter)
        self.addCleanup(gate.close)
        token = secrets.token_hex(32)
        with tempfile.TemporaryDirectory() as folder:
            bridge = Bridge(gate, Path(folder), token)
            with bridge.server(0) as server:
                thread = threading.Thread(target=server.serve_forever, args=(0.01,), daemon=True)
                thread.start()
                try:
                    client = LeaseClient(
                        NS(mode="readonly", hand="brainco_revo2"),
                        server.server_port,
                        token,
                        None,
                        Path(folder),
                    )
                    with client.lease(time.monotonic() + 5):
                        for i in range(1, 4):
                            now = gate.clock()
                            msg = NS(
                                tick=i,
                                mode_pr=0,
                                imu_state=NS(rpy=[0.0] * 3),
                                motor_state=[NS(q=0.0, dq=0.0, motorstate=0) for _ in range(29)],
                            )
                            self.assertTrue(
                                gate.body(
                                    msg,
                                    stamp=now,
                                    standing=True,
                                    estop=False,
                                    faults=[0] * 29,
                                    temperature_c=[25.0] * 29,
                                    fsm_id=501,
                                ),
                                gate.fault,
                            )
                            for side in model.drives:
                                self.assertTrue(
                                    gate.hand(side, stamp=now, raw=i, q=[0.0] * 6, dq=[0.0] * 6),
                                    gate.fault,
                                )
                            self.assertTrue(
                                gate.camera(
                                    "head",
                                    stamp=now,
                                    raw=i,
                                    tf_stamp=now,
                                    serial="synthetic",
                                    optical_frame="head_optical",
                                    registration_id="smoke",
                                    K=K,
                                    T=model.fk("torso", [0.0] * 29) @ mount,
                                    depth_stamp=now,
                                    depth_frame="head_optical",
                                    depth=np.ones((120, 160)),
                                    rgb=np.full((120, 160, 3), 120, np.uint8),
                                ),
                                gate.fault,
                            )
                            time.sleep(0.014)
                        self.assertEqual(client.discover()[0].control_tier, ControlTier.C0_READONLY)
                        _, state, frames, _ = client.observe()
                        self.assertEqual(len(state["body"]["q"]), 29)
                        for side in ("left", "right"):
                            self.assertEqual(len(state["hand_" + side]["q"]), 6)
                        self.assertEqual(frames["head"].depth.shape, (120, 160))
                        self.assertEqual(frames["head"].rgb.shape, (120, 160, 3))
                        for path in ("command", "reset", "preview"):
                            with self.assertRaisesRegex(Exception, "G1_RPC_DENIED:" + path):
                                client.rpc(path)
                        time.sleep(0.14)
                        with self.assertRaisesRegex(Exception, "G1_RPC_DENIED:observe"):
                            client.observe()
                        self.assertIsNone(gate.site)
                        self.assertFalse(gate.executed)
                finally:
                    server.shutdown()
                    thread.join()
