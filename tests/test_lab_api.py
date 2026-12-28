"""HTTP loopback without SDK, ROS, publisher or attached hardware."""

import sys
import json
import os
import time
import threading
import secrets
import http.client
import unittest
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import patch
from io import StringIO
from contextlib import redirect_stdout
from test_lab import ARM, body, Limits

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "orin"))
import g1_client
from g1_control import hand_order, DRIVES
from g1_lab import Data, Lab, make_server
from tongyuan_g1_site.ticks import Ticks


class Api(unittest.TestCase):
    def test_hand_mapping(self):
        names = {k: "left_" + k + "_joint" for k in DRIVES}
        order = list(reversed(list(names.values())))
        self.assertEqual(hand_order("left", order, names), [5, 4, 3, 2, 1, 0])
        for invalid in ("left_index_distal_joint", "right_index_proximal_joint", order[-1]):
            with self.assertRaisesRegex(ValueError, "ACTIVE_JOINTS_ONLY"):
                hand_order("left", [invalid] + order[1:], names)

    def test_dry_cli_and_rejection(self):
        token = secrets.token_hex(24)
        data = Data()
        lab = Lab(data, Limits())
        with make_server(lab, NS(ticks=Ticks()), token, None, 0) as server:
            thread = threading.Thread(target=server.serve_forever, args=(0.01,), daemon=True)
            thread.start()
            try:
                port = server.server_port

                def request(path, payload, secret):
                    c = http.client.HTTPConnection("127.0.0.1", port, timeout=2)
                    try:
                        c.request(
                            "POST",
                            "/" + path,
                            json.dumps(payload),
                            {"Authorization": "Bearer " + secret},
                        )
                        r = c.getresponse()
                        return r.status, json.loads(r.read())
                    finally:
                        c.close()

                self.assertEqual(request("state", {}, "bad")[0], 409)
                data.body = body(time.monotonic())
                result = request("state", {}, token)
                self.assertFalse(result[1]["arm_enabled"])
                self.assertIsNone(result[1]["body"]["standing"])
                with (
                    patch.object(g1_client, "PORT", port),
                    patch.dict(os.environ, {"RUA_READ_TOKEN": token}),
                    patch.object(sys, "argv", ["g1", "step", "--action", json.dumps(ARM)]),
                    redirect_stdout(StringIO()) as out,
                ):
                    g1_client.main()
                self.assertEqual(json.loads(out.getvalue())["weight_slot"], 29)
                self.assertEqual(request("step", dict(action=ARM, dry_run=False), token)[0], 409)
                self.assertIsNone(lab.worker)
                self.assertTrue(request("stop", {}, token)[1]["stopped"])
                self.assertTrue(lab.stop.is_set())
            finally:
                server.shutdown()
                thread.join()

    def test_ticket_reuse_and_disconnect(self):
        data = Data()
        log = []
        arm = NS(send=lambda q, w: log.append((q, w)))
        lab = Lab(data, Limits(), arm=arm)
        data.body = body(time.monotonic())
        t = lab.rpc("step", dict(action=ARM), True)["ticket"]
        lab.pending = (*lab.pending[:2],time.monotonic()-60)
        cmd = dict(action=ARM, dry_run=False, ticket=t)
        lab.rpc("step", cmd, True)
        with self.assertRaises(ValueError):
            lab.rpc("step", cmd, True)
        lab.worker.join(7.0)
        self.assertFalse(lab.worker.is_alive())
        self.assertTrue(lab.stop.is_set())
        self.assertEqual(log[-1][1], 0.0)
        self.assertIn(lab.error, ("BODY_TIMEOUT", "HEARTBEAT_TIMEOUT"))
