"""Local, single-session G1 observation bridge. No writer."""

import argparse
import base64
from dataclasses import asdict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import secrets
import signal
import threading
import time


import yaml

from tongyuan_rua import __version__
from tongyuan_rua.core import audit
from tongyuan_rua.core.audit import check
from tongyuan_rua.platforms.unitree_g1 import open_site

from tongyuan_rua.providers.base import decode


def pack(f):
    def encode(a):
        return base64.b64encode(a.tobytes()).decode("ascii")

    return dict(
        K=f.K.tolist(),
        T=f.T.tolist(),
        rgb=encode(f.rgb),
        depth=None if f.depth is None else encode(f.depth.astype("<f4")),
    )


class Bridge:
    def __init__(self, gate, folder, read):
        self.g, self.folder = gate, folder
        self.read = read
        check(gate.mode == "readonly" and gate.site is None, "READONLY_REQUIRED")
        keys = [read]
        check(
            all(isinstance(k, str) and k.isascii() and len(k) >= 32 and k.isalnum() for k in keys)
            and len(set(keys)) == len(keys),
            "REQUIRE_DISTINCT_LOCAL_SECRETS",
        )
        self.owner = None
        self.busy = threading.Lock()
        self.closed = threading.Event()
        self.calibration = audit.fingerprint(
            dict(
                cameras=gate.cameras,
                urdf=gate.model.sha256,
                effector=gate.model.end_effector,
                policy=asdict(gate.policy),
            )
        )

    def status(self):
        g = self.g
        with g.lock:
            return dict(
                mode=g.mode,
                session=g.session,
                latched=g.latched,
                fault=g.fault,
                motion_profile=getattr(g.site.io, "motion_profile", None) if g.site else None,
                validated=bool(g.site and g.site.validated),
                generation=g.safety_generation,
                stop_pending=bool(g.stopping),
                stop_failed=g.stop_failed,
                calibration=self.calibration,
                end_effector=g.model.end_effector,
                urdf_sha256=g.model.sha256,
                loco_backend=(
                    getattr(g.site.io, "loco_backend", None)
                    if g.site and g.policy.enabled
                    else None
                ),
                enable_loco=g.policy.walk,
                enable_posture=g.policy.posture,
            )

    def stop(self):
        self.closed.set()
        self.g.trip()
        until = time.monotonic() + self.g.WATCHDOG
        while self.g.stopping and time.monotonic() < until:
            time.sleep(0.002)
        return self.status()

    def rpc(self, path, req, auth, write):
        g = self.g
        if not secrets.compare_digest(auth, "Bearer " + self.read):
            raise PermissionError
        check(g.mode == "readonly" and g.site is None, "READONLY_REQUIRED")
        if path == "stop":
            return self.stop()  # independent of the command lane and reset rotation
        with g.lock:
            check(not self.closed.is_set(), "CLOSED")
            if path == "hello":
                check(self.owner is None and req["mode"] == "readonly", "MODE_OR_OWNER")
                self.owner = secrets.token_hex(24)
                return dict(self.status(), owner=self.owner)
            if not self.owner or req.get("owner") != self.owner or req.get("session") != g.session:
                raise PermissionError
            if path == "beat":
                g.heartbeat(g.session, req["index"])
                return self.status()
        check(self.busy.acquire(False), "BUSY")
        try:
            check(path in ("discover", "observe"), "READ_ONLY")
            check(not g.latched and not g.poisoned, "LOCKED")
            if path == "discover":
                return dict(self.status(), pcc=g.discover().to_dict())
            if path == "observe":
                t, state, frames, pcc = g.observe(reader=True)
                return dict(
                    self.status(),
                    ticket=asdict(t),
                    state=state,
                    pcc=pcc.to_dict(),
                    frames={k: pack(f) for k, f in frames.items()},
                    fk={s: g.model.fk(s, state["body"]["q"]).tolist() for s in ("left", "right")},
                )
        finally:
            self.busy.release()

    def server(self, port):
        owner = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *_):
                pass

            def setup(self):
                super().setup()
                self.connection.settimeout(5)

            def do_POST(self):
                try:
                    n = int(self.headers["Content-Length"])
                    check(0 < n <= 262144 and not self.headers.get("Origin"), "REQUEST")
                    req = decode(self.rfile.read(n))
                    obj = owner.rpc(
                        self.path[1:],
                        req,
                        self.headers.get("Authorization", ""),
                        self.headers.get("X-Motion", ""),
                    )
                    data = json.dumps(obj, allow_nan=False, separators=(",", ":")).encode()
                except PermissionError:
                    self.send_error(403)
                    return
                except Exception:
                    self.send_error(409)
                    return
                self.send_response(200)
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(data)

        return ThreadingHTTPServer(("127.0.0.1", port), Handler)


def serve_accepted_gate(gate, folder):
    """Operator-owned process may supply an independently accepted, start-locked open_site gate."""
    env = os.getenv
    bridge = Bridge(gate, folder, env("RUA_READ_TOKEN"))
    with bridge.server(18839) as server:
        print("G1", gate.mode, "127.0.0.1:18839; single session. Ctrl+C -> latch.", flush=True)
        # Do not tear down HardwareIO or exit before the stop ACK / outstanding handler returns.
        # Latch first in finally, before server_close waits for the handlers.
        server.daemon_threads = False
        server.timeout = 0.1
        try:
            while not bridge.closed.is_set():
                server.handle_request()
        finally:
            if not bridge.closed.is_set():
                bridge.stop()


def main():
    # Keep the old startup spelling. The diagnostic protocol does not fabricate
    # the standing and emergency inputs required by the dev7 motion gate.
    from g1_lab import serve

    parser = argparse.ArgumentParser(allow_abbrev=False)
    parser.add_argument("stage", choices=("readonly",))
    args = parser.parse_args()
    args.enable_arm = args.enable_hand = False
    args.site = os.environ["RUA_SITE_CONFIG"]
    serve(yaml.safe_load(Path(args.site).read_bytes()), args)


if __name__ == "__main__":
    main()
