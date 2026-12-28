"""Manual regression check via --lab-test. Ephemeral loopback fixture; no actuator routes."""

from pathlib import Path
import io, json, base64, threading, time, traceback, secrets, os
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import numpy as np
from PIL import Image
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QApplication


def exercise(qt, w):
    folder = Path(__file__).resolve().parents[1] / "audit"
    folder.mkdir(exist_ok=True)
    log = folder / "lab-test.txt"
    log.write_text("start\n", encoding="utf8")

    def note(s):
        with log.open("a", encoding="utf8") as f:
            f.write(s + "\n")

    started = time.monotonic()
    key = secrets.token_hex(32)
    visited = []

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_POST(self):
            req = json.loads(self.rfile.read(int(self.headers["Content-Length"])))
            if self.headers.get("Authorization") != "Bearer " + key:
                self.send_error(403)
                return
            visited.append(self.path)
            if self.path == "/state":
                data = dict(
                    body=dict(tick=100, mode_pr=0, q=[0.1] * 29, dq=[0] * 29, rpy=[0] * 3),
                    camera={"raw": 1},
                    hands={k: dict(q=[0.2] * 6) for k in ("left", "right")},
                    latched=False,
                    busy=False,
                    arm_enabled=False,
                    hand_enabled=False,
                )
            elif self.path == "/frame":
                buf = io.BytesIO()
                image = Image.new("RGB", (320, 240), "#315f92")
                image.paste("#df1820", (60, 80, 104, 150))
                image.save(buf, "JPEG")
                data = dict(
                    raw=1,
                    clock="split", registered=False,
                    shape=[240, 320],
                    rgb_jpeg=base64.b64encode(buf.getvalue()).decode(),
                    depth_f32le_m=base64.b64encode(np.ones((240, 320), np.float32).tobytes()).decode(),
                )
            elif self.path == "/step" and req["dry_run"]:
                data = dict(
                    plan=dict(
                        kind="arm",
                        start=[0.1] * 17,
                        target=[0.1] * 3 + [0.11] + [0.1] * 13,
                        limits_verified=True,
                    )
                )
            else:
                self.send_error(409)
                return
            raw = json.dumps(data).encode()
            self.send_response(200)
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

    server = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    import lab_panel

    real = lab_panel.post
    lab_panel.post = lambda port, *a, **kw: real(server.server_port, *a, **kw)
    phase = 0

    def shot(name):
        snap = w.grab()
        snap.scaledToWidth(1000).save(str(folder / (name + ".png")))

    def tick():
        nonlocal phase
        try:
            if time.monotonic() - started > 43:
                raise TimeoutError((phase, w.status.text(), w.real.info.text(), w.real.result.text()))
            r = w.real
            if phase == 0 and w.sim.data and w.sim.session and not w.sim.blocked():
                note("sim OK " + str(w.sim.data.f.rgb.shape))
                shot("lab-sim")
                w.tabs[1].click()
                assert w.pages.currentIndex() == 1 and w.sim.session is None
                shot("lab-disconnected")
                assert r.host.text() == "G1" and not r.secret.text()
                lab_panel.bridge_token = lambda host: key if host == "G1" else None
                open_local = r.open_bridge
                r.open_bridge = lambda host, token: open_local("", token)
                r.inspect_rgb.setChecked(True)
                r.connectbtn.click()
                phase = 1
            elif phase == 1 and r.online and r.lastframe:
                assert r.joints.item(28, 1).text() == "5.73" and r.hands.item(5, 2).text() == "11.5"
                assert "红罐候选" in r.sight.text() and "无可用配准深度" in r.sight.text(), r.sight.text()
                assert set(visited)=={"/state","/frame"}
                note("state RGB OK, split detection without depth or motion")
                r.inspect_rgb.setChecked(False)
                r.view.setCurrentIndex(1)
                r.preview.click()
                phase = 2
            elif phase == 2 and r.lastframe and r.previewed:
                assert not r.execute.isEnabled()
                shot("lab-real")
                note("depth and dry run OK")
                server.shutdown()
                server.server_close()
                phase = 3
            elif phase == 3 and not r.online:
                assert r.joints.item(15, 1).text() == "—"
                w.tabs[0].click()
                note("offline cleared")
                phase = 4
            elif phase == 4 and w.sim.session and w.sim.data and not w.sim.blocked():
                assert w.pages.currentIndex() == 0 and not r.active
                assert set(visited) == {"/state", "/frame", "/step"}
                note("return to simulation OK")
                w.close()
                qt.quit()
                return
            QTimer.singleShot(250, tick)
        except Exception:
            note(traceback.format_exc())
            shot("lab-fault")
            w.close()
            qt.quit()

    QTimer.singleShot(250, tick)
