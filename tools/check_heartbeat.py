"""Local HTTP timing probe. No SSH, robot, credentials or movement requests."""
import sys
import threading
import time
from pathlib import Path
from statistics import median

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / d) for d in ("client", "tests")]
sys.path.insert(0, str(next((ROOT / "wheel").glob("*.whl"))))
from test_lab import Limits
from g1_lab import make_server, Lab, Data
from lab_panel import post, control_worker


def main():
    lab = Lab(Data(), Limits())
    lab.job = lab.challenge = "mock"
    assert lab.active_timeout == 2.
    lab.data.view = lambda view: dict(mock="A" * 2_000_000)
    done = threading.Event()
    frames = []
    errors = []
    with make_server(lab, None, "reader", "writer", 0) as server:
        port = server.server_port

        def camera():
            try:
                while not done.is_set():
                    frames.append(len(post(port, "reader", "frame")["mock"]))
                    done.wait(.14)
            except Exception as exc:
                errors.append(exc)

        def pump(channel):
            def beat():
                return post(port, "reader", "beat", dict(job="mock"), "writer", 2., channel)

            lab.last_beat = time.monotonic()
            gaps = []
            for _ in range(160):
                start = time.monotonic()
                prev = lab.last_beat
                if beat()["latched"]:
                    raise RuntimeError(lab.error, lab.beat_stats())
                gaps.append((lab.last_beat - prev) * 1000)
                time.sleep(max(0, start + .04 - time.monotonic()))
            print("Frames:", len(frames), "bytes:", sum(frames), "heartbeat:", lab.beat_stats(),
                  "median ms:", round(median(gaps), 1), "p95 ms:", round(sorted(gaps)[151], 1))
            time.sleep(2.02)
            if not beat()["latched"] or lab.error != "HEARTBEAT_TIMEOUT":
                raise RuntimeError("Missing timeout")
            print(lab.error, lab.beat_stats())

        worker = threading.Thread(target=camera, daemon=True)
        threading.Thread(target=server.serve_forever, args=(.01,), daemon=True).start()
        worker.start()
        try:
            control_worker(port, pump)
        finally:
            done.set()
            worker.join()
            server.shutdown()
        if errors or not frames:
            raise RuntimeError("No valid traffic run", errors)


if __name__ == "__main__":
    main()
