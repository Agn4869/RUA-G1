"""Monotonic heartbeat scheduler for dedicated control workers."""
import http.client
import time

HEARTBEAT_TIMEOUT = 3.0
BEAT_PERIOD = .25


def beats(cancel, send, *, clock=time.monotonic):
    """Retry only transport failures on /beat. Never replay a motion request."""
    last_ok = clock()
    while not cancel.is_set():
        sent = clock()
        if sent - last_ok > HEARTBEAT_TIMEOUT:
            raise ValueError("HEARTBEAT_TIMEOUT")
        try:
            reply = send()
        except (OSError, http.client.HTTPException):
            # The next tick uses a fresh socket. Protocol rejections propagate.
            pass
        else:
            if cancel.is_set():
                return
            last_ok = sent
            yield reply
        cancel.wait(max(0., sent + BEAT_PERIOD - clock()))
