"""Python standard library client, usable locally or over a loopback SSH tunnel."""

import argparse
import http.client
import json
import os
import time

HOST = "127.0.0.1"
PORT = 18839


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def auth(key):
    value = os.environ.get(key, "")
    require(len(value) >= 32 and value.isascii() and value.isalnum(), key)
    return value


def main():
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=["state", "frame", "lidar", "step", "stop"])
    p.add_argument("--action", type=json.loads)
    p.add_argument("--dry-run", action="store_true")
    p.add_argument("--enable-arm", action="store_true")
    p.add_argument("--enable-hand", action="store_true")
    args = p.parse_args()
    live = args.enable_arm or args.enable_hand
    require(not (live and args.dry_run), "CONFLICTING_FLAGS")
    require(not live or args.mode == "step", "UNEXPECTED_ENABLE")
    headers = {
        "Authorization": "Bearer " + auth("RUA_READ_TOKEN"),
        "Content-Type": "application/json",
    }
    if live:
        headers["X-Step"] = auth("RUA_STEP_TOKEN")

    def rpc(name, **kw):
        conn = http.client.HTTPConnection(HOST, PORT, timeout=0.15 if name == "beat" else 3)
        try:
            conn.request("POST", "/" + name, json.dumps(kw), headers)
            r = conn.getresponse()
            d = json.loads(r.read())
            require(r.status == 200, d.get("error", "RPC"))
            return d
        finally:
            conn.close()

    if args.mode != "step":
        print(json.dumps(rpc(args.mode)))
        return
    require(isinstance(args.action, dict), "MISSING_ACTION")
    if live:
        require(
            args.enable_arm != args.enable_hand
            and args.action.get("kind") == ("arm" if args.enable_arm else "hand"),
            "WRONG_DEVICE",
        )
    preview = rpc("step", action=args.action, dry_run=True)
    print(json.dumps(preview["plan"]), flush=True)
    if not live:
        return
    try:
        job = rpc("step", action=args.action, dry_run=False, ticket=preview["ticket"])
        while True:
            status = rpc("beat", job=job["job"])
            if not status["busy"]:
                print(json.dumps(status))
                require(not status["error"] and not status["latched"], "CHECK_PHYSICAL_STOP")
                break
            time.sleep(0.04)
    except BaseException:
        rpc("stop")
        raise


if __name__ == "__main__":
    main()
