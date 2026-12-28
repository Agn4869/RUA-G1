"""Loopback-only diagnostic service and CLI, independent of dev7's standing policy."""

import argparse
import base64
import io
import json
import math
import os
from pathlib import Path
import select
import secrets
import signal
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import yaml
from PIL import Image
from g1_control import feedback_fields, UpperGravity, number, LEG_SPEED_LIMIT, IsolatedLoco, query_fsm, walk_parameters, walk_pulse, stop_loco, WALK_SETTLE
from g1_control import TemperatureError, ThermalMonitor, Arm, Hand, Runner, TIMEOUT, HEARTBEAT_TIMEOUT, plan, guard, BodySpeedError, ARM_PLAN_SPEED, BODY_SPEED_LIMIT
from tongyuan_g1_site import HardwareIO, require
from tongyuan_rua.platforms.unitree_g1.model import Kinematics

HOST = "127.0.0.1"
PORT = 18839


from g1_lidar import Lidar
from g1_trace import TraceStream, trace_chunk


class Data:
    def __init__(self):
        self.lock = threading.Lock()
        self.body = None
        self.hands = {}
        self.image = None
        self.parts = {}
        self.lidar = Lidar()
        self.expected_mode = None
        self.thermal = ThermalMonitor()
        self.on_thermal = None

    def body_cb(self, msg, **health):
        row = dict(
            health,
            mode_machine=getattr(msg, "mode_machine", None),
            tick=msg.tick,
            mode_pr=msg.mode_pr,
            rpy=list(msg.imu_state.rpy),
            q=[m.q for m in msg.motor_state[:29]],
            dq=[m.dq for m in msg.motor_state[:29]],
            clock="arrival",
        )
        require(all(math.isfinite(x) for x in row["rpy"]), "IMU")
        with self.lock:
            if self.body and row["stamp"] <= self.body["stamp"]:
                raise ValueError("BODY_CLOCK")
            if "temperature_c" in row:
                pairs = [getattr(m,"temperature",()) for m in msg.motor_state[:29]]
                if all(len(v)>=2 for v in pairs):
                    row["casing_c"] = [v[0] for v in pairs]
                    row["winding_c"] = [v[1] for v in pairs]
                row["thermal_alarm"] = self.thermal.check(row)
            self.body = row
        # A three-tick excursion may be shorter than one servo polling interval.
        if row.get("thermal_alarm") and self.on_thermal:
            self.on_thermal(row["thermal_alarm"])
        return len(row["q"]) == 29

    def hand_cb(self, side, **data):
        require(all(math.isfinite(x) for x in data["q"] + data["dq"]), "HAND_VALUE")
        with self.lock:
            old = self.hands.get(side)
            require(
                not old or (data["raw"] > old["raw"] and data["stamp"] > old["stamp"]), "HAND_CLOCK"
            )
            self.hands[side] = data
        return len(data["q"]) == 6

    def camera_cb(self, name, **data):
        if "split" in data:
            key=data["split"]
            require(key in ("rgb","depth") and data[key].size>0, "BAD_CHANNEL")
            with self.lock:
                require(key not in self.parts or self.parts[key]["raw"] < data["raw"], "FRAME_NUMBER")
                self.parts[key]=data
            return self.parts[key] is data
        with self.lock:
            require(not self.image or data["raw"] > self.image["raw"], "FRAME_NUMBER")
            self.image = data
        return data["rgb"].shape[:2] == data["depth"].shape

    def read(self):
        with self.lock:
            return self.body, dict(self.hands)

    def camera_snapshot(self):
        with self.lock:
            if not self.parts:
                return self.image
            now=time.monotonic()
            parts={k:v for k,v in self.parts.items() if 0<=now-v["stamp"]<.2}
        if not parts:
            return None
        result=dict(registered=False,clock="split",source="unitree_videohub+native_depth",
                    raw=max(p["raw"] for p in parts.values()),
                    stamp=max(p["stamp"] for p in parts.values()),channels=list(parts))
        for channel, part in parts.items():
            result[channel]=part[channel]
            result[channel+"_stamp"]=part["stamp"]
            result[channel+"_shape"]=list(part[channel].shape[:2])
            for key in ("depth_K","depth_raw","pts"):
                if key in part:
                    result[key]=part[key]
        return result

    def stale_channels(self):
        now = time.monotonic()
        with self.lock:
            return [k for k in ("rgb","depth")
                    if not 0 <= now-(self.parts.get(k) or self.image or {}).get("stamp",-1) < .120]

    def view(self, selection=None):
        row=self.camera_snapshot()
        require(row and 0 <= time.monotonic()-row["stamp"] < .2, "CAMERA_STALE")
        result={k:v for k,v in row.items() if k not in ("rgb","depth")}
        if selection in (None,"rgb") and "rgb" in row:
            buf=io.BytesIO()
            Image.fromarray(row["rgb"]).save(buf,format="JPEG",quality=85)
            result["rgb_jpeg"]=base64.b64encode(buf.getvalue()).decode()
        if selection in (None,"depth") and "depth" in row:
            result["depth_f32le_m"]=base64.b64encode(row["depth"].astype("<f4",copy=False).tobytes()).decode()
            result["shape"]=list(row["depth"].shape)
        require("rgb_jpeg" in result or "depth_f32le_m" in result,"CAMERA_STALE")
        return result

    def state(self):
        b, h = self.read()
        now = time.monotonic()

        def fresh(x):
            return x if x and 0 <= now - x["stamp"] < TIMEOUT else None

        camera = self.camera_snapshot()
        if camera and time.monotonic()-camera["stamp"]>=.2:
            camera=None
        return dict(
            body=fresh(b),
            hands={k: fresh(h.get(k)) for k in ("left", "right")},
            lidar=self.lidar.snapshot(),
            camera=(
                None
                if not camera
                else {k: v for k, v in camera.items() if k not in ("rgb", "depth")}
            ),
        )


class HoldSession:
    """One worker owns arm_sdk from takeover through the final release."""
    def __init__(self, lock):
        self.lock = lock
        self.release = threading.Event()
        self.target = self.update = None
        self.revision = 0
        self.on_resume = None

    def arrive(self, q):
        with self.lock:
            if not self.release.is_set():
                if self.on_resume:
                    self.on_resume()
                    self.on_resume = None
                self.target = list(q)
                self.revision += 1

    def take(self):
        with self.lock:
            update, self.update = self.update, None
            return update

    def ready(self):
        return self.target is not None and not self.release.is_set()


class StageGate:
    """Only the active worker can offer the next boundary."""
    def __init__(self,lock,through=5):
        self.lock = lock
        self.through = through
        self.approved = threading.Event()
        self.stage = 1
        self.waiting = False

    def arrive(self,stage):
        with self.lock:
            require(self.stage == stage, "STAGE_CHANGED")
            self.approved.clear()
            self.waiting = True

    def approve(self,stage):
        # Caller holds the lab lock and has authenticated the active job.
        expected = 0 if self.stage == self.through < 5 else self.stage+1
        require(self.waiting and type(stage) is int and stage == expected and stage<=self.through, "STAGE_CHANGED")
        self.stage = stage
        self.waiting = False
        self.approved.set()


def gravity_settings(arm):
    g = getattr(arm, "gravity", None)
    gain = getattr(g, "gain", 0.0)
    return dict(gravity_gain=gain, gravity_arm_gain=gain,
                gravity_waist_gain=getattr(g, "waist_gain", 0.0))


def make_gravity(cfg, filename, mode):
    legacy = cfg.get("gravity_gain", .5 if mode==5 else 0.0)
    arm = cfg.get("gravity_arm_gain", legacy)
    waist = cfg.get("gravity_waist_gain", 0.0)
    require(all(number(v) and 0 <= v <= 1 for v in (arm, waist)), "GRAVITY_GAIN")
    if arm or waist:
        require(mode == 5, "GRAVITY_MODE")
        return UpperGravity(filename, arm, waist)


def save_trace(dest, record):
    try:
        tmp = dest.with_suffix(".tmp")
        tmp.write_text(json.dumps(record, allow_nan=False), encoding="utf8")
        tmp.replace(dest)
        print("tracking trace", dest.name, flush=True)
    except Exception as exc:
        print("tracking trace unavailable", str(exc), flush=True)


def post_release(read, start, cancel, clock=time.monotonic, sleep=time.sleep, *, keep_overlap=False):
    # Tag overlapping actions to keep their motion separate from rebound.
    rows = []
    last = start
    end = start + 5.0
    while clock() < end and (keep_overlap or not cancel.is_set()):
        b, _ = read()
        if cancel.is_set() and not keep_overlap:
            break
        if b and last < b["stamp"] <= end:
            last = b["stamp"]
            rows.append(dict(stamp=last, tick=b.get("tick"), overlapping=cancel.is_set(), **feedback_fields(b)))
        sleep(.01)
    return dict(samples=rows, duration_s=min(5.,clock()-start),
                status=("overlap" if keep_overlap else "interrupted") if cancel.is_set() else ("complete" if rows else "no_feedback"))


def finish_trace(dest, record, read, cancel, stream=None):
    try:
        record["post_release"] = post_release(read,record["arm_writes"][-1]["stamp"],cancel,keep_overlap=True)
    except Exception as exc:
        record["post_release"] = dict(status="error", error=str(exc))
    if stream:
        stream.emit("post_release",record["post_release"])
        stream.close()
    save_trace(dest,record)


class Lab:
    def __init__(self, data, model, arm=None, hand=None, loco=None):
        self.trace_cancel = threading.Event()
        self.trace_id = None
        self.loco = loco
        self.fsm_probe = threading.Lock()
        self.walking = None
        self.walk_done = threading.Event()
        self.walk_done.set()
        self.data, self.model = data, model
        self.gate = None
        self.grasp_enabled = False
        self.active_timeout = HEARTBEAT_TIMEOUT
        self.runner = Runner(data.read, arm, hand)
        self.runner.on_fault = self.control_fault
        self.runner.emergency = threading.Event()
        self.runner.link_fault = lambda: self.error in (
            "HEARTBEAT_TIMEOUT","CLIENT_BEAT_ERROR","CLIENT_STATE_TIMEOUT","CLIENT_DISCONNECTED")
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.job = None
        self.error = None
        self.last_fault = None
        self.camera_warning = None
        self.last_beat = 0.0
        self.beat_peak_ms = 0
        self.beat_count = 0
        self.beat_fault_ms = None
        self.worker = None
        self.challenge = None
        self.session = None
        self.lock_id = secrets.token_hex(12)

        if isinstance(self.data, Data):
            self.data.on_thermal = self.thermal_trip

    def thermal_trip(self, sample):
        if self.job and not self.stop.is_set():
            self.remember_fault(TemperatureError(sample))

    def restore_lock(self, path):
        self.lock_file = Path(path)
        if self.lock_file.exists():
            self.stop.set()
            record = json.loads(self.lock_file.read_text(encoding="utf8"))
            self.error = record["error"]
            self.runner.fault_sample = record.get("sample")
            self.runner.temperature_fault = record.get("temperature")
            self.runner.speed_peak = record.get("speed")

    def save_lock(self):
        # Called after stopping, never inside the servo loop.
        path = getattr(self,"lock_file",None)
        if path and self.stop.is_set():
            try:
                tmp = path.with_suffix(".tmp")
                tmp.write_text(json.dumps(dict(error=self.error, sample=self.runner.fault_sample,
                    temperature=self.runner.temperature_fault, speed=self.runner.speed_peak),
                    allow_nan=False), encoding="utf8")
                tmp.replace(path)
            except Exception as exc:
                print("LOCK_SAVE_FAILED", exc, flush=True)

    def remember_fault(self, exc):
        sample = getattr(exc,"sample",None)
        if sample:
            self.runner.fault_sample = sample
        if isinstance(exc, TemperatureError):
            self.runner.temperature_fault = sample
        if isinstance(exc, BodySpeedError):
            self.runner.speed_peak = sample
        self.control_fault(str(exc) or "INTERRUPTED")

    def fault(self, reason):
        reason = str(reason)
        if reason in ("STALE:head","CAMERA_STALE","FRAME_STALE","FRAME_NUMBER","IMAGE_SKEW","REJECTED:head","BAD_CHANNEL"):
            self.camera_warning = reason
            return
        self.last_fault = reason
        if self.job:
            if reason in ("BODY_FAULT","ESTOP"):
                self.runner.emergency.set()
            self.error = self.error or reason
            self.stop.set()

    def control_fault(self, reason):
        if reason == "STOP_OR_TIMEOUT":
            reason = "STOP_REQUESTED" if self.stop.is_set() else "HEARTBEAT_TIMEOUT"
        if self.runner.link_fault() and reason in ("BODY_SPEED","TILT","TORSO_TILT","TEMPERATURE","BODY_FAULT","BODY_TIMEOUT","LOOP_TIMEOUT","ARM_WRITE_FAILED"):
            self.error = reason
        self.error = self.error or reason
        self.stop.set()
        if not self.walking:
            self.record_gap(time.monotonic())

    def beat_stats(self):
        return dict(count=self.beat_count, peak_ms=self.beat_peak_ms,
                    fault_ms=self.beat_fault_ms, limit_ms=round(self.active_timeout*1000))

    def record_gap(self, now):
        if self.beat_fault_ms is not None:
            return
        gap = (now - self.last_beat)*1000
        self.beat_peak_ms = max(self.beat_peak_ms, round(gap,1))
        self.beat_fault_ms = round(gap,1)

    def halt(self, reason="OPERATOR_STOP"):
        if reason == "OPERATOR_STOP":
            self.runner.emergency.set()
        self.error = self.error or reason
        self.stop.set()
        with self.lock:
            if self.job:
                self.record_gap(time.monotonic())
            self.lock_id = secrets.token_hex(12)
            self.stop.set()

            if not self.job:
                self.save_lock()
            braking = self.walking in ("moving","stopping","settling")
        if braking:
            try:
                stop_loco(self.loco)
            except ValueError:
                self.error = "WALK_STOP_FAILED"
                raise

    def execute(self, p):
        stream = None
        self.runner.stream = None
        if self.trace_id and os.getenv("RUA_TRACE_DIR"):
            try:
                stream = TraceStream(os.environ["RUA_TRACE_DIR"],self.trace_id)
                self.runner.stream = stream
                stream.emit("start",dict(stamp=time.monotonic(),**gravity_settings(self.runner.arm)))
            except Exception as exc:
                print("arm trace unavailable", str(exc), flush=True)
        try:
            if self.gate:
                p = dict(p,_gate=self.gate)
            self.runner.run(p, self.stop, lambda: self.last_beat, self.session)
        except BaseException as exc:
            reason = str(exc) or "INTERRUPTED"
            if reason == "RELEASE_UNCONFIRMED_CHECK_PHYSICAL_STOP":
                self.error = reason
            self.control_fault(reason)
        finally:
            if stream:
                stream.emit("end",dict(stamp=time.monotonic(),error=self.error,heartbeat=self.beat_stats()))
            # Persist after Runner's release loop. No file I/O on the command path.
            if (self.runner.trace or self.runner.temperature_fault) and os.getenv("RUA_TRACE_DIR"):
                try:
                    root = Path(os.environ["RUA_TRACE_DIR"])
                    dest = root / ("tracking-" + str(time.time_ns()) + ".json")
                    record = dict(error=self.error, fault_sample=self.runner.fault_sample, temperature_fault=self.runner.temperature_fault, heartbeat=self.beat_stats(), slots=p["slots"], target_rad=self.runner.last_target,
                                  peak=self.runner.tracking, samples=list(self.runner.trace))
                    arm = self.runner.arm if p["kind"] == "arm" else None
                    writes = list(getattr(arm, "writes", ()))
                    record.update(gravity_settings(arm), arm_writes=writes, trace_version=3,trace_id=self.trace_id)
                    if writes and writes[-1]["weight"] == 0 and arm.weight == 0:
                        self.trace_cancel = threading.Event()
                        threading.Thread(target=finish_trace,
                            args=(dest,record,self.data.read,self.trace_cancel,stream),daemon=True).start()
                        stream = None  # The post-release sampler now owns the stream.
                    else:
                        save_trace(dest,record)
                except Exception as exc:
                    print("tracking trace unavailable", str(exc), flush=True)
            if stream:
                stream.close()
            self.runner.stream = None
            self.trace_id = None
            with self.lock:
                if self.stop.is_set():
                    self.save_lock()
                    self.lock_id = secrets.token_hex(12)
                self.job = self.session = self.gate = None
                self.pending = None, None, 0
            if self.runner.speed_peak and self.runner.speed_peak.get("axes"):
                print("BODY_SPEED", json.dumps(self.runner.speed_peak), flush=True)

    def walk(self, req, allow, connected):
        require(allow and self.loco is not None, "WALK_DISABLED")
        velocity = walk_parameters(req)
        with self.lock:
            require(not self.job and self.session is None and self.gate is None
                    and not self.walking and not self.fsm_probe.locked() and not self.stop.is_set(), "NOT_ARMED_OR_BUSY")
            require(self.runner.arm is None or getattr(self.runner.arm,"weight",None)==0, "ARM_NOT_RELEASED")
            self.pending = None,None,0
            self.challenge = None
            self.runner.speed_peak = self.runner.tracking = self.runner.fault_sample = None
            self.last_beat = time.monotonic()
            self.beat_fault_ms = None
            if isinstance(self.loco, IsolatedLoco):
                self.loco.cancelled.clear()
            self.trace_cancel.set()
            self.walking = "checking"
            self.job = secrets.token_hex(20)
            self.walk_done.clear()
        try:
            return walk_pulse(self.loco,velocity,self.data.read,self.stop,connected,
                              lambda name:setattr(self,"walking",name))
        except BaseException as exc:
            self.remember_fault(exc)
            if self.walking != "checking":
                if str(exc)=="WALK_STOP_FAILED":
                    self.error = str(exc)
                self.stop.set()
                self.walking = "settling"
                time.sleep(WALK_SETTLE)
            raise
        finally:
            with self.lock:
                self.save_lock()
                self.walking = None
                self.job = None
                self.walk_done.set()

    def rpc(self, path, req, allow, connected=lambda:True):
        if path == "trace":
            return trace_chunk(os.getenv("RUA_TRACE_DIR"),req)
        if path == "fsm":
            with self.lock:
                require(self.loco is not None and not self.job and not self.walking
                        and self.fsm_probe.acquire(False), "FSM_UNAVAILABLE")
            try:
                return query_fsm(self.loco,"read_only")
            finally:
                self.fsm_probe.release()
        if path == "walk":
            return self.walk(req, allow, connected)
        if path == "disconnect":
            with self.lock:
                require(allow and self.job and req.get("job")==self.job,"NO_SESSION")
                cause = req.get("cause")
                self.control_fault(cause if cause in ("CLIENT_STATE_TIMEOUT","CLIENT_BEAT_ERROR")
                                   else "CLIENT_DISCONNECTED")
                return dict(stopped=True,release_pending=True)
        if path == "stop":
            cause = req.get("cause")
            self.halt(cause if cause in ("CLIENT_STATE_TIMEOUT","CLIENT_BEAT_ERROR","CLIENT_CANCELLED") else "OPERATOR_STOP")
            return dict(stopped=True, release_pending=bool(self.job))
        if path == "lidar":
            return self.data.lidar.snapshot(full=True)
        if path == "frame":
            return self.data.view(req.get("view"))
        if path == "state":
            with self.lock:
                stage = self.gate.stage if self.gate else None
                waiting = bool(self.gate and self.gate.waiting)
                through = self.gate.through if self.gate else None
                session = self.session
                target = session.target if session and session.ready() and not self.stop.is_set() else None
            return dict(
                self.data.state(),
                grasp_enabled=self.grasp_enabled and self.runner.arm is not None,
                staged_grasp=True, grasp_prefix=True, grasp_through=through,
                grasp_stage=stage, awaiting_approval=waiting,
                camera_stale=self.data.stale_channels(), last_camera_warning=self.camera_warning,
                hold_supported=True, holding=target is not None, held_target=target,
                smooth_return=True, return_status=self.runner.return_status,
                loco_enabled=self.loco is not None, walk_phase=self.walking,
                arm_weight=getattr(self.runner.arm,"weight",None),
                busy=bool(self.job),
                latched=self.stop.is_set(),
                last_error=self.error, fault_sample=self.runner.fault_sample, heartbeat=self.beat_stats(),
                lock_id=self.lock_id if self.stop.is_set() else None,
                speed_peak=self.runner.speed_peak,
                tracking_peak=self.runner.tracking,
                temperature_fault=self.runner.temperature_fault,
                arm_plan_speed=ARM_PLAN_SPEED,
                body_speed_limit=BODY_SPEED_LIMIT, leg_speed_limit=LEG_SPEED_LIMIT, fsm_speed_limit=LEG_SPEED_LIMIT, walk_leg_speed_limit=LEG_SPEED_LIMIT,
                last_sensor_fault=self.last_fault,
                arm_enabled=self.runner.arm is not None,
                **gravity_settings(self.runner.arm),
                hand_enabled=self.runner.hand is not None,
            )
        with self.lock:
            if path == "reset":
                require(allow and not self.job and self.stop.is_set(), "NOT_ARMED_OR_BUSY")
                b, _ = self.data.read()
                require(b, "NO_BODY")
                guard(b, time.monotonic(), "reset")
                self.challenge = None
                self.pending = None, None, 0
                if getattr(self,"lock_file",None):
                    self.lock_file.unlink(missing_ok=True)
                self.runner.fault_sample = None
                self.runner.emergency.clear()
                self.runner.temperature_fault = None
                self.runner.speed_peak = self.runner.tracking = None
                self.stop.clear()
                self.error = None
                self.beat_peak_ms = self.beat_count = 0
                self.beat_fault_ms = None
                return dict(reset=True, latched=False)
            if path == "release":
                require(allow and not self.gate and self.session and self.job and req.get("job") == self.job, "NO_SESSION")
                self.session.release.set()
                self.pending = None, None, 0
                return dict(releasing=True)
            if path == "approve":
                require(allow and self.gate and self.job and req.get("job")==self.job
                        and not self.stop.is_set(), "NO_SESSION")
                require(0 <= time.monotonic()-self.last_beat <= self.active_timeout, "HEARTBEAT_TIMEOUT")
                self.gate.approve(req.get("stage"))
                return dict(approved=self.gate.stage)
            if path == "beat":
                require(allow and req.get("job") == self.challenge and self.challenge, "NO_SESSION")
                if self.job and not self.stop.is_set():
                    now = time.monotonic()
                    if now - self.last_beat > self.active_timeout:
                        self.record_gap(now)
                        self.error = self.error or "HEARTBEAT_TIMEOUT"
                        self.stop.set()
                    else:
                        self.beat_peak_ms = max(self.beat_peak_ms, round((now-self.last_beat)*1000,1))
                        self.beat_count += 1
                        self.last_beat = now
                revision = 0
                if self.session and self.session.ready() and not self.stop.is_set():
                    revision = self.session.revision
                return dict(busy=bool(self.job), error=self.error, latched=self.stop.is_set(),
                            holding_revision=revision)
            require(path == "step", "UNKNOWN_PATH")
            require(not self.walking, "WALK_BUSY")
            require(set(req) <= {"action", "dry_run", "ticket", "job"}, "UNKNOWN_FIELDS")
            action = req["action"]
            require(type(action) is dict, "ACTION")
            b, h = self.data.read()
            require(b, "NO_BODY")
            if self.data.expected_mode is not None:
                require(b.get("mode_machine") == self.data.expected_mode, "MACHINE_MODEL_MISMATCH")
            command = dict(action)
            hold = command.pop("hold", False)
            require(type(hold) is bool and (not hold or command.get("kind") == "arm"), "ARM_ONLY")
            if command.get("kind") == "grasp":
                require(self.grasp_enabled and allow and self.runner.arm and not hold,
                        "GRASP_DISABLED")
                require(type(command.get("nodes")) is list and ("through" in command or len(command["nodes"])==16),"STAGED_REQUIRED")
            adjust = "job" in req
            if adjust:
                require(allow and (hold or command["kind"]=="grasp") and not self.gate and self.session and self.job and req["job"] == self.job
                        and self.session.ready() and not self.stop.is_set(), "NO_SESSION")
            try:
                p = plan(command, b, h, self.model, time.monotonic(),
                         self.session.target if adjust else None)
            except ValueError as exc:
                if allow and not self.stop.is_set() and str(exc) in (
                        "BODY_TIMEOUT","BODY_FAULT","ESTOP","TILT","TORSO_TILT","BODY_SPEED","TEMPERATURE"):
                    self.remember_fault(exc)
                    if not self.job:
                        self.save_lock()
                raise
            p["hold"] = hold
            if req.get("dry_run", True) is True:
                token = secrets.token_hex(20)
                if allow and (not self.job or adjust) and not self.stop.is_set():
                    self.pending = (token, (action, req.get("job")), time.monotonic())
                else:
                    token = None
                return dict(dry_run=True, plan=p, ticket=token if allow else None)
            require(
                allow and req.get("dry_run") is False and not self.stop.is_set() and (not self.job or adjust),
                "NOT_ARMED_OR_BUSY",
            )
            ticket, old, _ = getattr(self, "pending", (None, None, 0))
            require(
                ticket
                and req.get("ticket") == ticket
                and old == (action, req.get("job")),
                "EXPIRED_PREVIEW",
            )
            self.pending = None, None, 0
            require(
                p["limits_verified"]
                and (self.runner.arm if p["kind"] == "arm" else self.runner.hand),
                "DEVICE_DISABLED",
            )
            if p["kind"] == "hand":
                require(p["side"] in self.runner.hand.pubs, "HAND_NOT_CONFIGURED")
            if adjust:
                if p.get("stage_ends"):
                    require(0 <= time.monotonic()-self.last_beat <= self.active_timeout,"HEARTBEAT_TIMEOUT")
                    self.gate = StageGate(self.lock,p["through"])
                    def resume():
                        self.gate = None
                    self.session.on_resume = resume
                    self.session.update = dict(p,_gate=self.gate)
                else:
                    self.session.update = p
                self.session.target = None
                return dict(job=self.job, plan=p, dry_run=False, adjusting=True, trace_id=self.trace_id, stamp=time.monotonic())
            self.gate = StageGate(self.lock,p["through"]) if p.get("stage_ends") else None
            self.session = HoldSession(self.lock) if hold else None
            self.error = None
            self.runner.speed_peak = None
            self.runner.tracking = None
            self.beat_peak_ms = self.beat_count = 0
            self.beat_fault_ms = None
            self.last_beat = time.monotonic()
            self.trace_cancel.set()
            self.job = self.challenge = secrets.token_hex(20)
            self.trace_id = secrets.token_hex(16) if p["kind"]=="arm" and os.getenv("RUA_TRACE_DIR") else None
            self.worker = threading.Thread(target=self.execute, args=(p,))
            self.worker.start()
            return dict(job=self.challenge, plan=p, dry_run=False, trace_id=self.trace_id, stamp=time.monotonic())


def auth(key):
    value = os.environ.get(key, "")
    require(len(value) >= 32 and value.isascii() and value.isalnum(), key)
    return value


def make_server(lab, device, reader, writer, port=PORT):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"
        disable_nagle_algorithm = True

        def log_message(self, *args):
            pass

        def do_POST(self):
            self.connection.settimeout(HEARTBEAT_TIMEOUT + 2.)
            try:
                authz = self.headers.get("Authorization", "")
                require(
                    not self.headers.get("Origin")
                    and secrets.compare_digest(authz, "Bearer " + reader),
                    "AUTH",
                )
                allow = bool(
                    writer and secrets.compare_digest(self.headers.get("X-Step", ""), writer)
                )
                n = int(self.headers["Content-Length"])
                require(0 < n <= 8192, "SIZE")
                req = json.loads(self.rfile.read(n))
                require(type(req) is dict, "REQUEST")
                if self.path == "/walk":
                    # No pipelining. A readable socket during this one-shot RPC is
                    # EOF or unexpected input. Either cancels the pulse locally.
                    value = lab.rpc("walk",req,allow,lambda: not select.select([self.connection],[],[],0)[0])
                else:
                    value = lab.rpc(self.path[1:], req, allow)
                if self.path == "/state":
                    value["ticks"] = dict(device.ticks.counts)
                result = json.dumps(value, allow_nan=False).encode()
                code = 200
            except Exception as exc:
                code = 409
                payload = dict(error=str(exc))
                if isinstance(exc, BodySpeedError):
                    payload["speed_peak"] = exc.sample
                result = json.dumps(payload).encode()
            # Never reuse a socket with an unread request body (auth/validation errors).
            if code != 200 or self.path not in ("/step", "/beat"):
                self.close_connection = True
            self.send_response(code)
            if self.close_connection:
                self.send_header("Connection", "close")
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(result)))
            try:
                self.end_headers()
                self.wfile.write(result)
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                self.close_connection = True

    return ThreadingHTTPServer((HOST, port), Handler)


def serve(cfg, args):
    reader = auth("RUA_READ_TOKEN")
    writer = auth("RUA_STEP_TOKEN") if args.enable_arm or args.enable_hand or args.enable_loco else None
    require(reader != writer, "SEPARATE_TOKENS")
    model = None
    if cfg.get("urdf") and cfg.get("urdf_sha256"):
        root = Path(args.site).resolve().parent
        filename = (root / cfg["urdf"]).resolve()
        try:
            require(
                filename.is_relative_to(root) and "smoke_assets" not in filename.parts, "SITE_URDF"
            )
            # The stock mode-5 model supplies body joint limits only.
            effector = "rubber_hand" if cfg.get("arm_only_mode5") else cfg["end_effector"]
            model = Kinematics(filename, effector, expected_sha256=cfg["urdf_sha256"])
        except Exception as exc:
            if writer:
                raise
            print("No model for preview:", exc, flush=True)
    require(not writer or model is not None, "VERIFIED_MODEL_REQUIRED")
    data = Data()
    if cfg.get("arm_only_mode5"):
        require(not args.enable_hand, "ARM_ONLY_MODEL")
        data.expected_mode = 5
    gravity = make_gravity(cfg, filename, data.expected_mode) if args.enable_arm else None
    device = HardwareIO(cfg)
    lab = Lab(data, model)
    lab.grasp_enabled = bool(args.enable_arm and cfg.get("enable_grasp") is True
                             and (cfg.get("arm_only_mode5") or cfg.get("end_effector")=="rubber_hand"))
    if writer and os.getenv("RUA_LOCK_FILE"):
        lab.restore_lock(os.environ["RUA_LOCK_FILE"])
    if writer and os.getenv("RUA_START_LOCKED") == "1" and not lab.stop.is_set():
        lab.halt(os.getenv("RUA_PRIOR_ERROR") or "OPERATOR_STOP")
    quit_event = threading.Event()

    def interrupt(*_):
        lab.control_fault("SERVICE_EXIT")
        quit_event.set()

    signal.signal(signal.SIGTERM, interrupt)
    signal.signal(signal.SIGINT, interrupt)
    if hasattr(signal, "SIGUSR1"):
        signal.signal(signal.SIGUSR1, lambda *_: lab.halt())

    try:
        with make_server(lab, device, reader, writer) as srv:
            srv.timeout = 0.05
            device.subscribe(data.body_cb, data.hand_cb, data.camera_cb, lab.fault)
            data.lidar.start()
            if args.enable_loco:
                lab.loco = IsolatedLoco(device.site.domain, device.site.interface)
            if args.enable_arm:
                lab.runner.arm = Arm(gravity)
            if args.enable_hand:
                lab.runner.hand = Hand(cfg)
            print(
                "G1 lab", HOST, PORT, "arm", args.enable_arm, "hand", args.enable_hand, flush=True
            )
            while not quit_event.is_set():
                srv.handle_request()
    finally:
        lab.control_fault("SERVICE_EXIT")
        with lab.lock:
            worker = lab.worker
        if worker:
            worker.join()
        lab.walk_done.wait()
        for x in (lab.loco, lab.runner.arm, lab.runner.hand, device, data.lidar):
            if x:
                x.close()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=["serve", "state", "frame", "lidar", "step", "stop"])
    p.add_argument("--site", default=os.getenv("RUA_SITE_CONFIG", "/site/site.yaml"))
    p.add_argument("--action", type=json.loads)
    p.add_argument("--dry-run", action="store_true")
    p.add_argument("--enable-arm", action="store_true")
    p.add_argument("--enable-hand", action="store_true")
    p.add_argument("--enable-loco", action="store_true")
    args = p.parse_args()
    live = args.enable_arm or args.enable_hand or args.enable_loco
    require(not (live and args.dry_run), "CONFLICTING_FLAGS")
    if args.mode == "serve":
        serve(yaml.safe_load(Path(args.site).read_bytes()), args)
        return
    from g1_client import main as client

    client()


if __name__ == "__main__":
    main()
