"""One bounded action at a time. Only ArmSDK weight and upper joints have a DDS writer."""

import math
from collections import deque
import time
from tongyuan_rua.platforms.unitree_g1.model import DRIVES
from tongyuan_g1_site import require

TOPIC = "rt/arm_sdk"
UPPER = tuple(range(12, 29))
STEP = 0.50
PERIOD = 0.01
RETURN_SPEED = 0.12  # rad/s, maximum joint reference rate on the way back
HANDOFF_TIME = 1.5  # seconds, normal hand-back only


def smooth_progress(t):
    # Quintic easing, zero reference velocity and acceleration at both ends.
    if t >= 1 - 1e-10:
        return 1.0
    return min(1., t ** 3 * (10 + t * (-15 + 6 * t)))

TIMEOUT = 1.0  # Sensor and local loop freshness, independent of the network.
HEARTBEAT_TIMEOUT = 3.0
FREEZE_TIME = 3.0
FAULT_HANDOFF_TIME = 4.0
ARM_ARRIVAL_LIMIT = .20
ROUTE_BODY_TIMEOUT = .5
ARM_PLAN_SPEED = 0.4  # rad/s, command trajectory
LEG_SPEED_LIMIT = 7.5
LOCO_RPC_TIMEOUT = 1.5
LOCO_PIPE_TIMEOUT = 2 * LOCO_RPC_TIMEOUT + .25
BODY_SPEED_LIMIT = 1.5  # rad/s, upper body (12-28)
# Settle and fault recovery still write arm_sdk until the final zero weight.
ARM_PHASES = frozenset(("takeover","motion","settle","holding","return","handoff","freeze","fault_handoff"))
FSM_SPEED_LIMITS = (LEG_SPEED_LIMIT,) * 29
ARM_SPEED_LIMITS = (LEG_SPEED_LIMIT,) * 12 + (BODY_SPEED_LIMIT,) * 17


class BodySpeedError(ValueError):
    def __init__(self, sample):
        super().__init__("BODY_SPEED")
        self.sample = sample


def number(x):
    return type(x) in (int, float) and math.isfinite(x)


def vector(v, n):
    require(isinstance(v, (list, tuple)) and len(v) == n and all(map(number, v)), "VECTOR")
    return list(v)


UPPER_TEMP_C = 75
HOT_FRAMES = 3


class TemperatureError(ValueError):
    def __init__(self, sample):
        super().__init__("TEMPERATURE")
        self.sample = sample


class ThermalMonitor:
    """Count distinct LowState observations per axis. Never debounce hardware alarms."""
    def __init__(self):
        self.tick = None
        self.counts = [0]*29

    def check(self, b):
        temps = vector(b["temperature_c"], 29)
        for field in ("casing_c", "winding_c"):
            if field in b:
                temps = list(map(max, temps, vector(b[field], 29)))
        tick = b.get("tick", b.get("stamp"))
        if tick != self.tick:
            self.tick = tick
            for i in UPPER:
                self.counts[i] = self.counts[i]+1 if temps[i] >= UPPER_TEMP_C else 0
        hot = [i for i in UPPER if self.counts[i]>=HOT_FRAMES]
        if hot:
            i = max(hot,key=temps.__getitem__)
            return dict(axis=i, value=temps[i], limit=UPPER_TEMP_C, channel="temperature_c",
                        frames=self.counts[i], tick=tick, hardware=False)
        return None


class ProtectionError(ValueError):
    def __init__(self, reason, **sample):
        super().__init__(reason)
        self.sample = sample


def guard(b, now, phase="preflight"):
    require(0 <= now - b["stamp"] < TIMEOUT, "BODY_TIMEOUT")
    faults = vector(b["faults"], 29)
    for axis, value in enumerate(faults):
        if value:
            raise ProtectionError("BODY_FAULT", axis=axis, value=value, tick=b.get("tick"))
    require(b.get("estop") is not True, "ESTOP")
    require(b["mode_pr"] == 0, "BODY_FAULT")
    r, p, _ = vector(b["rpy"], 3)
    tilt = math.hypot(r,p)
    if tilt > .16:
        raise ProtectionError("TILT", value=tilt, limit=.16, roll=r, pitch=p, tick=b.get("tick"))
    if b.get("thermal_alarm"):
        raise TemperatureError(b["thermal_alarm"])
    temps = vector(b["temperature_c"], 29)
    if phase == "reset":
        i = max(UPPER, key=temps.__getitem__)
        if temps[i] >= UPPER_TEMP_C:
            raise TemperatureError(dict(axis=i, value=temps[i], limit=UPPER_TEMP_C,
                channel="temperature_c", frames=1, tick=b.get("tick"), hardware=False))
    q = vector(b["q"], 29)
    # Conservative combined base and waist tilt bound.
    combined = tilt + abs(q[13]) + abs(q[14])
    if combined > .18:
        raise ProtectionError("TORSO_TILT", value=combined, limit=.18, tick=b.get("tick"))
    dq = vector(b["dq"], 29)
    limits = ARM_SPEED_LIMITS if phase in ARM_PHASES else FSM_SPEED_LIMITS
    over = [i for i,v in enumerate(dq) if abs(v)>limits[i]]
    # A faster but permitted leg swing must not mask an upper-body violation.
    axis = max(over or range(29), key=lambda i: abs(dq[i]))
    sample = dict(axis=axis, dq=dq[axis], peak=abs(dq[axis]), limit=limits[axis],
                  tick=b.get("tick"), phase=phase)
    if over:
        sample["axes"] = over
        raise BodySpeedError(sample)
    return sample


def plan(req, b, hands, model, now, held=None):
    guard(b, now, "holding" if held is not None else "preflight")
    kind = req.get("kind")
    if kind == "grasp":
        require(model is not None and set(req) in ({"kind","initial","nodes"},{"kind","initial","nodes","through"}), "GRASP_INPUT")
        initial = vector(req["initial"],29)
        start = b["q"][12:29] if held is None else vector(held,17)
        require(max(abs(x-y) for x,y in zip(start,b["q"][12:])) <= .06, "STALE_HOLD")
        require(max(abs(x-y) for x,y in zip(initial,b["q"][:12]+start)) <= .015, "GRASP_STALE")
        require(max(map(abs,b["dq"])) < .1, "GRASP_MOVING")
        stages = req.get("through",5)
        require(type(stages) is int and 1<=stages<=5 and type(req["nodes"]) is list,"GRASP_INPUT")
        # Only legacy local replay uses the seven-node round-trip format.
        legacy = "through" not in req and len(req["nodes"])==7
        cuts = (5,6,7,10,16)[:stages]
        require(legacy or len(req["nodes"])==cuts[-1],"GRASP_INPUT")
        model.validate(b["q"])
        model.validate(b["q"][:12]+start)
        nodes = [start]+[start[:3]+vector(v,14) for v in req["nodes"]]
        route = []
        ends = []
        if stages==5 and not legacy:
            require(max(abs(x-y) for x,y in zip(nodes[-1],start))<=.015, "GRASP_INPUT")
            nodes[-1]=start
        for left,right in zip(nodes,nodes[1:]):
            span = max(abs(x-y) for x,y in zip(left,right))
            count = max(1,math.ceil(span/.12))
            require(count<=30,"STEP_LIMIT")
            for i in range(1,count+1):
                target = [x+(y-x)*i/count for x,y in zip(left,right)]
                model.validate(b["q"][:12]+target)
                route.append(target)
            ends.append(len(route))
        require(len(route)<=160,"GRASP_INPUT")
        # 7-node test-lift reverses back; full basket-drop routes (>7 nodes) already include return.
        if legacy:
            back = list(reversed([start]+route[:-1]))
            return dict(kind="arm", topic=TOPIC, slots=list(UPPER), weight_slot=29,
                        start=start, target=route[0], speed=.20, limits_verified=True,
                        grasp_route=route+back, turn=len(route))
        return dict(kind="arm", topic=TOPIC, slots=list(UPPER), weight_slot=29,
                    start=start, target=route[0], speed=.20, limits_verified=True,
                    grasp_route=route if stages==5 else route+list(reversed([start]+route[:-1])),
                    turn=len(route),through=stages,
                    stage_ends=[ends[i-1] for i in cuts])
    if kind == "arm":
        require(
            set(req) == {"kind", "delta"}
            and isinstance(req["delta"], dict)
            and 0 < len(req["delta"]) <= 2
            and set(req["delta"]) <= {"left", "right"},
            "ARM_SIDES",
        )
        start = b["q"][12:29] if held is None else vector(held, 17)
        goal = list(start)
        for side, changes in req["delta"].items():
            off = 3 if side == "left" else 10
            for i, d in enumerate(vector(changes, 7)):
                require(abs(d) <= STEP, "STEP_LIMIT")
                goal[off + i] += d
        if model is not None:
            model.validate(b["q"])
            model.validate(b["q"][:12] + goal)
        return dict(
            kind=kind,
            topic=TOPIC,
            slots=list(UPPER),
            weight_slot=29,
            start=start,
            target=goal,
            speed=ARM_PLAN_SPEED,
            limits_verified=model is not None,
        )
    require(
        kind == "hand"
        and set(req) == {"kind", "side", "opening"}
        and req["side"] in ("left", "right")
        and number(req["opening"])
        and 0 <= req["opening"] <= 1,
        "HAND_REQUEST",
    )
    side = req["side"]
    h = hands.get(side)
    require(h and 0 <= now - h["stamp"] < TIMEOUT, "HAND_TIMEOUT")
    require(model is not None and side in model.drives, "HAND_URDF_REQUIRED")
    caps = vector(model.drives[side], 6)
    start = vector(h["q"], 6)
    require(max(map(abs, vector(h["dq"], 6))) <= 0.6, "HAND_SPEED")
    require(all(0 <= q <= c for q, c in zip(start, caps)), "HAND_POSITION")
    desired = [0.8 * c * (1 - req["opening"]) for c in caps]
    goal = [q + max(-STEP, min(STEP, d - q)) for q, d in zip(start, desired)]
    return dict(
        kind=kind,
        side=side,
        drives=list(DRIVES),
        start=start,
        target=goal,
        desired=desired,
        speed=0.6,
        limits_verified=True,
    )


# This exact mode-5 description includes rubber palms, not a carried load.
MODE5_SHA = "c0ae739c640c3e2c00d1bdd8810b5d6e59601487bd1a3995859f9543269ee5c8"
EFFORT = (88,35,35) + (25,25,25,25,25,5,5)*2
TORQUE_CAP = tuple(.60*x for x in EFFORT)


class UpperGravity:
    """Fixed upright pelvis. Sum the upward support moments of each joint's subtree."""
    def __init__(self, filename, gain, waist_gain=None):
        import hashlib
        from pathlib import Path
        import xml.etree.ElementTree as ET
        import numpy as np
        require(number(gain) and 0 <= gain <= 1, "GRAVITY_GAIN")
        self.gain = gain
        self.waist_gain = gain if waist_gain is None else waist_gain
        require(number(self.waist_gain) and 0 <= self.waist_gain <= 1, "GRAVITY_WAIST_GAIN")
        self.gains = np.array([self.waist_gain]*3 + [gain]*14)
        raw = Path(filename).read_bytes()
        require(hashlib.sha256(raw).hexdigest() == MODE5_SHA, "GRAVITY_MODEL")
        root = ET.fromstring(raw)
        names = ["waist_yaw","waist_roll","waist_pitch"] + [
            side+"_"+joint for side in ("left","right") for joint in
            ("shoulder_pitch","shoulder_roll","shoulder_yaw","elbow","wrist_roll","wrist_pitch","wrist_yaw")]
        links = {link.get("name"):link for link in root.findall("link")}
        def xyz(node, key="xyz"):
            return np.fromstring(node.get(key,"0 0 0"),sep=" ")
        # Precompute fixed frame rotations and Rodrigues matrices.
        parents = {"pelvis":-1}
        self.nodes = []
        paths = []
        weights = []
        self.indices = []
        for joint in root.findall("joint"):
            parent = joint.find("parent").get("link")
            if parent not in parents or (parent=="pelvis" and joint.get("name")!="waist_yaw_joint"):
                continue
            child = joint.find("child").get("link")
            idx = parents[child] = len(self.nodes)
            pid = parents[parent]
            path = np.zeros(17) if pid<0 else paths[pid].copy()
            origin = joint.find("origin")
            r,p,y = xyz(origin,"rpy")
            a,b,c = np.cos([r,p,y])
            u,v,w = np.sin([r,p,y])
            R = np.array([[c*b,c*v*u-w*a,c*v*a+w*u],
                          [w*b,w*v*u+c*a,w*v*a-c*u],[-v,b*u,b*a]])
            rotor = None
            if joint.get("type")!="fixed":
                i = len(self.indices)
                require(joint.get("name")==names[i]+"_joint" and
                        float(joint.find("limit").get("effort"))==EFFORT[i], "GRAVITY_ORDER")
                axis = xyz(joint.find("axis"))
                x,y,z = axis
                K = np.array([[0,-z,y],[z,0,-x],[-y,x,0]])
                rotor = (i,axis,K,K@K)
                path[i] = 1
                self.indices.append(idx)
            paths.append(path)
            inertia = links[child].find("inertial")
            mass,com = 0.,np.zeros(3)
            if inertia is not None:
                mass = float(inertia.find("mass").get("value"))
                com = xyz(inertia.find("origin"))
            weights.append(9.81*mass)
            self.nodes.append((pid,xyz(origin),R,rotor,com))
        require(len(self.indices)==17,"GRAVITY_ORDER")
        self.support = np.array(paths).T * weights
        self.total = self.support.sum(axis=1,keepdims=True)

    def torque(self, q):
        import numpy as np
        angles = np.array(vector(q,29)[12:])
        sin,vers = np.sin(angles),1-np.cos(angles)
        pos = np.zeros((len(self.nodes)+1,3))
        rot = [None]*len(self.nodes)+[np.eye(3)]
        centers = np.empty((len(self.nodes),3))
        axes = np.empty((17,3))
        for j,(pid,offset,R,rotor,com) in enumerate(self.nodes):
            pos[j] = pos[pid]+rot[pid]@offset
            frame = rot[pid]@R
            if rotor is not None:
                i,axis,K,K2 = rotor
                axes[i] = frame@axis
                frame = frame@(rot[-1]+sin[i]*K+vers[i]*K2)
            rot[j] = frame
            centers[j] = pos[j]+frame@com
        moments = self.support@centers - self.total*pos[self.indices]
        tau = axes[:,0]*moments[:,1] - axes[:,1]*moments[:,0]
        require(np.isfinite(tau).all(),"GRAVITY_INVALID")
        return (self.gains*np.clip(tau,-np.asarray(TORQUE_CAP),TORQUE_CAP)).tolist()


def packet(factory, crc, q, weight, feedforward=None):
    require(number(weight) and 0 <= weight <= 1, "WEIGHT")
    tau = [0.0]*17 if feedforward is None else vector(feedforward,17)
    msg = factory()
    for axis, value in zip(UPPER, vector(q, 17)):
        m = msg.motor_cmd[axis]
        cap = TORQUE_CAP[axis-12]
        m.q, m.dq, m.tau = value, 0.0, weight*max(-cap,min(cap,tau[axis-12]))
        m.kp, m.kd = 80.0, 1.5
    msg.motor_cmd[29].q = weight
    msg.crc = crc.Crc(msg)
    return msg


WALK_SETTLE = .9
WALK_PRESETS = {"forward": (.20, 0.), "backward": (-.20, 0.),
                "left": (0., .35), "right": (0., -.35)}


def walk_parameters(req):
    require(type(req) is dict, "WALK_INPUT")
    if "direction" in req:
        direction = req["direction"]
        require(set(req) <= {"direction","duration"} and type(direction) is str
                and direction in WALK_PRESETS, "WALK_DIRECTION")
        vx, yaw = WALK_PRESETS[direction]
    else:
        require(set(req) <= {"vx","vy","vyaw","duration"}, "WALK_INPUT")
        vx, yaw = req.get("vx",0.), req.get("vyaw",0.)
    vy, duration = req.get("vy",0.), req.get("duration",1.)
    require(all(number(v) for v in (vx,vy,yaw,duration)), "WALK_INPUT")
    require(abs(vx)<=.25 and vy==0 and abs(yaw)<=.40 and .5<=duration<=1.5
            and bool(vx)!=bool(yaw), "WALK_LIMIT")
    return float(vx), 0., float(yaw), float(duration)


def make_loco():
    from unitree_sdk2py.g1.loco.g1_loco_client import LocoClient

    class CheckedLoco(LocoClient):
        # The pinned SDK's StopMove calls self.SetVelocity and discards its code.
        def SetVelocity(self, vx, vy, omega, duration=1.):
            code = super().SetVelocity(vx, vy, omega, duration)
            require(code == 0, "LOCO_RPC_FAILED")
            return code

    client = CheckedLoco()
    client.SetTimeout(LOCO_RPC_TIMEOUT)
    client.Init()
    return client


def _loco_worker(channel, brake, cancelled, domain, interface, factory):
    """Only this child owns locomotion DDS. Never subscribe to LowState here."""
    import threading
    offline = factory is not None and getattr(factory, "simulation_only", False) is True
    if factory is None:
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        ChannelFactoryInitialize(domain, interface)
        factory = make_loco
    driver = factory()
    reader = factory()
    reader.SetTimeout(LOCO_RPC_TIMEOUT)

    # Continuous leases are deliberately unavailable on the production DDS lane.
    lease = [None]
    def watchdog():
        while not cancelled.wait(.015):
            expiry = lease[0]
            if expiry is not None and time.monotonic() >= expiry:
                cancelled.set()
                stop_loco(driver)
                return

    def serve(pipe, stop_only):
        while True:
            try:
                method, args, deadline = pipe.recv()
            except (EOFError, OSError):
                return
            if method == "close":
                return
            try:
                if stop_only:
                    stop_loco(driver)
                    if offline and lease[0] is not None:
                        require(driver.applied == (0.,0.), "WALK_STOP_FAILED")
                    result = 0
                elif method == "fsm":
                    result = reader.GetFsmId()
                elif method == "stream" and offline:
                    vx, yaw = args
                    require(number(vx) and number(yaw) and 0 <= vx <= .25
                            and abs(yaw) <= .35 and not (vx and yaw), "WALK_LIMIT")
                    require(not cancelled.is_set() and time.monotonic()<deadline,"WALK_CANCELLED")
                    code,fid = reader.GetFsmId()
                    require(code==0 and fid==501,"WALK_FSM")
                    require(not cancelled.is_set() and time.monotonic()<deadline,"WALK_CANCELLED")
                    lease[0] = deadline + .15
                    result = driver.SetVelocity(vx,0.,yaw,.25)
                    if cancelled.is_set() or time.monotonic() >= lease[0] or result != 0:
                        cancelled.set()
                        stop_loco(driver)
                        raise ValueError("STREAM_FAILED")
                    require(driver.applied == (vx,yaw), "STREAM_FEEDBACK")
                    result = driver.applied
                elif method == "pulse":
                    vx, vy, yaw, duration = args
                    walk_parameters(dict(vx=vx,vy=vy,vyaw=yaw,duration=duration))
                    require(not cancelled.is_set() and time.monotonic() < deadline, "WALK_CANCELLED")
                    result = driver.SetVelocity(*args)
                else:
                    raise ValueError("WALK_INPUT")
                reply = (True, result)
            except Exception as exc:
                reply = (False, str(exc) or "LOCO_RPC_FAILED")
            try:
                pipe.send(reply)
            except (EOFError, OSError):
                return

    threading.Thread(target=serve,args=(brake,True),daemon=True).start()
    if offline:
        threading.Thread(target=watchdog,daemon=True).start()
    channel.send((True, "ready"))
    try:
        serve(channel,False)
    finally:
        if lease[0] is not None and not cancelled.is_set():
            cancelled.set()
            stop_loco(driver)


class IsolatedLoco:
    """Private pipes, one outstanding call per lane. A timed-out pipe is never reused."""
    def __init__(self, domain, interface, factory=None):
        import multiprocessing
        import threading
        self.offline = factory is not None and getattr(factory, "simulation_only", False) is True
        self.stream_started = False
        ctx = multiprocessing.get_context("spawn")
        self.command, child = ctx.Pipe()
        self.brake, child_brake = ctx.Pipe()
        self.cancelled = ctx.Event()
        self.locks = {self.command: threading.Lock(), self.brake: threading.Lock()}
        self.worker = ctx.Process(target=_loco_worker, daemon=True,
            args=(child,child_brake,self.cancelled,domain,interface,factory))
        self.worker.start()
        child.close()
        child_brake.close()
        try:
            require(self.command.poll(12) and self.command.recv()==(True,"ready"),"LOCO_INIT_FAILED")
        except BaseException:
            self.close()
            raise

    def _call(self, pipe, name, args, timeout):
        with self.locks[pipe]:
            require(not pipe.closed and self.worker.is_alive(),"LOCO_UNAVAILABLE")
            pipe.send((name,args,time.monotonic()+.10))
            if not pipe.poll(timeout):
                pipe.close()
                raise TimeoutError("LOCO_IPC_TIMEOUT")
            ok,value = pipe.recv()
            if not ok:
                raise ValueError(value)
            return value

    def GetFsmId(self):
        return self._call(self.command,"fsm",(),LOCO_PIPE_TIMEOUT)

    def SetVelocity(self, vx, vy, yaw, duration):
        return self._call(self.command,"pulse",(vx,vy,yaw,duration),LOCO_PIPE_TIMEOUT)

    def continuous(self, vx, yaw, *, body, arm_weight, arm_busy, heartbeat,
                   laser_stamp, clearance, yaw_error, connected=True):
        """Single-owner simulation session. A fault retires this worker permanently."""
        require(self.offline, "CONTINUOUS_DISABLED")
        try:
            now = time.monotonic()
            require(not self.cancelled.is_set() and connected is True, "WALK_DISCONNECTED")
            require(number(arm_weight) and arm_weight == 0 and arm_busy is False, "ARM_NOT_RELEASED")
            require(number(heartbeat) and 0 <= now-heartbeat < .25, "HEARTBEAT_TIMEOUT")
            require(0 <= now-body["stamp"] < .25, "BODY_TIMEOUT")
            guard(body, now, "walking")
            require(number(laser_stamp) and 0 <= now-laser_stamp < .4 and
                    number(clearance) and clearance > .35, "LASER_STOP")
            require(number(yaw_error) and abs(yaw_error) <= .20, "YAW_STOP")
            require(number(vx) and number(yaw) and 0 <= vx <= .25 and
                    abs(yaw) <= .35 and not (vx and yaw), "WALK_LIMIT")
            self.stream_started = True
            applied = self._call(self.command,"stream",(vx,yaw),.18)
            require(applied == (vx,yaw) and not self.cancelled.is_set(),"STREAM_FAILED")
            return applied
        except BaseException:
            stop_loco(self)
            raise

    def StopMove(self):
        self.cancelled.set()
        return self._call(self.brake,"stop",(),LOCO_PIPE_TIMEOUT)

    def close(self):
        try:
            if self.stream_started and not self.cancelled.is_set():
                stop_loco(self)
        finally:
            self._close_pipes()

    def _close_pipes(self):
        for pipe in (self.command,self.brake):
            pipe.close()
        self.worker.join(2)
        if self.worker.is_alive():
            self.worker.terminate()
            self.worker.join(1)


def stop_loco(client):
    try:
        code = client.StopMove()
        require(code is None or code == 0, "WALK_STOP_FAILED")
    except Exception as exc:
        raise ValueError("WALK_STOP_FAILED") from exc


def query_fsm(client, phase):
    started = time.monotonic()
    error = None
    try:
        code, fid = client.GetFsmId()
    except Exception as exc:
        code, fid, error = None, None, type(exc).__name__
    return dict(phase=phase, code=code, fsm_id=fid, error=error,
                elapsed_ms=round(1000*(time.monotonic()-started),2))


def walk_pulse(client, velocity, read, stop, connected, phase, clock=time.monotonic, wait=None):
    """A single finite command. The request socket may shorten, never renew, the pulse."""
    wait = wait or stop.wait
    thermal = ThermalMonitor()
    vx,vy,yaw,duration = velocity

    def check(phase_name="walking"):
        require(not stop.is_set(), "WALK_STOPPED")
        require(connected(), "WALK_DISCONNECTED")
        b,_ = read()
        require(b and 0 <= clock()-b["stamp"] < ROUTE_BODY_TIMEOUT, "BODY_TIMEOUT")
        if "thermal_alarm" not in b:
            b = dict(b, thermal_alarm=thermal.check(b))
        guard(b, clock(), phase_name)
        return b

    def standing(stage):
        for attempt in range(1,4):
            require(not stop.is_set(), "WALK_STOPPED")
            require(connected(), "WALK_DISCONNECTED")
            result = query_fsm(client,stage)
            result["attempt"] = attempt
            print("WALK_FSM_CHECK",result,flush=True)
            if result["code"] == 0 and result["fsm_id"] is not None:
                if result["fsm_id"] == 501:
                    check(stage)
                    return
                break  # A confirmed different mode is not a transport failure.
            if attempt < 3:
                wait(.05)
        raise ProtectionError("WALK_FSM", **result)

    standing("before_start")
    require(not stop.is_set(), "WALK_STOPPED")
    phase("moving")
    pending = None
    try:
        require(not stop.is_set(), "WALK_STOPPED")
        end = clock()+duration
        if isinstance(client, IsolatedLoco):
            # Keep monitoring feedback and the stop deadline while DDS waits for ACK.
            import threading
            from concurrent.futures import Future
            pending = Future()
            def issue():
                try:
                    require(clock()<end and not stop.is_set(), "WALK_STOPPED")
                    pending.set_result(client.SetVelocity(vx,vy,yaw,duration))
                except BaseException as exc:
                    pending.set_exception(exc)
            threading.Thread(target=issue,daemon=True).start()
        else:
            require(client.SetVelocity(vx,vy,yaw,duration)==0, "WALK_COMMAND_FAILED")
        while clock()<end:
            if pending is not None and pending.done():
                require(pending.result()==0, "WALK_COMMAND_FAILED")
            check()
            wait(max(0.,min(.02,end-clock())))
    finally:
        phase("stopping")
        stop_loco(client)
    phase("settling")
    if pending is not None:
        require(pending.result(timeout=LOCO_PIPE_TIMEOUT)==0, "WALK_COMMAND_FAILED")
    end = clock()+WALK_SETTLE
    while clock()<end:
        check()
        wait(max(0.,min(.02,end-clock())))
    standing("after_stop")
    return dict(stopped=True, settled=True, duration=duration, fsm_id=501)


def feedback_fields(b):
    return dict(imu_rpy_rad=b["rpy"][:], q29_rad=b["q"][:], dq29_rad_s=b["dq"][:])


class Arm:
    def __init__(self, gravity=None):
        self.gravity = gravity
        self.feedforward = None
        from unitree_sdk2py.core.channel import ChannelPublisher
        from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_
        from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
        from unitree_sdk2py.utils.crc import CRC

        self.factory, self.crc = unitree_hg_msg_dds__LowCmd_, CRC()
        self.weight = 0.0
        self.pub = ChannelPublisher(TOPIC, LowCmd_)
        self.pub.Init()

    def record_write(self, msg, weight):
        self.weight = weight
        if getattr(self, "writes", None) is not None:
            self.writes.append(dict(stamp=time.monotonic(), weight=weight,
                                    tau_nm=[msg.motor_cmd[i].tau for i in UPPER]))

    def send(self, q, w):
        msg = packet(self.factory, self.crc, q, w, self.feedforward)
        self.weight = None
        require(self.pub.Write(msg, timeout=0.01) is True, "ARM_WRITE_FAILED")
        self.record_write(msg, w)

    def release(self, q, w):
        # Never wait for subscriber rediscovery while relinquishing authority.
        msg = packet(self.factory, self.crc, q, w, self.feedforward)
        self.weight = None
        require(self.pub.Write(msg) is True, "ARM_RELEASE_FAILED")
        self.record_write(msg, w)

    def close(self):
        self.pub.Close()


def hand_tactile(feedback, now):
    """Optional per-hand observation only. Missing/stale data remains unknown."""
    stamp = feedback.get("tactile_stamp")
    if stamp is None or not 0 <= now - stamp < TIMEOUT:
        return None
    pressure = vector(feedback["tactile"], 5)
    require(all(0 <= p <= 1 for p in pressure), "HAND_TACTILE")
    return pressure


def hand_order(side, order, names):
    require(side in ("left", "right"), "HAND_SIDE")
    expected = [side + "_" + key + "_joint" for key in DRIVES]
    require(
        len(order) == 6
        and set(order) == set(expected)
        and all(names[k] == name for k, name in zip(DRIVES, expected)),
        "ACTIVE_JOINTS_ONLY",
    )
    return [expected.index(j) for j in order]


class Hand:
    """ROS group position controller, explicitly configured six-axis order only."""

    def __init__(self, cfg):
        import rclpy
        from rclpy.context import Context
        from std_msgs.msg import Float64MultiArray

        self.cls = Float64MultiArray
        self.ctx = Context()
        from rclpy.signals import SignalHandlerOptions

        rclpy.init(args=[], context=self.ctx, signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node(
            "rua_hand_step", context=self.ctx, enable_rosout=False, start_parameter_services=False
        )
        self.pubs = {}
        try:
            topics = set()
            for side in ("left", "right"):
                c = cfg["sensors"]["hands"][side]
                topic = c.get("command_topic")
                if not topic:
                    continue
                require(
                    topic.startswith("/") and topic.endswith("/commands") and topic not in topics,
                    "HAND_TOPIC",
                )
                topics.add(topic)
                order = c["command_joints"]
                indices = hand_order(side, order, c["names"])
                self.pubs[side] = (self.node.create_publisher(self.cls, topic, 1), indices)
            require(self.pubs, "NO_HAND_TOPIC")
        except BaseException:
            self.close()
            raise

    def send(self, side, q):
        pub, order = self.pubs[side]
        require(pub.get_subscription_count() == 1, "HAND_RECEIVER")
        msg = self.cls()
        msg.data = [float(q[i]) for i in order]
        pub.publish(msg)

    def close(self):
        self.node.destroy_node()
        self.ctx.shutdown()


class ReleaseRequested(Exception):
    """Normal hand-back requested by the owner of a hold session."""


class Runner:
    def __init__(self, read, arm=None, hand=None, clock=time.monotonic, sleep=time.sleep):
        self.read, self.arm, self.hand = read, arm, hand
        self.on_fault = None
        self.emergency = None
        self.link_fault = None
        self.fault_sample = None
        self.temperature_fault = None
        self.return_status = None
        self.clock, self.sleep = clock, sleep
        self.speed_peak = None
        self.tracking = None
        self.trace = deque(maxlen=1800)

    def run(self, p, stop, heartbeat, session=None):
        self.speed_peak = None
        self.tracking = None
        from g1_trace import History
        stream = getattr(self, "stream", None)
        self.trace = History(stream,"feedback") if stream else deque(maxlen=1800)
        self.fault_sample = None
        self.temperature_fault = None
        thermal = ThermalMonitor()
        route = p.get("grasp_route")
        if route:
            require(session is None and p["kind"]=="arm", "GRASP_INPUT")
        stage_ends = p.get("stage_ends")
        gate = p.get("_gate")
        if stage_ends:
            require(gate is not None, "APPROVAL_REQUIRED")
        phase = "takeover" if p["kind"] == "arm" else "motion"
        arm = p["kind"] == "arm"
        require(session is None or arm, "ARM_ONLY")
        require(p["limits_verified"] and (self.arm if arm else self.hand), "OUTPUT_DISABLED")
        if arm and isinstance(self.arm, Arm):
            self.arm.writes = History(stream,"write") if stream else deque(maxlen=1800)
        q = p["start"][:]
        home = tuple(q)  # First measured setpoint, never reset by a hold adjustment.
        self.return_status = None
        returning = False
        w = 0.0
        last = self.clock()
        require(max(abs(a-b) for a,b in zip(q,p["target"])) <= STEP + 1e-12, "STEP_LIMIT")
        self.last_target = p["target"][:]

        def check():
            b, h = self.read()
            # Snapshot before reading the clock: a concurrent beat must not appear future-dated.
            beat_at = heartbeat()
            now = self.clock()
            if route:
                require(0 <= now-b["stamp"] < ROUTE_BODY_TIMEOUT, "BODY_TIMEOUT")
            require(not stop.is_set() and 0 <= now - beat_at <= HEARTBEAT_TIMEOUT, "STOP_OR_TIMEOUT")
            try:
                if "thermal_alarm" not in b:
                    b = dict(b, thermal_alarm=thermal.check(b))
                sample = guard(b, now, phase if arm else "hand")
            except BodySpeedError as fault:
                self.speed_peak = fault.sample
                raise
            if self.speed_peak is None or sample["peak"] > self.speed_peak["peak"]:
                self.speed_peak = sample
            if arm:
                actual = b["q"][12:29]
                gravity = getattr(self.arm, "gravity", None)
                if gravity is not None:
                    require(b.get("mode_machine")==5, "MACHINE_MODEL_MISMATCH")
                    # Freeze the last valid compensation on faults. Both release
                    # paths scale it to zero in packet(), even without feedback.
                    self.arm.feedforward = gravity.torque(b["q"])
            else:
                s = h.get(p["side"])
                require(s and 0 <= now - s["stamp"] < TIMEOUT, "HAND_TIMEOUT")
                require(max(map(abs, vector(s["dq"], 6))) <= 0.6, "HAND_SPEED")
                actual = vector(s["q"], 6)
            errors = [abs(x - y) for x, y in zip(q, actual)]
            index = errors.index(max(errors))
            self.current_tracking = dict(axis=index+12 if arm else index, error=errors[index],
                                         tick=b.get("tick"), phase=phase, weight=w,
                                         command=q[index], actual=actual[index])
            if arm:
                # The last commanded setpoint, not the eventual target.
                row = dict(tick=b.get("tick"), stamp=b["stamp"], phase=phase, weight=w,
                           cmd_rad=q[:], actual_rad=actual[:], dq=b["dq"][12:29],
                           temperature_c=b["temperature_c"], **feedback_fields(b))
                self.trace.append(row)
                if self.tracking is None or errors[index] > self.tracking["error"]:
                    self.tracking = dict(axis=index+12, error=errors[index], tick=row["tick"],
                                         phase=phase, weight=w, command=q[index],
                                         actual=actual[index], target=p["target"][index],
                                         start=p["start"][index])
            # During takeover and motion the arm error is diagnostic only.
            if not arm or phase in ("holding", "return", "handoff"):
                require(errors[index] <= (ARM_ARRIVAL_LIMIT if arm else .15), "TRACKING")
            if not returning and session is not None and session.release.is_set():
                raise ReleaseRequested
            return errors[index]

        def advance():
            nonlocal last
            self.sleep(PERIOD)
            check()
            now = self.clock()
            # Windows monotonic may be coarser than a 10 ms cycle.
            for _ in range(16):
                if now != last:
                    break
                self.sleep(0.001)
                check()
                now = self.clock()
            require(0 < now - last < TIMEOUT, "LOOP_TIMEOUT")
            elapsed = min(PERIOD, now - last)
            last = now
            return elapsed

        def outbound():
            nonlocal q, w, phase, p, route, stage_ends, gate
            check()
            if arm:
                while w < 1:
                    next_weight = min(1.0, w + advance())
                    self.arm.send(q, next_weight)
                    w = next_weight
            index = 0
            while True:
                phase = "motion"
                peak = max(abs(y - x) for x, y in zip(q, p["target"]))
                require(peak <= STEP + 1e-12, "STEP_LIMIT")
                duration = max(0.1, 1.51 * peak / p["speed"])
                elapsed = 0.0
                while elapsed < duration:
                    elapsed = min(duration, elapsed + advance())
                    u = elapsed / duration
                    blend = u * u * (3.0 - 2.0 * u)
                    next_q = (p["target"][:] if elapsed == duration else
                              [a + blend * (b - a) for a, b in zip(p["start"], p["target"])])
                    if arm:
                        self.arm.send(next_q, w)
                    else:
                        self.hand.send(p["side"], next_q)
                    q = next_q
                # An interpolated waypoint is not an arrival. Check at actual stage boundaries.
                if not route or index+1 == len(route) or index+1 in (stage_ends or ()):
                    phase = "settle"
                    if arm:
                        for _ in range(30):
                            advance()
                            self.arm.send(q, w)
                            if check() <= .08:
                                break
                    require(check() <= (ARM_ARRIVAL_LIMIT if arm else .08), "TRACKING")
                if route:
                    index += 1
                    if stage_ends and index in stage_ends and index<len(route):
                        phase = "holding"
                        gate.arrive(stage_ends.index(index)+1)
                        while not gate.approved.is_set():
                            advance()
                            self.arm.send(q,w)
                        check()
                    if index == len(route) and session is None:
                        break
                    if index == len(route):
                        # Back at the borrowed hold pose; keep the original owner and heartbeat.
                        route = stage_ends = gate = None
                        index = 0
                    else:
                        require(max(abs(x-y) for x,y in zip(q,route[index])) <= .120000001, "STEP_LIMIT")
                        p = dict(p,start=q[:],target=route[index],speed=RETURN_SPEED if index>=p["turn"] else p["speed"])
                        self.last_target = p["target"][:]
                        continue
                if session is None:
                    break
                phase = "holding"
                session.arrive(q)
                while True:
                    advance()
                    update = session.take()
                    if update is not None:
                        require(update["kind"] == "arm" and update["limits_verified"]
                                and update["start"] == q, "STALE_HOLD")
                        p = update
                        if p.get("stage_ends"):
                            gate = p["_gate"]
                            route,stage_ends = p["grasp_route"],p["stage_ends"]
                            index = 0
                        self.last_target = p["target"][:]
                        # Preserve session peaks across adjustments and joined routes.
                        break
                    self.arm.send(q, w)
        def return_home():
            nonlocal phase, q, w, returning, p
            returning = True
            origin = q[:]
            p = dict(p, start=origin, target=home)
            span = max(abs(a-b) for a,b in zip(origin,home))
            # Max derivative of smooth_progress is 1.875. Never jump from a
            # measured, lagging position to a new setpoint at release.
            duration = max(0.6, 1.875 * span / RETURN_SPEED)
            phase = "return"
            self.return_status = dict(phase=phase, progress=0.)
            check()
            elapsed = 0.
            while span > 0 and elapsed < duration:
                elapsed = min(duration, elapsed + advance())
                u = elapsed / duration
                blend = smooth_progress(u)
                target = list(home) if u >= 1 else [
                    a + (b-a)*blend for a,b in zip(origin,home)]
                self.arm.send(target, w)
                q = target
                self.return_status = dict(phase=phase, progress=u)
            # Require fresh feedback near the entry pose before handing back.
            for _ in range(15):
                advance()
                self.arm.send(q, w)
            phase = "handoff"
            initial = w
            elapsed = 0.
            while elapsed < HANDOFF_TIME and w > 0:
                elapsed = min(HANDOFF_TIME, elapsed + advance())
                u = elapsed / HANDOFF_TIME
                reduced = min(w, initial * (1 - smooth_progress(u)))
                self.arm.send(q, reduced)
                w = reduced
                self.return_status = dict(phase=phase, progress=u)

        emergency = self.emergency if self.emergency is not None else stop
        hard = False
        def freeze_and_yield(disconnected):
            # Never advance q or increase a partially transferred weight. A local
            # protection event skips the network grace period and starts fading now.
            nonlocal w, hard
            initial = w
            start = previous = self.clock()
            grace = FREEZE_TIME if disconnected else 0.
            fade = 0.
            failed_since = None
            secondary = None
            release = getattr(self.arm, "release", self.arm.send)
            while w > 0 and not emergency.is_set():
                try:
                    b, _ = self.read()
                except Exception:
                    b = None
                now = self.clock()
                # A broken feedback channel must never change the release schedule.
                try:
                    if b and (b.get("estop") is True or any(vector(b["faults"],29))):
                        hard = True
                        return
                    fresh = b and 0 <= now-b["stamp"] < ROUTE_BODY_TIMEOUT
                    if fresh:
                        for field, size in (("q",29),("dq",29),("rpy",3),("temperature_c",29)):
                            vector(b[field],size)
                        alarm = b.get("thermal_alarm") or thermal.check(b)
                except Exception:
                    fresh = False
                if fresh:
                    if alarm:
                        self.temperature_fault = self.temperature_fault or alarm
                    roll, pitch = b["rpy"][:2]
                    tilt = math.hypot(roll,pitch)
                    overspeed = any(abs(v) > limit for v, limit in zip(b["dq"], ARM_SPEED_LIMITS))
                    if grace and overspeed:
                        try:
                            guard(b, now, "fault_handoff")
                        except BodySpeedError as fault:
                            self.fault_sample = fault.sample
                            secondary = fault
                            self.speed_peak = fault.sample
                            if self.on_fault:
                                self.on_fault("BODY_SPEED")
                        except ValueError:
                            pass
                    if alarm or tilt+abs(b["q"][13])+abs(b["q"][14]) > .18 or tilt > .16 or overspeed:
                        grace = 0.
                else:
                    grace = 0.
                elapsed = now-start
                freezing = elapsed < grace
                if not freezing and failed_since is None:
                    # A scheduler stall must not skip the whole descent.
                    fade += min(.025, max(0.,now-previous))
                previous = now
                u = min(1.,fade/FAULT_HANDOFF_TIME)
                weight = min(w, initial*(1-smooth_progress(u)))
                self.return_status = dict(phase="freeze" if freezing else "fault_handoff",
                                          progress=elapsed/grace if freezing else u, weight=weight)
                if emergency.is_set():
                    return
                try:
                    release(q,weight)
                except Exception:
                    # Resume at the same weight after a transient transport outage.
                    # Never jump to zero to catch up with a missed deadline.
                    if failed_since is None:
                        failed_since = now
                    if now-failed_since >= FAULT_HANDOFF_TIME:
                        raise ValueError("RELEASE_UNCONFIRMED_CHECK_PHYSICAL_STOP")
                    self.sleep(PERIOD)
                    continue
                failed_since = None
                w = weight
                if fresh:
                    self.trace.append(dict(tick=b.get("tick"), stamp=b["stamp"],
                        phase=self.return_status["phase"], weight=w, cmd_rad=q[:],
                        actual_rad=b["q"][12:29], dq=b["dq"][12:29],
                        temperature_c=b["temperature_c"], **feedback_fields(b)))
                if w > 0:
                    self.sleep(PERIOD)
            if secondary is not None:
                raise secondary

        try:
            try:
                outbound()
            except ReleaseRequested:
                pass
            if arm and w > 0:
                return_home()
        except BaseException as exc:
            # Publish the primary cause before the fault ramp, not after a client stop.
            reason = str(exc) or "INTERRUPTED"
            disconnected = reason == "STOP_OR_TIMEOUT" and not stop.is_set()
            self.fault_sample = getattr(exc, "sample", None) or self.fault_sample
            if reason == "TRACKING":
                self.fault_sample = self.current_tracking
            if isinstance(exc, TemperatureError):
                self.temperature_fault = exc.sample
            if self.on_fault:
                self.on_fault(reason)
            if self.link_fault:
                disconnected = self.link_fault()
            hard = (isinstance(exc, ProtectionError) and reason == "BODY_FAULT") or reason == "ESTOP"
            if arm and w > 0 and not hard:
                try:
                    freeze_and_yield(disconnected)
                except Exception as fault:
                    if isinstance(fault, BodySpeedError):
                        self.speed_peak = fault.sample
                    if self.on_fault:
                        self.on_fault(str(fault) or "INTERRUPTED")
                    raise
            raise
        finally:
            self.return_status = None
            if arm and w > 0 and (hard or emergency.is_set()):
                # Fast release is reserved for emergency stop or confirmed motor faults.
                failed = False
                release = getattr(self.arm, "release", self.arm.send)
                initial = w
                for i in range(1, 21):
                    try:
                        release(q, initial * (20 - i) / 20)
                    except Exception:
                        failed = True
                    if i < 20:
                        self.sleep(0.009)
                require(not failed, "RELEASE_UNCONFIRMED_CHECK_PHYSICAL_STOP")
