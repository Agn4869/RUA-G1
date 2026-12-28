"""Uncalibrated, contact-driven transfer experiments. No hardware I/O."""

from dataclasses import dataclass, asdict
from math import isfinite
import numpy as np
import mujoco as mj
from sim.revo2 import Revo2, add, OPENED, FPS

TURN = 3 * np.pi
PITCH = 0.004
LIFT = 0.030


@dataclass(frozen=True)
class BottleProfile:
    """Offline physical assumptions. Supply measured values for one fill level."""

    mass_kg: float = 0.62
    table_friction: float = 1.25
    turns: float = 1.5
    pitch_m: float = PITCH
    breakaway_nm: float = 0.045
    running_nm: float = 0.012

    def __post_init__(self):
        if not all(
            type(x) in (float, int) and isfinite(x) and x > 0
            for x in asdict(self).values()
        ):
            raise ValueError("positive finite physical parameters required")
        if self.running_nm > self.breakaway_nm or self.turns * self.pitch_m >= 0.015:
            raise ValueError(
                "check torque ordering and screw travel against neck clearance"
            )


class Transfer(Revo2):
    finger_speed = 0.6
    arm_speed = 0.4
    grip_center = (0.146, 0.068, 0.005)

    def __init__(self, bottle_model="photo", *, profile=None):
        if bottle_model != "photo":
            raise ValueError("Transfer requires the lime bottle geometry")
        self.profile = BottleProfile(**(profile or {}))
        self.turn_threshold = self.profile.turns * 2 * np.pi
        super().__init__(bottle_model)

    def configure(self, root):
        mass = self.profile.mass_kg
        inertia = " ".join(str(v * (mass / 0.62)) for v in (0.00175, 0.00175, 0.00035))
        mat_friction = f"{self.profile.table_friction} .002 .0001"
        root.find("option").set("impratio", "100")
        root.find("option").set("noslip_iterations", "3")
        # Bound reference torques by the joint limits supplied with the Mode 15 model.
        from sim.revo2 import URDF
        import xml.etree.ElementTree as ET

        robot = ET.parse(URDF)
        for actuator in root.find("actuator"):
            joint = actuator.get("joint")
            effort = float(robot.find(f"joint[@name='{joint}']/limit").get("effort"))
            actuator.set("forcerange", f"{-effort} {effort}")
        world = root.find("worldbody")
        table = world.find("geom[@type='box']")
        table.attrib.update(
            name="table",
            contype="4",
            conaffinity="8",
            friction=mat_friction,
            solref=".005 1",
        )
        b = world.find("body[@name='bottle']")
        add(b, "freejoint", name="bottle_pose")
        add(b, "inertial", mass=mass, pos="0 0 .085", diaginertia=inertia)
        for a in np.arange(8) * np.pi / 4:
            add(
                b,
                "geom",
                type="sphere",
                size=".003",
                pos=f"{.028*np.cos(a)} {.028*np.sin(a)} .003",
                contype=8,
                conaffinity=4,
                rgba="0 0 0 0",
                friction=mat_friction,
                solref=".005 1",
            )
        cap = b.find("body")
        cap.find("joint[@name='turn']").attrib.update(
            frictionloss=".04",
            range="0 100",
            solreffriction=".006 1",
            solreflimit=".005 1",
        )
        for name, kind, axis in [
            ("cap_x", "slide", "1 0 0"),
            ("cap_y", "slide", "0 1 0"),
            ("cap_rx", "hinge", "1 0 0"),
            ("cap_ry", "hinge", "0 1 0"),
        ]:
            add(
                cap,
                "joint",
                type=kind,
                name=name,
                axis=axis,
                armature=0.001 if kind == "slide" else 0.00001,
            )
            add(
                root.find("equality"),
                "joint",
                name=name,
                joint1=name,
                solref=".004 1",
                solimp=".999 .9999 .0001",
            )
        root.find("equality/joint[@name='locked']").attrib.update(
            joint2="turn",
            polycoef=f"0 {self.profile.pitch_m/(2*np.pi)} 0 0 0",
            solimp=".98 .999 .0001",
            solref=".004 1",
        )

    def reset(
        self, x=0.35, y=0, damping=0.006, friction=1.3, breakaway=None, drag=None
    ):
        breakaway = self.profile.breakaway_nm if breakaway is None else breakaway
        drag = self.profile.running_nm if drag is None else drag
        if not (0 < drag <= breakaway and damping > 0 and friction > 0):
            raise ValueError("invalid contact parameters")
        self.m.dof_frictionloss[self.m.joint("turn").dofadr[0]] = breakaway
        super().reset(x, y, damping, friction)
        self.axis = self.m.joint("turn").dofadr[0]
        self.lock = self.m.equality("locked").id
        self.breakaway = breakaway
        self.drag = drag
        self.clear = False
        self.release_angle = 0.0
        self.released = False
        self.broken = False
        self.cycles = 0
        self.drift = 0.0
        self.tilt = 0.0
        self.reason = ""
        self.max_yaw = 0.0
        self.peak_speed = np.zeros(2)
        self.last_action = self.d.ctrl.copy()
        self.hold_frames = 0
        self.peak_touch = np.zeros(10)
        self.torque_peak = np.zeros(self.m.nu)
        self.lost = 0
        self.max_lost = 0
        mj.mj_forward(self.m, self.d)

    @property
    def rotation(self):
        return float(self.d.joint("turn").qpos[0])

    @property
    def rise(self):
        return float(self.d.joint("lift").qpos[0])

    @property
    def success(self):
        return bool(
            self.clear
            and self.released
            and self.release_angle >= self.turn_threshold
            and self.rise >= LIFT
            and self.drift < 0.015
            and self.tilt < 0.12
            and self.max_yaw < 0.35
            and self.hold_frames >= 4
            and self.max_lost < 5
            and self.peak_speed[0] <= self.arm_speed + 1e-8
            and self.peak_speed[1] <= self.finger_speed + 1e-8
        )

    @property
    def supported(self):
        p = self.touch
        return p[0] > 0.03 and p[1:5].max() > 0.03

    @property
    def grasped(self):
        p = self.touch
        return p[5] > 0.03 and p[6:].max() > 0.03

    def metrics(self):
        return dict(
            peak_actuator_nm=self.torque_peak.tolist(),
            release_angle_rad=self.release_angle,
            cycles=self.cycles,
            seconds=round(self.d.time, 3),
            turn_rad=self.rotation,
            lift_m=self.rise,
            drift_m=self.drift,
            tilt_rad=self.tilt,
            yaw_rad=self.max_yaw,
            peak_reference_speed=self.peak_speed.tolist(),
            peak_touch=self.peak_touch.tolist(),
            max_lost_frames=self.max_lost,
            hold_frames=self.hold_frames,
            success=self.success,
            reason=self.reason,
        )

    def tick(self, phase):
        if self.record:
            self.record(self, phase)
        m, d = self.m, self.d
        speed = abs(d.ctrl - self.last_action) * FPS
        self.peak_speed = np.maximum(
            self.peak_speed, [max(speed[:14]), max(speed[14:])]
        )
        # Interpolate targets at physics rate so position servos never see 50 ms jumps.
        target = d.ctrl.copy()
        sample_velocity = getattr(self, 'sample_velocity', None)
        for ref in np.linspace(self.last_action, target, 500 // FPS + 1)[1:]:
            d.ctrl[:] = ref
            mj.mj_step(m, d)
            if sample_velocity:
                sample_velocity()
        self.last_action[:] = target
        if not self.broken and self.rotation > 0.10:
            self.broken = True
            m.dof_frictionloss[self.axis] = self.drag
        if not self.released and self.rotation >= self.turn_threshold:
            self.release_angle = self.rotation
            self.released = True
            d.eq_active[self.lock] = False
            m.dof_frictionloss[self.axis] = 0
        if self.released and self.rise >= 0.015 and not self.clear:
            self.clear = True
            for n in ("cap_x", "cap_y", "cap_rx", "cap_ry"):
                d.eq_active[m.equality(n).id] = False
        mj.mj_forward(m, d)
        b = d.body("bottle")
        self.max_yaw = max(self.max_yaw, abs(float(np.arctan2(b.xmat[3], b.xmat[0]))))
        self.peak_touch = np.maximum(self.peak_touch, self.touch)
        self.torque_peak = np.maximum(self.torque_peak, abs(d.actuator_force))
        self.lost = self.lost + 1 if self.rotation > 0.1 and not self.supported else 0
        self.max_lost = max(self.max_lost, self.lost)
        self.hold_frames = (
            self.hold_frames + 1
            if self.clear and self.rise >= LIFT and self.supported and self.grasped
            else 0
        )
        self.tilt = max(self.tilt, float(np.arccos(np.clip(b.xmat[8], -1, 1))))
        self.drift = max(self.drift, float(np.linalg.norm(b.xpos[:2] - self.xy)))

    def move(self, sl, goal, frames, phase):
        speed = self.arm_speed if sl.start < 14 else self.finger_speed
        needed = int(np.ceil(np.max(np.abs(goal - self.d.ctrl[sl])) * FPS / speed))
        super().move(sl, goal, max(frames, needed), phase)

    def pinch(self, i):
        sl = slice(14 + 6 * i, 20 + 6 * i)
        start = self.d.ctrl[sl].copy()
        goal = np.array(
            [1.5, 0.215, 0.48, 0.42, 0.35, 0.39]
            if i == 0
            else [1.5, 0.44, 0.85, 0.70, 0.72, 0.86]
        )
        frames = int(np.ceil(np.max(np.abs(goal - start)) * FPS / self.finger_speed))
        for t in np.linspace(0, 1, frames + 1)[1:]:
            self.d.ctrl[sl] = start + t * (goal - start)
            self.tick("brace" if i == 0 else "pinch")
            p = self.touch[5 * i : 5 * i + 5]
            if p[0] > 0.15 and p[1:].max() > 0.15:
                return True
        return False

    def run_skill(self, name):
        if name != "unscrew_cap":
            raise ValueError(name)
        if self.d.time > 0:
            raise ValueError("Reset the transfer scene before starting a new episode")
        left, right = slice(0, 7), slice(7, 14)
        self.move(left, self.ik("left")[0], 10, "approach")
        if not self.pinch(0):
            self.reason = "brace"
            return False
        self.move(
            slice(14, 20),
            self.d.ctrl[14:20] + np.array([0, 0.025, 0.035, 0.045, 0.04, 0.00]),
            5,
            "brace",
        )
        base = self.ik("right", -0.25)[0]
        self.move(right, base, 13, "align")
        path = [base]
        for a in np.linspace(-0.25, 0.30, 7)[1:]:
            path.append(self.ik("right", a, seed=path[-1])[0])
        high = np.array(
            [
                self.ik(
                    "right",
                    a,
                    self.turn_threshold * self.profile.pitch_m / (2 * np.pi),
                    seed=q,
                )[0]
                for a, q in zip(np.linspace(-0.25, 0.30, 7), path)
            ]
        )
        low = np.array(path)
        # Estimate approach height from screw travel. Never set the cap state or torque.
        for cycle in range(32):
            path = low + (high - low) * np.clip(
                self.rotation / self.turn_threshold, 0, 1
            )
            if (
                self.drift >= 0.015
                or self.tilt >= 0.12
                or self.max_yaw >= 0.35
                or self.max_lost >= 5
            ):
                self.reason = "bottle_moved_or_contact_lost"
                return False
            self.cycles = cycle + 1
            if not self.pinch(1):
                self.reason = "pinch"
                return False
            for step, q in enumerate(path[1:], 1):
                self.move(right, q, 2, "turn")
                if self.released:
                    angle = -0.25 + 0.55 * step / 6
                    self.move(right, self.ik("right", angle, 0.046)[0], 14, "lift")
                    for _ in range(5):
                        self.tick("hold")
                    self.reason = "done" if self.success else "lift_or_stability"
                    return self.success
            self.move(
                slice(20, 26),
                OPENED + 0.56 * (self.d.ctrl[20:26] - OPENED),
                9,
                "release",
            )
            self.move(
                right,
                low[0]
                + (high[0] - low[0])
                * np.clip(self.rotation / self.turn_threshold, 0, 1),
                12,
                "rewind",
            )
        self.reason = "timeout"
        return False
