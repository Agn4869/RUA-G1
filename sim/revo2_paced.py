"""Offline velocity-bounded experiment. No change to the Orin controller."""

import numpy as np
from sim.revo2 import FPS, OPENED
from sim.revo2_transfer import Transfer

RIGHT = slice(7, 14)
HAND = slice(20, 26)


class Paced(Transfer):
    arm_speed = 1.36
    finger_speed = 1.55
    start = -0.48
    stop = 0.42
    gap = 0.74

    def reset(self, *args, **kwargs):
        super().reset(*args, **kwargs)
        self.velocity_indices = self.m.jnt_dofadr[self.m.actuator_trnid[:, 0]]
        self.measured_peak = np.zeros(26)

    def sample_velocity(self):
        self.measured_peak = np.maximum(
            self.measured_peak, abs(self.d.qvel[self.velocity_indices])
        )

    @property
    def success(self):
        return bool(
            super().success
            and max(self.measured_peak[:14]) < 1.50
            and max(self.measured_peak[14:]) < 2.2685
        )

    def metrics(self):
        return dict(super().metrics(), peak_actual_rad_s=self.measured_peak.tolist())

    def arc(self, poses, angles, phase):
        # Include the true previous target, including screw advance since the last stroke.
        poses = poses.copy()
        poses[0] = self.d.ctrl[RIGHT]
        distance = np.r_[0, np.cumsum(np.max(abs(np.diff(poses, axis=0)), axis=1))]
        frames = int(np.ceil(distance[-1] * FPS / self.arm_speed))
        for x in np.linspace(0, distance[-1], frames + 1)[1:]:
            self.d.ctrl[RIGHT] = [np.interp(x, distance, j) for j in poses.T]
            self.tick(phase)
            if self.released:
                return np.interp(x, distance, angles)
        return None

    def plan(self):
        height = self.profile.turns * self.profile.pitch_m
        for start, stop in [(self.start, self.stop), (-0.37, 0.34), (-0.25, 0.30)]:
            angles = np.linspace(start, stop, 16)
            low = []
            high = []
            for a in angles:
                q, e = self.ik("right", a, seed=low[-1] if low else None)
                u, f = self.ik("right", a, height, seed=q)
                if max(e, f) > 0.0005:
                    break
                low.append(q)
                high.append(u)
            else:
                return angles, np.array(low), np.array(high)
        return None

    def run_skill(self, name):
        if name != "unscrew_cap":
            raise ValueError(name)
        if self.d.time > 0:
            raise ValueError("Reset before a new episode")
        plan = self.plan()
        if plan is None:
            self.reason = "unreachable"
            return False
        angles, low, high = plan

        def path():
            return low + (high - low) * np.clip(
                self.rotation / self.turn_threshold, 0, 1
            )

        self.move(slice(0, 7), self.ik("left")[0], 5, "approach")
        if not self.pinch(0):
            self.reason = "brace"
            return False
        self.move(
            slice(14, 20),
            self.d.ctrl[14:20] + [0, 0.025, 0.035, 0.045, 0.04, 0],
            3,
            "brace",
        )
        self.move(RIGHT, low[0], 6, "align")
        for i in range(32):
            self.cycles = i + 1
            if not self.pinch(1):
                self.reason = "pinch"
                return False
            a = self.arc(path(), angles, "turn")
            if a is not None:
                q, e = self.ik("right", a, 0.046, seed=self.d.ctrl[RIGHT])
                if e > 0.001:
                    self.reason = "lift_unreachable"
                    return False
                self.move(RIGHT, q, 7, "lift")
                for _ in range(5):
                    self.tick("hold")
                self.reason = "done" if self.success else "lift_or_stability"
                return self.success
            self.move(
                HAND, OPENED + self.gap * (self.d.ctrl[HAND] - OPENED), 2, "release"
            )
            if self.grasped:
                self.move(
                    HAND, OPENED + 0.85 * (self.d.ctrl[HAND] - OPENED), 2, "release"
                )
            self.arc(path()[::-1], angles[::-1], "rewind")
            if (
                self.drift >= 0.015
                or self.tilt >= 0.12
                or self.max_lost >= 5
                or self.max_yaw >= 0.35
            ):
                self.reason = "motion"
                return False
        self.reason = "timeout"
        return False
