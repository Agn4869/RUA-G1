"""Kinematic G1 footsteps on a prescribed, level office route. No dynamics or hardware."""

from math import atan2, ceil, cos, pi, sin

import mujoco as mj
import numpy as np


def _rotation(yaw):
    c, s = cos(yaw), sin(yaw)
    return np.array([[c, -s], [s, c]])


def _smooth(u):
    return u * u * (3 - 2 * u)


def _segments(start, waypoints, retreat_first=False):
    """Turn along the short arc, walk a straight segment, then optionally face a target."""
    pose = start.copy()
    for index, point in enumerate(waypoints):
        p = np.asarray(point, dtype=float)
        if p.shape not in ((2,), (3,)) or not np.isfinite(p).all():
            raise ValueError("expected finite (x, y[, yaw]) waypoints")
        dx, dy = p[:2] - pose[:2]
        distance = np.hypot(dx, dy)
        if distance > 1e-7:
            heading = atan2(dy, dx)
            if retreat_first and index == 0:
                # Face the appliance while backing out of the door sweep.
                heading += pi
            turn = atan2(sin(heading - pose[2]), cos(heading - pose[2]))
            if abs(turn) > 1e-7:
                yield pose.copy(), np.array([0., 0., turn]), ceil(abs(turn) / .36)
                pose[2] += turn
            yield pose.copy(), np.array([dx, dy, 0.]), ceil(distance / .19)
            pose[:2] = p[:2]
        if p.size == 3:
            turn = atan2(sin(p[2] - pose[2]), cos(p[2] - pose[2]))
            if abs(turn) > 1e-7:
                yield pose.copy(), np.array([0., 0., turn]), ceil(abs(turn) / .36)
                pose[2] += turn


class Walk:
    """Advance a standing G1 over world-space waypoints, in metres and radians.

    Start from the office scale_only pose, with a level pelvis and parallel feet.
    Each advance writes only the floating base, legs and waist, then runs FK.
    Callers own the arms, fingers, scene joints and the clock. This does not
    plan obstacle clearance, simulate balance or integrate joint velocities.
    """

    def __init__(self, model, data, waypoints, dt=.02, *, retreat_first=False, lateral=False):
        if not np.isfinite(dt) or dt <= 0:
            raise ValueError("dt must be finite and positive")
        self.model, self.data = model, data
        self.dt = dt
        mj.mj_forward(model, data)
        self.start = np.array([*data.qpos[:2], 2 * atan2(data.qpos[6], data.qpos[3])])
        self.height = float(data.qpos[2])
        sides = ("left", "right")
        self.feet = [model.body(s + "_ankle_roll_link").id for s in sides]
        joints = ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")
        ids = np.array([[model.joint(f"{s}_{j}_joint").id for j in joints] for s in sides])
        self.q = model.jnt_qposadr[ids]
        self.v = model.jnt_dofadr[ids]
        self.bounds = model.jnt_range[ids]
        self.waist = [model.joint(f"waist_{j}_joint").qposadr[0] for j in ("yaw", "pitch")]
        self.rest = data.qpos[self.waist].copy()
        self.offset = (data.xpos[self.feet, :2] - self.start[:2]) @ _rotation(self.start[2])
        # Menagerie uses small sole spheres. The scale keyframe starts about
        # 2 mm inside the carpet, so level the feet against the actual plane.
        self.ground = data.geom("fetch_coke_floor").xpos[2]
        self.ankle_z = []
        for foot in self.feet:
            mask = (model.geom_bodyid == foot) & (model.geom_type == mj.mjtGeom.mjGEOM_SPHERE)
            sole = np.min(data.geom_xpos[mask, 2] - model.geom_size[mask, 0])
            self.ankle_z.append(data.xpos[foot, 2] + self.ground - sole)
        self.level = float(np.mean(self.ankle_z - data.xpos[self.feet, 2]))
        self.jac = np.empty((6, model.nv))
        self.segments = list(_segments(self.start, waypoints, retreat_first))
        if lateral:
            # A short step-and-close shuffle along the workbench, facing +X.
            delta = np.array([*waypoints[0], self.start[2]]) - self.start
            if abs(delta[0]) > 1e-5 or abs(sin(self.start[2])) > 1e-5:
                raise ValueError("expected an axis-aligned sidestep")
            self.segments = [(self.start, delta, ceil(abs(delta[1]) / .065))]
        self.ticks = max(1, round(.46 / dt))
        self.settle = max(1, round(.36 / dt))
        count = sum(n + 1 for _, _, n in self.segments)
        self.total_steps = count * self.ticks + (2 * self.settle if count else 0)
        self.frame = 0
        self._motion = self._frames()

    def _frames(self):
        # Each footprint has its own fixed world pose until that leg swings.
        feet = np.tile(self.start, (2, 1))
        for k in range(1, self.settle + 1):
            u = _smooth(k / self.settle)
            yield self.start, feet, 0, 0., 0., self.level - .030 * u**2
        swing = 0
        for start, delta, n in self.segments:
            for i in range(n + 1):
                initial = feet[swing].copy()
                target = start + delta * (min(i + 1, n) / n)
                for k in range(1, self.ticks + 1):
                    u = k / self.ticks
                    # Half a stride to start and stop; constant forward speed
                    # between the first and last steps of each straight or turn.
                    progress = i + u - .5
                    if i == 0:
                        progress = .5 * u**2
                    elif i == n:
                        progress = n - .5 * (1 - u)**2
                    pose = start + delta * (progress / n)
                    phase = sin(pi * u)
                    sway = (2 * swing - 1) * phase
                    pose[:2] += _rotation(pose[2])[:, 1] * (.010 * sway)
                    # Brief double support on both sides of the transfer.
                    v = min(1., max(0., (u - .08) / .84))
                    feet[swing] = initial + (target - initial) * _smooth(v)
                    lift = .047 * sin(pi * v)**2
                    yield pose, feet, swing, lift, sway, self.level - .030 + .007 * phase**2
                swing = 1 - swing
        for k in range(1, self.settle + 1):
            u = _smooth(k / self.settle)
            yield feet[0], feet, 0, 0., 0., (self.level - .030) * (1 - u)**2

    def _solve(self, targets, quats):
        """Warm-start damped six-axis ankle IK. Only use each leg's six columns."""
        m, d = self.model, self.data
        # At exact knee extension the vertical Jacobian is singular.
        knees = self.q[:, 3]
        d.qpos[knees] = np.maximum(d.qpos[knees], .012)
        error = np.empty(6)
        for _ in range(10):
            mj.mj_kinematics(m, d)
            mj.mj_comPos(m, d)
            converged = True
            for j, body in enumerate(self.feet):
                error[:3] = targets[j] - d.xpos[body]
                mj.mju_subQuat(error[3:], quats[j], d.xquat[body])
                error[3:] = d.xmat[body].reshape(3, 3) @ error[3:]
                if error @ error < 1e-12:
                    continue
                converged = False
                mj.mj_jacBody(m, d, self.jac[:3], self.jac[3:], body)
                jac = self.jac[:, self.v[j]]
                dq = np.linalg.solve(jac.T @ jac + 1e-7 * np.eye(6), jac.T @ error)
                q = self.q[j]
                d.qpos[q] = np.clip(d.qpos[q] + dq, *self.bounds[j].T)
            if converged:
                break

    def advance(self):
        """Move one control tick. True on the last frame and all later calls."""
        if self.frame >= self.total_steps:
            return True
        pose, feet, swing, lift, sway, dz = next(self._motion)
        qpos = self.data.qpos
        half = pose[2] / 2
        qpos[:7] = [*pose[:2], self.height + dz, cos(half), 0., 0., sin(half)]
        qpos[self.waist] = self.rest + [.042 * sway, .025 * sway**2]
        targets, quats = np.empty((2, 3)), np.empty((2, 4))
        for j, (x, y, yaw) in enumerate(feet):
            targets[j, :2] = [x, y] + _rotation(yaw) @ self.offset[j]
            targets[j, 2] = self.ankle_z[j] + (lift if j == swing else 0.)
            quats[j] = [cos(yaw / 2), 0., 0., sin(yaw / 2)]
        self._solve(targets, quats)
        mj.mj_forward(self.model, self.data)
        self.frame += 1
        return self.frame == self.total_steps
