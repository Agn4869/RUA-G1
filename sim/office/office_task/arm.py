"""Kinematic arm placement for the office G1/Revo2 model, simulation only.

Targets are world coordinates in metres. The left endpoint is a point below
the palm for the basket arch. The right endpoint is the index finger pad at
the recessed door lip. IK residuals and geometric contacts are separate from
evidence of a sustained, load-bearing grasp.
"""

from dataclasses import dataclass

import mujoco as mj
import numpy as np


_ARM = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
        "wrist_roll", "wrist_pitch", "wrist_yaw")
_FINGERS = ("thumb_metacarpal", "thumb_proximal", "index_proximal",
            "middle_proximal", "ring_proximal", "pinky_proximal")

# Columns are the palm axes in the world frame. +X points into a closing hand
# and +Z extends out along the straight fingers in BrainCo's palm convention.
BASKET_ROTATION = np.array([[0., 0., -1.], [0., -1., 0.], [-1., 0., 0.]])
# Approach the 25 mm side recess obliquely to clear the adjacent tea table.
_C, _S = np.cos(np.deg2rad(42)), np.sin(np.deg2rad(42))
SLOT_ROTATION = np.array([[_C, 0., -_S], [_S, 0., _C], [0., -1., 0.]])


@dataclass(frozen=True)
class IKResult:
    q: np.ndarray
    point: np.ndarray
    error_m: float
    rotation_error_rad: float


def _vector(value, length):
    a = np.asarray(value, dtype=float)
    if a.shape != (length,) or not np.isfinite(a).all():
        raise ValueError(f"expected {length} finite values")
    return a


class ArmIK:
    """Seven named arm joints, six active finger joints and URDF mimics."""

    def __init__(self, model, side):
        if side not in ("left", "right"):
            raise ValueError("expected left or right")
        self.model = model
        self.side = side
        self.palm = model.body(f"{side}_hand_base_link").id
        self.tip = self.palm if side == "left" else model.body("right_index_touch_link").id
        self.offset = np.array([.031, 0., .086]) if side == "left" else np.zeros(3)
        self.rotation = (BASKET_ROTATION if side == "left" else SLOT_ROTATION).copy()
        joints = [model.joint(f"{side}_{name}_joint") for name in _ARM + _FINGERS]
        self.qadr = np.array([int(j.qposadr[0]) for j in joints[:7]])
        self.vadr = np.array([int(j.dofadr[0]) for j in joints[:7]])
        self.finger_qadr = np.array([int(j.qposadr[0]) for j in joints[7:]])
        self.lo, self.hi = np.array([j.range for j in joints[:7]]).T
        self.finger_limits = np.array([j.range for j in joints[7:]]).T
        self.ctrl = np.array([model.actuator(j.name).id for j in joints])
        self.mimics = []
        active = {j.id: i for i, j in enumerate(joints[7:])}
        for i in range(model.neq):
            if model.eq_type[i] != mj.mjtEq.mjEQ_JOINT or model.eq_obj2id[i] not in active:
                continue
            distal = model.joint(int(model.eq_obj1id[i]))
            if distal.name.startswith(f"{side}_") and distal.name.endswith("_distal_joint"):
                self.mimics.append((distal.qposadr[0], active[model.eq_obj2id[i]],
                                    model.eq_data[i, :5].copy(), distal.range.copy()))
        descendants = {self.palm}
        for i, parent in enumerate(model.body_parentid):
            if parent in descendants:
                descendants.add(i)
        self.hand_geoms = set(np.flatnonzero(np.isin(model.geom_bodyid, list(descendants))))
        self._work = mj.MjData(model)
        self._jp = np.zeros((3, model.nv))
        self._jr = np.zeros_like(self._jp)

    def finger_angles(self, closure):
        """Kinematic pre-shape to closure in radians, in named actuator order."""
        if not 0 <= closure <= 1:
            raise ValueError("closure must be in [0, 1]")
        if self.side == "left":
            # Stop at the arc of the 17 mm reed. Uniform curl drives the
            # shorter fingers through the arch well before the middle finger.
            start = np.array([.95, .05, 0., 0., 0., 0.])
            end = np.array([.95, .51, .623, .790, .742, .530])
        else:
            # Keep the leading index nearly extended for the thin side slot.
            start = np.array([.40, .15, 0., .55, .65, .70])
            end = np.array([.70, .35, .18, .95, 1.10, 1.10])
        return np.clip(start + closure * (end - start), *self.finger_limits)

    def _fingers(self, data, closure):
        angles = self.finger_angles(closure)
        data.qpos[self.finger_qadr] = angles
        for adr, index, coefficients, limits in self.mimics:
            distal = np.polynomial.polynomial.polyval(angles[index], coefficients)
            data.qpos[adr] = np.clip(distal, *limits)
        return angles

    def _point(self, data):
        return data.xpos[self.tip] + data.xmat[self.tip].reshape(3, 3) @ self.offset

    def measure(self, data, target_xyz):
        """Measure actual qpos, including finger deflection, without editing data."""
        self._work.qpos[:] = data.qpos
        mj.mj_kinematics(self.model, self._work)
        point = self._point(self._work)
        delta = _vector(target_xyz, 3) - point
        return dict(point=point.tolist(), delta=delta.tolist(), error_m=float(np.linalg.norm(delta)))

    def solve(self, data, target_xyz, *, rotation=None, iterations=60, closure=0.0):
        """Solve on scratch data. Optional rotation is a world-from-palm matrix."""
        goal = _vector(target_xyz, 3)
        R = self.rotation if rotation is None else np.asarray(rotation, dtype=float)
        if R.shape != (3, 3) or not np.allclose(R.T @ R, np.eye(3), atol=1e-6) or np.linalg.det(R) < 0:
            raise ValueError("expected a proper 3x3 rotation")
        if not isinstance(iterations, int) or iterations < 1:
            raise ValueError("iterations must be positive")
        quat, local = np.empty(4), np.empty(3)
        mj.mju_mat2Quat(quat, R.flatten())
        work = self._work
        work.qpos[:] = data.qpos
        self._fingers(work, closure)
        q = np.clip(work.qpos[self.qadr], self.lo, self.hi)
        best_cost = np.inf
        weight = .012 if self.side == "right" else .025
        for i in range(iterations + 1):
            work.qpos[self.qadr] = q
            mj.mj_kinematics(self.model, work)
            point = self._point(work)
            mj.mju_subQuat(local, quat, work.xquat[self.palm])
            omega = work.xmat[self.palm].reshape(3, 3) @ local
            residual = np.r_[goal - point, weight * omega]
            cost = residual @ residual
            if cost < best_cost:
                best_cost = cost
                best = IKResult(q.copy(), point.copy(), float(np.linalg.norm(goal - point)),
                                float(np.linalg.norm(omega)))
            if i == iterations or (best.error_m < .0001 and best.rotation_error_rad < .002):
                break
            mj.mj_comPos(self.model, work)
            mj.mj_jac(self.model, work, self._jp, self._jr, point, self.tip)
            J = np.vstack((self._jp[:, self.vadr], weight * self._jr[:, self.vadr]))
            lhs = J.T @ J + .012**2 * np.eye(7)
            rhs = J.T @ residual
            dq = np.linalg.solve(lhs, rhs)
            free = ~(((q <= self.lo + 1e-7) & (dq < 0)) | ((q >= self.hi - 1e-7) & (dq > 0)))
            if not free.all():
                dq[:] = 0.
                dq[free] = np.linalg.solve(lhs[np.ix_(free, free)], rhs[free])
            dq *= min(1., .18 / max(np.max(np.abs(dq)), 1e-12))
            q = np.clip(q + dq, self.lo, self.hi)
        return best

    def apply(self, data, q, closure=0.0):
        """Pose only this arm and hand for a kinematic preview. No object edits."""
        arm = np.clip(_vector(q, 7), self.lo, self.hi)
        fingers = self._fingers(data, closure)
        data.qpos[self.qadr] = arm
        data.ctrl[self.ctrl] = np.r_[arm, fingers]
        mj.mj_forward(self.model, data)

    def contacts(self, data, geom_ids):
        """List current hand/target contact pairs after mj_forward, with signed gaps."""
        targets = set(geom_ids)
        result = []
        for c in data.contact:
            a, b = map(int, c.geom)
            if b in self.hand_geoms:
                a, b = b, a
            if a in self.hand_geoms and b in targets and c.dist <= 0:
                result.append(dict(hand=self.model.geom(a).name, target=self.model.geom(b).name,
                                   distance_m=float(c.dist), point=c.pos.tolist()))
        return result
