"""Side-pinch task for the office. Only the guided G1 is posed here."""

import math

import mujoco as mj
import numpy as np

from office_task.arm import ArmIK
from office_task.walk import Walk


def ease(t):
    u = min(1., max(0., t))
    return u*u*(3-2*u)


class Carton:
    def __init__(self, m, d):
        self.m, self.d = m, d
        self.paper = m.geom("paper").id
        self.top = m.geom("carton_top").id
        self.pads = [m.geom(f"{s}_palm_pad").id for s in ("left", "right")]
        self.arms = [ArmIK(m, side) for side in ("left", "right")]
        for arm in self.arms:
            arm.tip = arm.palm
            arm.offset = np.array([.036, 0., .04])
        self.start_xy = d.body("carton").xpos[:2].copy()
        self.goal_y = -3.14
        self.peak = self.max_tilt = self.carry = self.still = 0.
        self.support = self.longest = 0.
        self.on_table = self.extra = self.done = False
        self.normal, self.up = np.zeros(2), np.zeros(2)
        self.force = np.zeros(6)
        self.stage = "idle"
        self.elapsed = 0.
        self.error = 0.
        self.reason = ""

    def metrics(self):
        d, m = self.d, self.m
        pos = d.geom_xpos[self.paper]
        z = d.geom_xmat[self.paper].reshape(3, 3)[2]
        floor = d.geom_xpos[self.top, 2] + m.geom_size[self.top, 2]
        lift = float(pos[2] - abs(z) @ m.geom_size[self.paper] - floor)
        tilt = math.degrees(math.acos(np.clip(z[2], -1., 1.)))
        distance = float(np.linalg.norm(d.qpos[:2] - pos[:2]))
        return dict(at_box=distance < .52, box_distance_m=distance,
                    box_lift_m=lift, box_max_lift_m=self.peak,
                    box_travel_m=float(np.linalg.norm(pos[:2]-self.start_xy)),
                    box_carried_m=self.carry, box_tilt_deg=tilt, box_peak_tilt_deg=self.max_tilt,
                    box_gripped=bool(np.all(self.normal > .01)), box_stable=self.still >= .5,
                    box_support_s=self.longest, box_rest_s=self.still,
                    box_palm_normal_N=self.normal.tolist(), box_palm_up_N=self.up.tolist(),
                    box_on_table=self.on_table, box_extra_contact=self.extra,
                    box_phase=self.stage, box_ik_error_m=self.error)

    def observe(self, dt):
        m, d = self.m, self.d
        self.normal.fill(0.)
        self.up.fill(0.)
        self.on_table = self.extra = False
        for i, c in enumerate(d.contact):
            g, h = c.geom
            if g != self.paper and h != self.paper:
                continue
            other = g if h == self.paper else h
            mj.mj_contactForce(m, d, i, self.force)
            if self.force[0] < .001:
                continue
            if other == self.top:
                self.on_table = True
            elif other in self.pads:
                j = self.pads.index(other)
                self.normal[j] += self.force[0]
                self.up[j] += (1 if h == self.paper else -1) * (c.frame.reshape(3,3)[:,2] @ self.force[:3])
            else:
                self.extra = True
        s = self.metrics()
        self.peak = max(self.peak, s["box_lift_m"])
        self.max_tilt = max(self.max_tilt, s["box_tilt_deg"])
        supported = (s["box_gripped"] and not self.extra and not self.on_table
                     and s["box_lift_m"] > .025 and min(self.up) > .01)
        self.support = self.support + dt if supported else 0.
        self.longest = max(self.longest, self.support)
        if supported:
            self.carry = max(self.carry, s["box_travel_m"])
        vel = d.joint("carton_free").qvel
        resting = (self.on_table and not self.extra and max(self.normal) < .01
                   and s["box_tilt_deg"] < 5. and abs(s["box_lift_m"]) < .002
                   and np.linalg.norm(vel[:3]) < .01 and np.linalg.norm(vel[3:]) < .05)
        self.still = self.still + dt if resting else 0.

    def pose(self, gap, height, mix=1.):
        d = self.d
        for i, (side, arm) in enumerate(zip((1., -1.), self.arms)):
            R = np.array([[0.,0.,1.], [-side,0.,0.], [0.,-side,0.]])
            xyz = np.array([4.2, d.qpos[1]+side*gap, height])
            if mix < 1.:
                q = self.wide[i]
            else:
                q = arm.solve(d, xyz, rotation=R, iterations=20).q
            arm.apply(d, (1-mix)*self.home[i]+mix*q)
            # Straight fingers, abducted thumbs. Only the two base pads collide.
            d.qpos[arm.finger_qadr] *= 1-mix
            for adr, *_ in arm.mimics:
                d.qpos[adr] *= 1-mix
            if mix == 1.:
                self.error = max(self.error, arm.measure(d, xyz)["error_m"])

    def prepare(self):
        d = self.d
        self.home = [d.qpos[a.qadr].copy() for a in self.arms]
        self.wide = []
        for side, arm in zip((1., -1.), self.arms):
            scratch = mj.MjData(self.m)
            scratch.qpos[:] = d.qpos
            scratch.qpos[arm.qadr] = [-.5,side*.58,0.,0.,0.,0.,0.]
            R = np.array([[0.,0.,1.], [-side,0.,0.], [0.,-side,0.]])
            self.wide.append(arm.solve(scratch, [4.2, d.qpos[1]+side*.21, .93],
                                       rotation=R, iterations=85).q)

    def move(self):
        d = self.d
        self.elapsed += .02
        t = self.elapsed
        gap = .12275
        if self.stage == "reach":
            if t < .03:
                self.prepare()
            self.pose(.21, .93, ease(t/1.6))
            if t >= 1.6-1e-8:
                self.stage, self.elapsed = "close", 0.
            return "双掌对准箱壁", False
        if self.stage == "close":
            self.pose(.21 + (gap-.21)*ease(t/.9), .93)
            if t >= 1.1-1e-8:
                if min(self.normal) < .01 or self.extra:
                    self.reason = "未确认双侧掌根夹持"
                    self.stage, self.elapsed = "release", 0.
                else:
                    self.stage, self.elapsed = "lift", 0.
            return "双侧掌根夹紧", False
        if self.stage == "lift":
            self.pose(gap, .93+.10*ease(t/1.2))
            if t >= 1.6-1e-8:
                if self.support < .25:
                    self.reason = "箱底未稳定离面或双掌未独立承重"
                    self.stage, self.elapsed = "lower", 0.
                else:
                    self.walk = Walk(self.m, d, [(3.84,self.goal_y)], lateral=True)
                    self.stage, self.elapsed = "carry", 0.
            return "检查箱底离面与双掌承重", False
        if self.stage == "carry":
            arrived = self.walk.advance()
            self.pose(gap, 1.03)
            if arrived:
                self.stage, self.elapsed = "lower", 0.
            return "侧步搬运纸箱", False
        if self.stage == "lower":
            self.pose(gap, 1.03-.10*ease(t/1.4))
            if t >= 1.6-1e-8:
                self.stage, self.elapsed = "release", 0.
            return "放低纸箱", False
        if self.stage == "release":
            self.pose(gap+(.21-gap)*ease(t/.9), .93)
            if t >= 1.1-1e-8:
                self.stage, self.elapsed = "withdraw", 0.
            return "松开双掌", False
        self.pose(.21, .93, 1-ease(t/1.6))
        return "撤手并等待落稳", t >= 2.4-1e-8

    def finish(self):
        s = self.metrics()
        self.done = True
        self.stage = "finished"
        if self.reason:
            return False, self.reason
        if self.peak < .05 or self.longest < 1. or self.carry < .35:
            return False, "离面或双掌搬运距离未达标"
        if self.max_tilt > 15. or not s["box_stable"]:
            return False, "纸箱倾斜或撤手后未落稳"
        if np.linalg.norm(self.d.body("carton").xpos[:2]-[4.2, self.goal_y]) > .03:
            return False, "未到达放置区"
        return True, "双侧掌垫已搬运纸箱并撤手，箱体落稳"
