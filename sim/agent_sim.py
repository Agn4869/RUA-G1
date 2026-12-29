"""Offline bimanual agent. All poses in metres relative to G1's fixed pelvis.
The planner reads MuJoCo state, never a motion file or a hardware endpoint.
"""

import pathlib
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj
import virtual
from rgbd import HeadCamera

import sys
PROJECT = pathlib.Path(__file__).resolve().parents[1]
if str(PROJECT) not in sys.path:
    sys.path.append(str(PROJECT))
from agent.perception import locate
from agent.bimanual import BimanualPolicy, palms, STAGES, H, PAD, YAW, RIM, TABLE, DT, SIDES

basket_scene = PROJECT / "assets/office/scene/g1_table.xml"


def load_props(root, world):
    office = ET.parse(basket_scene)
    bodies = [
        office.find(".//body[@name='%s']" % name) for name in ("basket", "bottle")
    ]
    meshes = {g.get("mesh") for b in bodies for g in b.iter("geom")}
    materials = {g.get("material") for b in bodies for g in b.iter("geom")}
    for asset in office.find("asset"):
        if asset.get("name") in (
            meshes if asset.tag == "mesh" else materials
        ) and asset.get("name"):
            if asset.get("file"):
                asset.set("file", str(basket_scene.parent / asset.get("file")))
            root.find("asset").append(asset)
    for b in bodies:
        world.append(b)


def vec(v):
    return " ".join(map(str, v))


def scene(root, robot_only=False, *, with_table=True):
    world = root.find("worldbody")
    root.find("option").attrib.update(
        timestep=str(DT),
        cone="elliptic",
        impratio="30",
        iterations="40",
        tolerance="1e-9",
    )
    # Keep the original inertial and visual geometry.
    for side in SIDES:
        hand = world.find(".//body[@name='%s_rubber_hand']" % side)
        hand.find("geom[@name='%s_rubber_hand_visual']" % side).set(
            "rgba", ".10 .15 .21 1"
        )
        shell = hand.find("geom[@name='%s_rubber_hand_shell']" % side)
        shell.attrib.update(
            friction="1.7 .008 .001",
            condim="6",
            solref=".008 1",
            solimp=".95 .99 .001",
            priority="2",
        )
        hand.remove(shell)
        # Offline convex decomposition of each fixed rubber hand in its own frame.
        with np.load(
            pathlib.Path(__file__).resolve().parents[1] / "assets/g1" / (side + "_segments.npz")
        ) as pieces:
            for key in pieces.files:
                name = side + "_rubber_" + key
                ET.SubElement(
                    root.find("asset"),
                    "mesh",
                    name=name,
                    vertex=vec(pieces[key].ravel()),
                )
                ET.SubElement(
                    hand,
                    "geom",
                    {
                        **shell.attrib,
                        "name": name,
                        "mesh": name,
                        "group": "4",
                        "rgba": ".05 .8 .74 .65",
                        "density": "0",
                    },
                )
        ET.SubElement(
            hand,
            "site",
            name=side + "_tcp",
            pos=".056 0 0",
            size=".001",
            rgba="0 0 0 0",
        )
    for g in world.iter("geom"):
        if g.get("name", "").endswith("_shell") or "puppet" in g.get("name", ""):
            g.set("group", "3")

    def geom(parent, name, pos, size, color, kind="box", **kw):
        ET.SubElement(
            parent,
            "geom",
            name=name,
            type=kind,
            pos=vec(pos),
            size=vec(size),
            rgba=color,
            **kw
        )

    display = ET.parse(pathlib.Path(__file__).resolve().parents[1] / "assets/g1/head_visual.xml")
    root.find("asset").extend(display.findall("mesh"))
    head = world.find(".//body[@name='head_link']")
    head.remove(head.find("geom[@name='head_link']"))
    for surface in display.findall("geom"):
        surface.attrib.update(group="1", contype="0", conaffinity="0", mass="0")
        head.append(surface)
    # Keep a single collision representation in the offline manipulation task.
    for body in world.iter("body"):
        for g in list(body.findall("geom")):
            if (
                g.get("name", "").startswith("puppet_collision_head_")
                or g.get("name") == "head_link_shell"
            ):
                body.remove(g)
    for region in display.findall("collision"):
        ET.SubElement(head, "geom", region.attrib, group="3", density="0")
    if robot_only:
        return
    if with_table:
        wood = ".58 .41 .26 1"
        geom(world, "table", [0.47, 0, TABLE - 0.03], [0.285, 0.53, 0.03], wood)
        for x in (0.22, 0.71):
            for y in (-0.48, 0.48):
                geom(
                    world,
                    "leg%.2f%.2f" % (x, y),
                    [x, y, -0.39],
                    [0.019, 0.019, 0.44],
                    ".12 .18 .23 1",
                )
    # D435 link already carries the G1 mounting pose. Optical forward is link +X.
    mount = world.find(".//body[@name='d435_link']")
    ET.SubElement(mount, "camera", name="head_rgbd", xyaxes="0 -1 0 0 0 1",
                  fovy=str(np.degrees(2*np.arctan(180/320))))
    if with_table:
        load_props(root, world)
    ET.SubElement(
        world,
        "light",
        pos="1 -.6 1.8",
        dir="-.4 .15 -1",
        diffuse=".58 .56 .53",
        castshadow="true",
        cutoff="55",
    )
    root.find("visual/headlight").set("diffuse", ".42 .42 .42")
    for key in root.findall("visual/global"):
        key.set("offwidth", "1400")
        key.set("offheight", "1050")


def build(initial=None, *, with_table=True):
    return virtual.build(lambda root: scene(root, with_table=with_table), initial)


class IK:
    """Damped resolved-rate IK, one 6D palm constraint per redundant arm."""

    def __init__(self, m):
        self.m = m
        self.d = mj.MjData(m)
        self.ids = [m.site(s + "_tcp").id for s in SIDES]
        self.J = np.zeros((6, m.nv))
        self.lo, self.hi = m.jnt_range[:14].T
        self.q = np.array(
            [-0.65, 0.35, 0, -0.4, 0, 0.98, 0, -0.65, -0.35, 0, -0.4, 0, 0.98, 0]
        )
        c, s = np.cos(YAW), np.sin(YAW)
        self.orient = [
            np.array([[c, -s * k, 0], [s * k, c, 0], [0, 0, 1]]) for k in (1, -1)
        ]
        self.reg = np.eye(6) * 0.00009

    def solve(self, targets, iterations=6):
        m, d = self.m, self.d
        for _ in range(iterations):
            d.qpos[:14] = self.q
            mj.mj_kinematics(m, d)
            mj.mj_comPos(m, d)
            # Site frames are refreshed by mj_fwdPosition, use body frames directly here.
            worst = 0.0
            for i, site in enumerate(self.ids):
                b = m.site_bodyid[site]
                rot = d.xmat[b].reshape(3, 3)
                point = d.xpos[b] + rot @ m.site_pos[site]
                dp = targets[i] - point
                rot = rot @ self.orient[i].T
                dr = 0.5 * np.array(
                    [
                        rot[1, 2] - rot[2, 1],
                        rot[2, 0] - rot[0, 2],
                        rot[0, 1] - rot[1, 0],
                    ]
                )
                worst = max(worst, np.linalg.norm(dp), 0.12 * np.linalg.norm(dr))
                if np.linalg.norm(dp) < 0.00005 and np.linalg.norm(dr) < 0.0005:
                    continue
                mj.mj_jac(m, d, self.J[:3], self.J[3:], point, b)
                sl = slice(7 * i, 7 * i + 7)
                J = self.J[:, sl].copy()
                J[3:] *= 0.15
                bias = np.zeros(7)
                sign = 1 - 2 * i
                bias[1] = np.clip(0.18 * sign - self.q[sl][1], -0.055, 0.055)
                angles = self.q[sl]
                bias[6] = -np.clip(
                    angles[6] - np.clip(angles[6], -1.29, 1.29), -0.10, 0.10
                )
                bias[5] = -np.clip(
                    angles[5] - np.clip(angles[5], -1.22, 1.22), -0.10, 0.10
                )
                delta = bias + J.T @ np.linalg.solve(
                    J @ J.T + self.reg, np.concatenate((dp, dr * 0.15)) - J @ bias
                )
                self.q[sl] += delta / max(1.0, np.max(np.abs(delta)) / 0.17)
            self.q = np.clip(self.q, self.lo + 0.012, self.hi - 0.012)
            if worst < 0.00008:
                break
        return self.q.copy(), worst


class Agent(BimanualPolicy):
    @property
    def now(self):
        return self.d.time

    def __init__(self, model=None, seed=0, initial=None, *, with_table=True):
        self.initial_q = np.array(
            virtual.START if initial is None else initial, dtype=float
        )
        if self.initial_q.shape != (29,) or not np.isfinite(self.initial_q).all():
            raise ValueError("需要完整的 29 轴起姿")
        self.m = model if model is not None else build(self.initial_q, with_table=with_table)
        self.with_table = mj.mj_name2id(self.m, mj.mjtObj.mjOBJ_GEOM, "table") >= 0
        self.d = mj.MjData(self.m)
        self.ik = IK(self.m)
        self.pads = {
            g: i
            for i, s in enumerate(SIDES)
            for g in range(self.m.ngeom)
            if self.m.geom(g).name.startswith(s + "_rubber_part")
        }
        self.can_id = self.m.geom("can_collision").id if self.with_table else None
        self.floor = self.m.geom("bottom").id if self.with_table else None
        self.kp = np.tile([520, 520, 370, 380, 110, 115, 110], 2)
        self.kd = np.tile([25, 25, 10, 13, 2.6, 3.6, 2.8], 2)
        self.camera = HeadCamera(self.m)
        self.reset(seed)

    def observe(self):
        self.rgb, self.depth = self.camera.capture(self.d)
        self.frame_time = self.now
        if not self.with_table:
            self.seen_can = self.seen_basket = False
            return
        can, basket = locate(self.rgb, self.depth, self.camera.origin, self.camera.focal, self.camera.rotation)
        self.seen_can = can is not None
        self.seen_basket = basket is not None
        if self.seen_can:
            self.can = can
            self.last_seen = self.now
        if self.seen_basket:
            # Retain the last clear view when arms cover part of the rim.
            if not np.isfinite(self.basket).all() or np.linalg.norm(basket-self.basket) > .006:
                self.basket = basket
            self.last_rim = self.now

    def close(self):
        self.camera.renderer.close()

    def reset(self, seed):
        self.seed = int(seed)
        rng = np.random.default_rng(self.seed)
        sign = rng.choice([-1, 1])
        y = sign * rng.uniform(0.078, 0.091)
        by = -sign * rng.uniform(0.121, 0.128)
        m, d = self.m, self.d
        mj.mj_resetData(m, d)
        if self.with_table:
            d.joint("basket_free").qpos[:3] = [
                rng.uniform(0.443, 0.458),
                by,
                TABLE + 0.0001,
            ]
            d.joint("bottle_free").qpos[:3] = [
                rng.uniform(0.31, 0.336),
                y,
                TABLE + H + 0.0004,
            ]
        self.home = np.array([0.349, 0.0, 0.281, 0.15])
        self.pose = self.home.copy()
        self.ik = IK(m)
        ready, err = self.ik.solve(palms(self.pose[:3], self.pose[3]), 50)
        self.ref = self.initial_q[15:].copy()

        # Raise beside the table, then clear the basket handle before reaching in.
        # These are clearance postures, not recorded motion or object targets.
        def mirror(q):
            return np.r_[q, np.array(q) * [1, -1, -1, 1, -1, 1, -1]]

        self.approach = [
            self.ref,
            mirror([0.25, 1.31, 0, 1.40, 0, 0, 0]),
            mirror([-1.0, 1.05, 0, 0.26, 0, 0.6, 0]),
            mirror([-1.1, 0.45, 0, -0.3, 0, 1.15, 0]),
            ready,
        ]
        self.breaks = np.cumsum(
            [0.0]
            + [
                max(0.55, 1.4 * np.max(abs(x - y)))
                for x, y in zip(self.approach, self.approach[1:])
            ]
        )
        d.qpos[:14] = self.ref
        mj.mj_forward(m, d)
        self.can = np.full(3, np.nan)
        self.basket = np.full(3, np.nan)
        self.last_seen = self.last_rim = -np.inf
        self.observe()
        self.initial = self.can
        self.initial_basket = self.basket
        self.torque_limit = m.jnt_actfrcrange[:14, 1].copy()
        self.grasped = False
        self.replans = 0
        self.phase = 0
        self.events = []
        self.reason = ""
        self.touch = [False, False]
        self.palm = [False, False]
        self.max_lift = self.grip_time = self.missing = 0.0
        self.lifted = False
        self.released = False
        self.stable = 0.0
        self.bin_error = None
        self.start_time = d.time
        self.collisions = set()
        self.joint_path = [self.ref.copy()]
        self.press = 0.033 + PAD - 0.009
        if not self.with_table:
            return
        self.move(0, self.home, self.breaks[-1] + 0.18)
        if not self.seen_can or not self.seen_basket:
            self.finish("RGB-D 未识别到可乐罐或果篮，请重新摆放")
            return
        self.clear = self.basket[2] + H + RIM + 0.054
        self.still_since = None

    def contacts(self):
        self.touch = [False, False]
        self.palm = [False, False]
        self.on_floor = False
        for c in self.d.contact:
            a, b = map(int, c.geom)
            if self.can_id in (a, b):
                other = b if a == self.can_id else a
                if other in self.pads:
                    side = self.pads[other]
                    self.touch[side] = True
                    body = self.m.geom_bodyid[other]
                    local = (c.pos - self.d.xpos[body]) @ self.d.xmat[body].reshape(
                        3, 3
                    )
                    if 0.015 <= local[0] <= 0.064 and abs(local[2]) < 0.039:
                        self.palm[side] = True
                elif other == self.floor:
                    self.on_floor = True
            elif c.dist < -0.001 and (not self.with_table or {a, b} != {self.floor, self.m.geom("table").id}):
                self.collisions.add((self.m.geom(a).name, self.m.geom(b).name))

    def advance_physics(self, ref):
        m,d=self.m,self.d
        for _ in range(5):
            d.qfrc_applied[:14] = (
                self.kp * (ref - d.qpos[:14]) - self.kd * d.qvel[:14] + d.qfrc_bias[:14]
            )
            np.clip(
                d.qfrc_applied[:14],
                -self.torque_limit,
                self.torque_limit,
                out=d.qfrc_applied[:14],
            )
            mj.mj_step(m, d)
        self.contacts()

    def step(self):
        """One 10 ms observation and planning cycle, five physical substeps."""
        if not self.with_table or self.phase >= 9:
            return
        m, d = self.m, self.d
        # Reacquire at the start of approach before the first lateral command.
        entering = self.phase in (1, 2) and self.now == self.start_time
        if self.now == 0 or entering or self.now-self.frame_time >= (.4 if self.phase == 0 else .15):
            self.observe()
        if (self.now == 0 and not (self.seen_can and self.seen_basket)) or self.now-self.last_seen > .5 or self.now-self.last_rim > 4.0:
            self.finish("RGB-D 目标遮挡过久，停止本局")
            return
        plan = self.plan()
        if plan is None:
            return
        ref, u = plan
        self.advance_physics(ref)
        if self.collisions:
            self.finish("检测到意外碰撞")
            return
        self.grip_time = self.grip_time + 0.01 if all(self.palm) else 0
        self.missing = 0 if all(self.palm) else self.missing + 0.01
        if (u >= 1 and self.phase < 8) or (self.phase == 8 and self.now-self.frame_time >= .095):
            self.observe()
        c = self.can
        self.max_lift = max(self.max_lift, c[2] - TABLE - H)
        if self.phase in (4, 5, 6) and self.missing > 0.08:
            self.finish("掌心接触丢失")
            return
        if self.phase == 8 and self.frame_time == self.now:
            self.bin_error = np.linalg.norm(c[:2] - self.basket[:2])
            inside = (
                self.on_floor
                and not any(self.touch)
                and ((c[0] - self.basket[0]) / 0.10) ** 2
                + ((c[1] - self.basket[1]) / 0.056) ** 2
                < 1
                and self.seen_can
                and abs(c[2]-self.basket[2]-H-.009) < .008
            )
            if not inside:
                self.still_since = None
            elif self.still_since is None or np.linalg.norm(c-self.rest_center) > .003:
                self.still_since, self.rest_center = self.now, c.copy()
            self.stable = 0 if self.still_since is None else self.now-self.still_since
        if u >= 1:
            # Once palms open the nearer wrist can briefly hide the can.
            # Stage 7 only checks detachment. Stage 8 needs fresh visual confirmation.
            if self.phase < 7 and not self.seen_can:
                self.finish("RGB-D 未能确认罐体位置")
                return
            self.decide()

    def run(self, verbose=False):
        while self.phase < 9:
            old = self.phase
            self.step()
            if verbose and old != self.phase:
                print(
                    old,
                    round(self.d.time, 2),
                    self.can.round(4),
                    self.touch,
                    self.collisions,
                    "err",
                    round(max(abs(self.d.qpos[:14] - self.ref)), 3),
                )
        return self.phase == 9
