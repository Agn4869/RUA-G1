"""Isolated fixed-torso Mode 15 manipulation rig. All lengths in metres."""

from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares

ROOT = Path(__file__).resolve().parents[1]
URDF = ROOT / "tests/fixtures/smoke_assets/g1_29dof_mode_15_brainco_hand.urdf"
SIDES = ("left", "right")
DIGITS = ("thumb", "index", "middle", "ring", "pinky")
ARMS = [
    s + "_" + j + "_joint"
    for s in SIDES
    for j in "shoulder_pitch shoulder_roll shoulder_yaw elbow wrist_roll wrist_pitch wrist_yaw".split()
]
HANDS = [
    s + "_" + j + "_joint"
    for s in SIDES
    for j in ["thumb_metacarpal"] + [f + "_proximal" for f in DIGITS]
]
TIPS = [s + "_" + f for s in SIDES for f in DIGITS]
OPENED = np.array([1.5, 0, 0.10, 0.10, 0.10, 0.10])
TURN = 0.85
LIFT = 0.025
FPS = 20


def add(parent, tag, **attrs):
    return ET.SubElement(parent, tag, {k: str(v) for k, v in attrs.items()})


def hand_visuals(nodes, assets):
    """Fit Revo2 visual parts to the Mode 15 joint frames at zero flexion."""
    source = ROOT / "assets/office/deps/brain/revo2_system"
    bodies = {key.lower(): value for key, value in nodes.items()}

    def place(ref, parent, offset):
        name = ref.get("name").replace("_hand_base_link", "_base_link")
        body = bodies.get(name, parent)
        if body is None:
            raise ValueError(name)
        # Some URDF joint frames differ by 180 degrees from the visual CAD axes.
        pose = np.eye(4)
        pose[:3, :3] = Rotation.from_quat(
            np.fromstring(ref.get("quat", "1 0 0 0"), sep=" "), scalar_first=True
        ).as_matrix()
        pose[:3, 3] = np.fromstring(ref.get("pos", "0 0 0"), sep=" ")
        local = offset @ pose
        if parent is None:
            local = np.eye(4)
        elif body is not parent:
            joint = np.eye(4)
            joint[:3, :3] = Rotation.from_euler(
                "xyz", np.fromstring(body.get("euler"), sep=" ")
            ).as_matrix()
            joint[:3, 3] = np.fromstring(body.get("pos"), sep=" ")
            local = np.linalg.inv(joint) @ local
        for g in ref.findall("geom[@class='visual']"):
            part = g.get("mesh")
            if part not in known:
                add(assets, "mesh", name=part, file=files[part])
            pad = add(
                body,
                "geom",
                name=g.get("name"),
                mesh=known.get(part, part),
                type="mesh",
                pos=" ".join(map(str, local[:3, 3])),
                quat=" ".join(
                    map(
                        str,
                        Rotation.from_matrix(local[:3, :3]).as_quat(scalar_first=True),
                    )
                ),
                contype=0,
                conaffinity=0,
                mass=0,
                rgba=".22 .25 .29 1" if "_touch_" in name else ".80 .83 .87 1",
            )
            if "_touch_" in name:
                tip = name.split("_touch_")[0]
                pad.attrib.update(
                    contype="1",
                    conaffinity="2",
                    friction="1 .005 .001",
                    solref=".006 1",
                )
                add(
                    body,
                    "site",
                    name=tip,
                    pos=pad.get("pos"),
                    size=".026",
                    rgba="0 0 0 0",
                )
        for child in ref.findall("body"):
            if "_tip_" not in child.get("name"):
                place(child, body, local)

    by_path = {a.get("file"): a.get("name") for a in assets.findall("mesh")}
    for side in SIDES:
        path = source / "mjcf" / f"revo2_{side}.xml"
        ref = ET.parse(path)
        files = {
            e.get("name"): (path.parent / e.get("file").replace(chr(92), "/"))
            .resolve()
            .as_posix()
            for e in ref.findall("asset/mesh")
        }
        known = {part: by_path[file] for part, file in files.items() if file in by_path}
        place(ref.find(f".//body[@name='{side}_hand_base_link']"), None, np.eye(4))


def build(bottle_model="photo", configure=None):
    robot = ET.parse(URDF)
    root = ET.Element("mujoco", model="mode15_revo2")
    add(root, "compiler", angle="radian", eulerseq="XYZ", balanceinertia="true")
    add(
        root,
        "option",
        timestep=".002",
        integrator="implicitfast",
        cone="elliptic",
        impratio=10,
    )
    add(add(root, "visual"), "global", offwidth=640, offheight=480)
    assets = add(root, "asset")
    world = add(root, "worldbody")
    act = add(root, "actuator")
    eq = add(root, "equality")
    sensors = add(root, "sensor")
    nodes = {"torso_link": add(world, "body", name="torso_link")}
    for j in robot.findall("joint"):
        parent = nodes.get(j.find("parent").get("link"))
        if parent is None:
            continue
        name = j.get("name")
        link = j.find("child").get("link")
        origin = j.find("origin")
        body = nodes[link] = add(
            parent,
            "body",
            name=link,
            pos=origin.get("xyz", "0 0 0"),
            euler=origin.get("rpy", "0 0 0"),
            gravcomp=1,
        )
        if link == "d435_link":
            add(
                body,
                "camera",
                name="head",
                xyaxes="0 -1 0 0 0 1",
                fovy=np.degrees(2 * np.arctan(180 / 320)),
            )
        if "_tip" in name:
            tip = name.split("_tip")[0]
            # Keep the inertial contribution of the fingertip, without a proxy collider.
            add(
                body,
                "inertial",
                pos="0 0 0",
                mass=".00418879",
                diaginertia="1.67552e-7 1.67552e-7 1.67552e-7",
            )
            continue
        if j.get("type") == "revolute":
            lim = j.find("limit")
            bounds = lim.get("lower") + " " + lim.get("upper")
            arm = name in ARMS
            add(
                body,
                "joint",
                name=name,
                axis=j.find("axis").get("xyz"),
                range=bounds,
                armature=0.025 if arm else 0.0003,
                damping=2 if arm else 0.025,
            )
            mimic = j.find("mimic")
            if mimic is not None:
                add(
                    eq,
                    "joint",
                    joint1=name,
                    joint2=mimic.get("joint"),
                    polycoef="0 " + mimic.get("multiplier") + " 0 0 0",
                    solref=".005 1",
                )
        if "base2" in link:
            add(
                body,
                "geom",
                type="cylinder",
                size=".021 .012",
                euler="0 1.5708 0",
                contype=0,
                conaffinity=0,
            )
    for link, body in nodes.items():
        mesh = robot.find(f"link[@name='{link}']/visual/geometry/mesh")
        if mesh is None or "_tip" in link or "base2" in link:
            continue
        path = ROOT / "assets/walk" / mesh.get("filename")
        hand_part = not path.exists()
        if hand_part:
            path = (
                ROOT
                / "assets/office/deps/brain/revo2_system/meshes/hands/visual"
                / link.split("_")[0]
                / (
                    link.lower().replace(
                        "thumb_proximal_link", "thumb_proximal_visual_link"
                    )
                    + ".STL"
                )
            )
        add(assets, "mesh", name=link, file=path.as_posix())
        add(
            body,
            "geom",
            type="mesh",
            mesh=link,
            contype=0,
            conaffinity=0,
            rgba="0 0 0 0" if hand_part else ".72 .76 .8 1",
            density=750,
        )
    hand_visuals(nodes, assets)
    for n in ARMS + HANDS:
        arm = n in ARMS
        add(
            act,
            "position",
            name=n,
            joint=n,
            kp=1200 if arm else 9,
            kv=25 if arm else 0.105,
            inheritrange=1,
        )
    for t in TIPS:
        add(sensors, "touch", name=t, site=t)
    add(
        world,
        "camera",
        name="third_view",
        pos=".88 -.57 .42",
        xyaxes=".76 .65 0 -.28 .33 .9",
        fovy=43,
    )
    # Neutral studio background and broad fill for transparent PET and finger pads.
    add(
        assets,
        "texture",
        type="skybox",
        builtin="gradient",
        rgb1=".27 .36 .47",
        rgb2=".64 .72 .78",
        width=256,
        height=1536,
    )
    add(
        root.find("visual"),
        "headlight",
        ambient=".32 .32 .32",
        diffuse=".25 .25 .25",
        specular=".16 .16 .16",
    )
    add(
        world,
        "light",
        pos=".78 -.32 .96",
        dir="-.43 .32 -.96",
        diffuse=".46 .45 .43",
        specular=".9 .9 .9",
    )
    add(
        world,
        "light",
        pos=".2 .6 .7",
        dir=".15 -.6 -.7",
        diffuse=".21 .24 .28",
        specular=".65 .71 .85",
        castshadow="false",
    )
    add(
        world,
        "geom",
        type="box",
        pos=".52 0 -.13",
        size=".34 .6 .02",
        rgba=".62 .54 .46 1",
        contype=0,
        conaffinity=0,
    )
    folder = ROOT / "assets/maidong"
    if bottle_model == "openarm":
        folder = folder / "openarm"
    elif bottle_model != "photo":
        raise ValueError(bottle_model)
    obj = ET.parse(folder / "bottle.xml")
    for asset in obj.find("asset"):
        if asset.get("file"):
            asset.set("file", (folder / asset.get("file")).as_posix())
        assets.append(asset)
    bottle = obj.find("worldbody/body")
    bottle.set("pos", ".35 0 -.11")
    world.append(bottle)
    eq.extend(obj.find("equality"))
    if configure:
        configure(root)
    return mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


class Revo2:
    def __init__(self, bottle_model="photo"):
        self.bottle_model = bottle_model
        self.m = m = build(bottle_model, getattr(self, "configure", None))
        self.d = mj.MjData(m)
        self.fk = mj.MjData(m)
        self.idx = m.jnt_qposadr[m.actuator_trnid[:, 0]]
        self.limits = m.actuator_ctrlrange
        self.reset()

    def reset(self, x=0.35, y=0, damping=0.006, friction=1.3):
        m, d = self.m, self.d
        mj.mj_resetData(m, d)
        if m.body("bottle").jntnum[0]:
            d.joint("bottle_pose").qpos[:2] = [x, y]
        else:
            m.body("bottle").pos[:2] = [x, y]
        m.dof_damping[m.joint("turn").dofadr[0]] = damping
        m.geom("lid").friction[0] = friction
        self.record = None
        self.xy = [x, y]
        d.ctrl[:14] = [-0.4, 0.2, -0.3, 0.4, 0, 0, 0, -0.4, -0.2, 0.3, 0.4, -1, 0, 0]
        left, right = slice(0, 7), slice(7, 14)
        opened = OPENED
        d.ctrl[14:] = np.tile(opened, 2)
        d.ctrl[left] = self.ik("left", height=0.03)[0]
        d.ctrl[right] = self.ik("right", -0.25, 0.055)[0]
        d.qpos[self.idx] = d.ctrl
        for n in HANDS:
            if "proximal" in n:
                d.joint(n.replace("proximal", "distal")).qpos[0] = (
                    1.155 * d.joint(n).qpos[0]
                )
        mj.mj_forward(self.m, d)

    def ik(self, side, angle=0, height=0, seed=None):
        left = side == "left"
        sl = slice(0, 7) if left else slice(7, 14)
        target = np.array([*self.xy, (-0.025 if left else 0.081) + height])
        local = [0.162, -0.073, 0] if left else [0.146, 0.058, -0.002]
        if not left and (
            self.bottle_model == "openarm" or hasattr(self, "grip_center")
        ):
            local = [*getattr(self, "grip_center", (0.146, 0.068, 0.001))]
        R = Rotation.from_euler(
            "ZYX", [-0.45, 0.44, 0] if left else [0.45 + angle, 0.39, -1.34]
        ).as_matrix()
        wrist = target - R @ local
        ref = self.d.ctrl[sl] if seed is None else seed
        b = self.fk.body(side + "_wrist_yaw_link")

        def err(q):
            self.fk.qpos[self.idx[sl]] = q
            mj.mj_kinematics(self.m, self.fk)
            return np.r_[b.xpos - wrist, 0.12 * (b.xmat - R.ravel()), 0.001 * (q - ref)]

        sol = least_squares(err, ref, bounds=self.limits[sl].T, max_nfev=50)
        return sol.x, np.linalg.norm(sol.fun[:-7])

    @property
    def touch(self):
        return np.clip(self.d.sensordata / 15, 0, 1)

    @property
    def state(self):
        return np.r_[self.d.qpos[self.idx], self.touch]

    @property
    def success(self):
        return bool(
            self.d.joint("turn").qpos[0] >= TURN
            and self.d.joint("lift").qpos[0] >= LIFT
        )

    def tick(self, phase):
        if self.record:
            self.record(self, phase)
        mj.mj_step(self.m, self.d, nstep=500 // FPS)
        # Mechanical stop releases on measured rotation, including during policy replay.
        if self.d.joint("turn").qpos[0] >= TURN:
            self.d.eq_active[self.m.equality("locked").id] = False
        mj.mj_forward(self.m, self.d)

    def move(self, sl, goal, frames, phase):
        start = self.d.ctrl[sl].copy()
        for t in np.linspace(0, 1, frames + 1)[1:]:
            self.d.ctrl[sl] = start + (goal - start) * t
            self.tick(phase)

    def set_hand(self, side, opening, touch_threshold=None):
        i = SIDES.index(side)
        if not 0 <= opening <= 1 or (
            touch_threshold is not None and not 0 < touch_threshold <= 1
        ):
            raise ValueError("opening or touch_threshold out of range")
        sl = slice(14 + 6 * i, 20 + 6 * i)
        start = self.d.ctrl[sl].copy()
        goal = self.limits[sl, 1] * (1 - opening)
        stopped = False
        frames = max(
            20,
            int(
                np.ceil(
                    np.max(abs(goal - start)) * FPS / getattr(self, "finger_speed", 10)
                )
            ),
        )
        for t in np.linspace(0, 1, frames + 1)[1:]:
            if (
                touch_threshold is not None
                and self.touch[5 * i : 5 * i + 5].max() >= touch_threshold
            ):
                stopped = True
                break
            self.d.ctrl[sl] = start + t * (goal - start)
            self.tick("set_hand")
        return dict(stopped=stopped, touch=self.touch.tolist())

    def pinch(self, i):
        sl = slice(14 + 6 * i, 20 + 6 * i)
        goal = np.array(
            [1.5, 0.215, 0.48, 0.42, 0.35, 0.39]
            if i == 0
            else [1.5, 0.48, 0.84, 0.62, 0.66, 0.89]
        )
        start = self.d.ctrl[sl].copy()
        if i == 0 and self.bottle_model == "openarm":
            goal[1] += 0.045
        if i == 1 and self.bottle_model == "openarm":
            goal = np.array([1.5, 0.44, 0.85, 0.70, 0.72, 0.86])
        for t in np.linspace(0.1, 1, 10):
            self.d.ctrl[sl] = start + t * (goal - start)
            self.tick("brace" if i == 0 else "pinch")
            p = self.touch[i * 5 : i * 5 + 5]
            if p[0] > 0.15 and p[1:].max() > 0.15:
                return True
        return False

    def run_skill(self, name):
        if name != "unscrew_cap":
            raise ValueError(name)
        d = self.d
        left, right = slice(0, 7), slice(7, 14)
        opened = OPENED
        self.move(left, self.ik("left")[0], 8, "approach")
        if not self.pinch(0):
            return False
        base = self.ik("right", -0.25)[0]
        self.move(right, base, 10, "align")
        path = [base]
        for a in np.linspace(-0.25, 0.30, 7)[1:]:
            path.append(self.ik("right", a, seed=path[-1])[0])
        for cycle in range(4):
            if not self.pinch(1):
                return False
            for step, q in enumerate(path[1:], 1):
                self.move(right, q, 2, "turn")
                if d.joint("turn").qpos[0] >= TURN + 0.08:
                    angle = -0.25 + 0.55 * step / 6
                    self.move(right, self.ik("right", angle, 0.042)[0], 10, "lift")
                    self.tick("hold")
                    return self.success
            self.move(slice(20, 26), opened, 6, "release")
            self.move(right, base, 10, "rewind")
        return False
