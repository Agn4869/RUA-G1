"""MuJoCo digital twin used by the live workbench and Skydive."""
import json
import math
from pathlib import Path
from PyQt5.QtCore import Qt
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import QLabel, QSizePolicy
import idle_pose


_MJ_LEG = ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")
_MJ_ARM = ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw")
_MJ_NAMES = (
    tuple(f"{s}_{j}_joint" for s in ("left", "right") for j in _MJ_LEG)
    + ("waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint")
    + tuple(f"{s}_{j}_joint" for s in ("left", "right") for j in _MJ_ARM)
)


class TwinView(QLabel):
    """Lightweight MuJoCo 3D G1 digital twin with mouse orbit, pan, zoom and presets."""

    def __init__(self):
        super().__init__("正在加载 3D G1 模型…")
        self.setObjectName("image")
        self.setAlignment(Qt.AlignCenter)
        self.setMinimumSize(240, 220)
        self.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.m = self.d = self.r = self.cam = self.opt = None
        self.idx = []
        self.base_q = None
        self.simulator = None
        self.target_pose = None
        self.last_pose = None
        self.last_rpy = None
        self.idle=idle_pose.load()
        self.has_measurement=self.idle is not None
        if self.idle is None:self.idle=json.loads((Path(__file__).resolve().parents[1]/"assets/g1/pose.json").read_text())
        self.drag_btn = None
        self.drag_pos = None
        try:
            import mujoco as mj
            import xml.etree.ElementTree as ET

            src = Path(__file__).resolve().parents[1] / "assets/g1/g1_29dof.xml"
            root = ET.parse(src).getroot()
            root.find("compiler").set("meshdir", str(src.parent)+"/")
            world=root.find("worldbody")
            for g in world.iter("geom"):
                if "puppet" in g.get("name","") or g.get("name","").endswith("_shell"):
                    g.set("group","3")
                if "rubber_hand_visual" in g.get("name",""):
                    g.set("rgba",".11 .15 .18 1")
            display=ET.parse(Path(__file__).resolve().parents[1]/"assets/g1/head_visual.xml")
            root.find("asset").extend(display.findall("mesh"))
            head=world.find(".//body[@name='head_link']")
            head.remove(head.find("geom[@name='head_link']"))
            for surface in display.findall("geom"):
                surface.attrib.update(group="1",contype="0",conaffinity="0",mass="0")
                head.append(surface)
            asset=root.find("asset")
            ET.SubElement(asset,"texture",type="skybox",builtin="flat",rgb1=".06 .11 .18",width="128",height="768")
            ET.SubElement(asset,"texture",name="navy",type="2d",builtin="flat",mark="edge",rgb1=".065 .12 .185",markrgb=".17 .27 .37",width="128",height="128")
            ET.SubElement(asset,"material",name="grid",texture="navy",texuniform="true",texrepeat="2 2")
            ET.SubElement(world,"geom",type="plane",size="5 5 .05",material="grid",contype="0",conaffinity="0")
            ET.SubElement(world,"light",pos="1 -1 3",dir="-.3 .3 -1")
            ET.SubElement(root,"visual").append(ET.Element("global",offwidth="960",offheight="720"))
            self.m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
            self.d = mj.MjData(self.m)
            self.ghost = mj.MjData(self.m)
            mj.mj_resetData(self.m, self.d)
            self.d.qpos[2]=.79
            mj.mj_forward(self.m, self.d)
            self.base_q = self.d.qpos.copy()
            self.idx = [int(self.m.joint(n).qposadr[0]) for n in _MJ_NAMES]
            self.base_q[self.idx]=self.idle
            self.d.qpos[:]=self.base_q
            self.r = mj.Renderer(self.m, 720, 960)
            self.cam = mj.MjvCamera()
            self.opt = mj.MjvOption()
            self.opt.geomgroup[:] = [1, 1, 1, 0, 0, 1]
            self.preset(0)
        except Exception as exc:
            self.m = None
            self.setText(f"3D 视图不可用：{exc}")

    def preset(self, mode):
        if self.simulator is not None:
            return self.simulator.preset(mode)
        if self.m is None:
            return
        center = self.d.body("pelvis").xpos.copy()
        presets = [
            (center + [0.0, 0.0, -0.10], 1.96, 157.0, -16.0),
            (center + [0.05, 0.20, 0.22], 1.35, 58.0, -12.0),
            (center + [0.05, -0.20, 0.22], 1.35, 122.0, -12.0),
        ]
        lookat, dist, az, el = presets[mode]
        self.cam.lookat[:] = lookat
        self.cam.distance = dist
        self.cam.azimuth = az
        self.cam.elevation = el
        self.render_pose(self.last_pose, force=True)

    def render_pose(self, q29=None, rpy=None, force=False, target=None):
        if self.simulator is not None:
            return
        if force:
            rpy=self.last_rpy
        else:
            new_target=tuple(round(float(x),4) for x in target) if target is not None else None
            force=self.target_pose!=new_target
            self.target_pose=new_target
        if self.m is None:
            return
        rp = tuple(round(float(x), 4) for x in rpy[:2]) if rpy and len(rpy) >= 2 else (0.0, 0.0)
        if q29 is not None:
            pose = tuple(round(float(x), 4) for x in q29)
            if not force and pose == self.last_pose and rp == self.last_rpy:
                return
            self.last_pose = pose
            self.last_rpy = rp
            self.d.qpos[:] = self.base_q
            cr, sr = math.cos(rp[0] / 2), math.sin(rp[0] / 2)
            cp, sp = math.cos(rp[1] / 2), math.sin(rp[1] / 2)
            self.d.qpos[3:7] = [cr * cp, sr * cp, cr * sp, -sr * sp]
            for adr, val in zip(self.idx, pose):
                self.d.qpos[adr] = val
        elif not force and self.last_pose is None:
            self.last_pose = tuple(float(self.d.qpos[a]) for a in self.idx)
            self.last_rpy = rp
        import mujoco as mj

        mj.mj_forward(self.m, self.d)
        self.r.update_scene(self.d, camera=self.cam, scene_option=self.opt)
        self.r.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = False
        if self.target_pose is not None:
            from g1_visual import overlay_target
            self.ghost.qpos[:]=self.d.qpos
            self.ghost.qpos[self.idx]=self.target_pose
            overlay_target(self.r,self.m,self.ghost,self.opt)
        self.display(self.r.render())

    def display(self,img):
        pic = QImage(img.data, img.shape[1], img.shape[0], img.strides[0], QImage.Format_RGB888)
        from PyQt5.QtGui import QPainter,QPainterPath
        from PyQt5.QtCore import QRectF
        if self.width()<2 or self.height()<2:return
        out=QPixmap(self.size())
        out.fill(Qt.transparent)
        painter=QPainter(out)
        painter.setRenderHints(QPainter.Antialiasing|QPainter.SmoothPixmapTransform)
        clip=QPainterPath()
        clip.addRoundedRect(QRectF(out.rect()),13,13)
        painter.setClipPath(clip)
        frame=QPixmap.fromImage(pic).scaled(self.size(),Qt.KeepAspectRatio,Qt.SmoothTransformation)
        dx=(self.width()-frame.width())//2
        dy=(self.height()-frame.height())//2
        if dx>0:
            painter.drawPixmap(0,0,dx,self.height(),frame,0,0,1,frame.height())
            painter.drawPixmap(dx+frame.width(),0,dx+1,self.height(),frame,frame.width()-1,0,1,frame.height())
        painter.drawPixmap(dx,dy,frame)
        painter.end()
        self.setPixmap(out)

    def mousePressEvent(self, e):
        if self.simulator is not None:
            self.simulator.anchor=e.pos()
            return
        self.drag_btn = e.button()
        self.drag_pos = e.pos()

    def mouseMoveEvent(self, e):
        if self.simulator is not None:
            return self.simulator.rotate(e)
        if self.m is None or self.drag_pos is None:
            return
        dx = e.x() - self.drag_pos.x()
        dy = e.y() - self.drag_pos.y()
        self.drag_pos = e.pos()
        if self.drag_btn == Qt.LeftButton:
            self.cam.azimuth -= dx * 0.45
            self.cam.elevation = max(-89.0, min(89.0, self.cam.elevation - dy * 0.45))
        elif self.drag_btn == Qt.RightButton:
            az = math.radians(self.cam.azimuth)
            scale = self.cam.distance * 0.0015
            self.cam.lookat[0] -= (math.sin(az) * dx) * scale
            self.cam.lookat[1] += (math.cos(az) * dx) * scale
            self.cam.lookat[2] += dy * scale
        self.render_pose(self.last_pose, force=True)

    def wheelEvent(self, e):
        if self.simulator is not None:
            return self.simulator.zoom(e)
        if self.m is None:
            return
        factor = 0.9 if e.angleDelta().y() > 0 else 1.1
        self.cam.distance = max(0.5, min(6.0, self.cam.distance * factor))
        self.render_pose(self.last_pose, force=True)

    def resizeEvent(self, e):
        super().resizeEvent(e)
        if self.m is not None:
            self.render_pose(self.last_pose, force=True)
