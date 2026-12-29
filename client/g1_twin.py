"""MuJoCo digital twin used by the live workbench and Skydive."""
import json
import math
from pathlib import Path
from PyQt5.QtCore import Qt,QTimer
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import QLabel, QSizePolicy
import idle_pose
import revo_visual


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
        self.redraw_timer=QTimer(self)
        self.redraw_timer.setSingleShot(True)
        self.redraw_timer.timeout.connect(self.redraw_scene)
        self.hand_values={}
        self.revo=True
        self.hand_dirty=False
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
            # Retain the kinematic tree. Only render the G1 visual meshes.
            walk=src.parents[1]/"walk"
            visual_model=ET.parse(walk/"29dof/g1_29dof_rev_1_0.xml")
            asset=root.find("asset")
            for g in world.iter("geom"):
                g.set("group","3")
            meshes={m.get("name"):m for m in visual_model.findall("asset/mesh")}
            for body in visual_model.iter("body"):
                dest=world.find(".//body[@name='%s']"%body.get("name"))
                for g in body.findall("geom[@group='1']"):
                    name=g.get("mesh")
                    if not name:continue
                    mesh=meshes[name]
                    mesh.set("file",str((walk/"meshes"/mesh.get("file")).resolve()))
                    mesh.set("name","surface_"+name)
                    asset.append(mesh)
                    g.set("mesh","surface_"+name)
                    g.set("name","surface_"+name)
                    if "rubber_hand" in name:g.set("group","2");g.set("rgba",".23 .29 .36 1")
                    if name=="head_link":
                        g.set("rgba",".19 .225 .265 1")
                        ET.SubElement(asset,"material",name="graphite",specular=".72",shininess=".38")
                        g.set("material","graphite")
                    dest.append(g)
            asset=root.find("asset")
            # Official head_link.STL has an open front. Use only the recessed
            # faceplate from the existing appearance asset, not the proxy skull.
            face=ET.parse(src.parent/"head_visual.xml")
            head=world.find(".//body[@name='head_link']")
            plate=face.find("mesh[@name='visor']")
            asset.append(plate)
            ET.SubElement(asset,"material",name="face_glass",rgba=".058 .09 .13 1",specular=".85",shininess=".55")
            ET.SubElement(head,"geom",name="visor_glass",type="mesh",mesh="visor",material="face_glass",pos="-.004 0 -.004",group="1",contype="0",conaffinity="0",mass="0")
            ET.SubElement(asset,"texture",type="skybox",builtin="flat",rgb1=".37 .465 .565",width="128",height="768")
            ET.SubElement(asset,"texture",name="navy",type="2d",builtin="flat",mark="edge",rgb1=".30 .38 .47",markrgb=".39 .48 .57",width="128",height="128")
            ET.SubElement(asset,"material",name="grid",texture="navy",texuniform="true",texrepeat="2 2")
            ET.SubElement(world,"geom",group="1",type="plane",size="8 8 .05",material="grid",contype="0",conaffinity="0")
            ET.SubElement(world,"light",type="directional",dir="-.5 .45 -1",
                          diffuse=".40 .38 .35",specular=".15 .15 .15",castshadow="false")
            ET.SubElement(world,"light",type="directional",dir=".6 -.7 -.3",
                          diffuse=".32 .38 .46",specular=".13 .15 .2",castshadow="false")
            vis=ET.SubElement(root,"visual")
            ET.SubElement(vis,"global",offwidth="960",offheight="720")
            ET.SubElement(vis,"rgba",fog=".37 .465 .565 1")
            ET.SubElement(vis,"map",fogstart="1.3",fogend="4")
            ET.SubElement(vis,"headlight",ambient=".55 .57 .61",diffuse=".42 .42 .43",specular=".18 .18 .18")
            revo_visual.attach(root)
            self.m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
            self.hand_map=revo_visual.mapping(self.m)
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
            self.opt.geomgroup[:] = [0, 1, 0, 0, 0, 1]
            self.preset(0)
        except Exception as exc:
            self.m = None
            self.setText(f"3D 视图不可用：{exc}")

    def use_scene(self):
        return self.simulator is not None and not self.simulator.editor.active

    def set_hands(self,values):
        data={k:tuple(int(round(x)) for x in v) for k,v in values.items() if len(v)==6}
        if data!=self.hand_values:
            self.hand_values=data
            self.hand_dirty=True

    def set_model(self,revo):
        self.revo=revo
        if self.m is None:return
        self.opt.geomgroup[2]=int(not revo)
        self.opt.geomgroup[5]=int(revo)
        self.hand_dirty=True
        if self.simulator:
            self.simulator.editor.sync_model()
            self.simulator.draw()
        else:
            self.render_pose(self.last_pose,force=True)

    def focus_hand(self,side):
        if self.m is None:return
        self.cam.lookat[:]=self.d.body(side+'_middle_proximal_link').xpos
        self.cam.distance=.39
        self.cam.azimuth=-108 if side=='left' else 108
        self.cam.elevation=-12
        self.render_pose(self.last_pose,force=True)

    def preset(self, mode):
        if self.use_scene():
            return self.simulator.preset(mode)
        if self.m is None:
            return
        if mode>=3:return self.focus_hand("left" if mode==3 else "right")
        center = self.d.body("pelvis").xpos.copy()
        presets = [
            (center + [0.0, 0.0, -0.10], 2.04, 157.0, -12.0),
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
        if self.use_scene():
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
            if not force and not self.hand_dirty and pose == self.last_pose and rp == self.last_rpy:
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

        revo_visual.apply(self.d,self.hand_map,self.hand_values)
        self.hand_dirty=False
        mj.mj_forward(self.m, self.d)
        self.r.update_scene(self.d, camera=self.cam, scene_option=self.opt)
        self.r.scene.flags[mj.mjtRndFlag.mjRND_SHADOW] = False
        self.r.scene.flags[mj.mjtRndFlag.mjRND_FOG] = False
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
        if dy>0:
            painter.drawPixmap(0,0,self.width(),dy,frame,0,0,frame.width(),1)
            painter.drawPixmap(0,dy+frame.height(),self.width(),dy+1,frame,0,frame.height()-1,frame.width(),1)
        painter.drawPixmap(dx,dy,frame)
        painter.end()
        self.setPixmap(out)

    def mousePressEvent(self, e):
        if self.use_scene():
            self.simulator.anchor=e.pos()
            return
        self.drag_btn = e.button()
        self.drag_pos = e.pos()

    def mouseMoveEvent(self, e):
        if self.use_scene():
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
        if self.use_scene():
            return self.simulator.zoom(e)
        if self.m is None:
            return
        factor = 0.9 if e.angleDelta().y() > 0 else 1.1
        self.cam.distance = max(0.5, min(6.0, self.cam.distance * factor))
        self.render_pose(self.last_pose, force=True)

    def redraw_scene(self):
        if self.use_scene() and self.isVisible() and self.simulator.renderer:
            self.simulator.render_pose(self.simulator.agent)

    def resizeEvent(self, e):
        super().resizeEvent(e)
        if self.use_scene():
            self.redraw_timer.start(25)
        elif self.m is not None:
            self.render_pose(self.last_pose, force=True)
