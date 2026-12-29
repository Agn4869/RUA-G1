"""Shared G1 posture, camera and point-cloud controls for both workbench modes."""
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (QButtonGroup, QComboBox, QFrame, QHBoxLayout, QLabel,
                             QPushButton, QSizePolicy, QTabWidget, QVBoxLayout, QWidget)
import lab_lidar
import numpy as np


def depth_colors(a):
    b = np.clip(np.nan_to_num(1 - a / 4), 0, 1)
    out = np.stack((255 * b**3, 225 * b, 255 * np.sqrt(b)), axis=2).astype(np.uint8)
    out[(a <= 0) | ~np.isfinite(a)] = 0
    return out


def card(parent, title, stretch=0):
    box = QFrame()
    box.setObjectName("card")
    col = QVBoxLayout(box)
    col.setContentsMargins(13, 10, 13, 10)
    col.setSpacing(5)
    t = QLabel(title)
    t.setObjectName("section")
    col.addWidget(t)
    parent.addWidget(box, stretch)
    return col


def button(label, fn, kind=""):
    b = QPushButton(label)
    b.setObjectName(kind)
    b.clicked.connect(fn)
    b.setCursor(Qt.PointingHandCursor)
    return b


def build_visual(self, left, twin, preset, update_pose, clear_frame, *, simulated=False):
    """Bind identical viewer widgets to the owning panel's sensor callbacks."""
    visual = card(left, "G1 数字孪生", 1)
    self.visual_card=visual.parentWidget()
    line=QHBoxLayout()
    self.visual_title=visual.takeAt(0).widget()
    line.addWidget(self.visual_title)
    line.addStretch()
    self.visual_tabs = QTabWidget()
    self.visual_tabs.tabBar().hide()
    self.visual_tabs.setStyleSheet("QTabWidget::pane{border:0;background:white;}")
    def segmented(row):
        f=QFrame()
        f.setObjectName("segments")
        lay=QHBoxLayout(f)
        lay.setContentsMargins(3,3,3,3)
        lay.setSpacing(1)
        row.addWidget(f)
        return lay
    self.views=[]
    group=segmented(line)
    for i,name in enumerate(("姿态","相机与雷达")):
        tab=button(name,lambda _,i=i:self.visual_tabs.setCurrentIndex(i),"segment")
        tab.setCheckable(True)
        tab.setChecked(i==0)
        group.addWidget(tab)
        self.views.append(tab)
    self.view_group=QButtonGroup(self)
    for tab in self.views:
        self.view_group.addButton(tab)
    self.visual_tabs.currentChanged.connect(lambda i:[v.setChecked(k==i) for k,v in enumerate(self.views)])
    visual.addLayout(line)
    twin_page = QWidget()
    twin_col = QVBoxLayout(twin_page)
    twin_col.setContentsMargins(0,4,0,0)
    twin_col.setSpacing(8)
    self.twin_mode = QComboBox()
    self.twin_mode.addItems(["当前姿态", "手部碰撞体"] if simulated else ["当前姿态", "预演叠加"])
    self.twin_mode.currentIndexChanged.connect(lambda *_: update_pose())
    line.insertWidget(1, self.twin_mode)
    self.twin_mode.setMinimumWidth(108)
    self.angles=QButtonGroup(self)
    group=segmented(line)
    for idx,lbl in enumerate(("全身","左臂","右臂","左手","右手")):
        b=button(lbl,lambda _,i=idx:preset(i),"segment")
        b.setCheckable(True)
        b.setChecked(idx==0)
        self.angles.addButton(b,idx)
        group.addWidget(b)
    angles_frame = group.parentWidget()
    self.visual_tabs.currentChanged.connect(lambda i: self.twin_mode.setVisible(i == 0))
    self.visual_tabs.currentChanged.connect(lambda i: angles_frame.setVisible(i == 0))
    self.twin=twin
    twin_col.addWidget(self.twin,1)
    self.twin_hint=QLabel()
    self.twin_hint.setStyleSheet("font-size:12px;color:#6b6b73;padding:2px")
    self.twin_hint.setToolTip("左键旋转，右键平移，滚轮缩放。未连接时仅供参考。")
    self.twin_hint.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Preferred)
    self.preview_row = QHBoxLayout()
    self.preview_row.addWidget(self.twin_hint,1)
    twin_col.addLayout(self.preview_row)

    cam_page = QWidget()
    cam_col = QVBoxLayout(cam_page)
    cam_col.setContentsMargins(0, 6, 0, 0)
    cam_col.setSpacing(6)
    self.view = QComboBox()
    self.view.addItems(["彩色画面", "深度图   ·   0–4 m", "激光雷达   ·   仿真" if simulated else "激光雷达   ·   MID-360"])
    self.view.currentIndexChanged.connect(clear_frame)
    bar = QHBoxLayout()
    bar.addWidget(self.view, 1)
    self.radius = QComboBox()
    self.radius.addItems([f"半径 {r} m" for r in lab_lidar.RADII])
    self.radius.setCurrentIndex(1)
    self.radius.hide()
    bar.addWidget(self.radius)
    cam_col.addLayout(bar)
    self.caminfo = QLabel("画面未连接")
    self.photo = lab_lidar.CloudView(self.radius, self.caminfo, simulated=simulated)
    cam_col.addWidget(self.photo.tools)
    self.photo.setObjectName("image")
    self.photo.setAlignment(Qt.AlignCenter)
    self.photo.setMinimumSize(200, 125)
    self.photo.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
    cam_col.addWidget(self.photo, 1)
    self.caminfo.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Preferred)
    cam_col.addWidget(self.caminfo)

    self.visual_tabs.addTab(twin_page, "3D 实时姿态")
    self.visual_tabs.addTab(cam_page, "相机 / 雷达")
    visual.addWidget(self.visual_tabs, 1)
    self.pip = QLabel(twin)
    self.pip.setFixedSize(185, 112)
    self.pip.setStyleSheet(
        "background:#12263b;color:white;border:1px solid #6f93b0;border-radius:6px;font-size:12px"
    )
    self.pip.setAlignment(Qt.AlignCenter)
    self.pip.mousePressEvent = lambda e: self.visual_tabs.setCurrentIndex(1)
    self.pip.hide()
    def position_preview():
        self.pip.move(12, max(0, twin.height()-126))
    from PyQt5.QtCore import QEvent, QObject
    class LayoutWatcher(QObject):
        def eventFilter(self, obj, event):
            if event.type() == QEvent.Resize:
                position_preview()
            return False
    self.preview_layout = LayoutWatcher(twin)
    twin.installEventFilter(self.preview_layout)


GHOST_RGBA=(.06,.62,1.,.34)


def tint_robot(scene,model):
    # Change only the display scene. Camera RGB, physics and props stay untouched.
    import mujoco as mj
    root=model.body("pelvis").id
    for geom in scene.geoms[:scene.ngeom]:
        if geom.objtype!=mj.mjtObj.mjOBJ_GEOM or geom.objid<0:
            continue
        body=model.geom_bodyid[geom.objid]
        while body and body!=root:
            body=model.body_parentid[body]
        if body==root and model.geom_group[geom.objid]!=4:
            geom.rgba[:]=GHOST_RGBA
            geom.transparent=1


def overlay_target(renderer,m,ghost,options,color=GHOST_RGBA):
    # Append only changed surfaces, keeping the solid measured body in the same depth buffer.
    import mujoco as mj
    scene=renderer.scene
    n=scene.ngeom
    measured={g.objid:g for g in scene.geoms[:n] if g.objtype==mj.mjtObj.mjOBJ_GEOM}
    mj.mj_forward(m,ghost)
    mj.mjv_addGeoms(m,ghost,options,mj.MjvPerturb(),mj.mjtCatBit.mjCAT_DYNAMIC,scene)
    for g in scene.geoms[n:scene.ngeom]:
        g.transparent=1
        old=measured.get(g.objid)
        if (g.objtype!=mj.mjtObj.mjOBJ_GEOM or old is None or
                (np.allclose(old.pos,g.pos,atol=1e-5) and np.allclose(old.mat,g.mat,atol=1e-5))):
            g.rgba[3]=0
        else:
            g.rgba[:]=color
