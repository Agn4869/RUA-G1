"""G1 MID-360 viewer. Pure client-side, no hardware or control dependencies."""
import base64
import math
import numpy as np
from PyQt5.QtCore import Qt, QPointF, QRectF
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPolygonF
from PyQt5.QtWidgets import (QLabel, QWidget, QComboBox, QCheckBox, QPushButton,
                             QDoubleSpinBox, QHBoxLayout)

RADII = (1, 2, 3, 5, 10, 20, 50)
# Static hanging pose, plane fit in raw livox_frame, metres.
FLOOR_NORMAL = np.array([.016, .004, 1.])
FLOOR_NORMAL /= np.linalg.norm(FLOOR_NORMAL)
FLOOR_OFFSET = 1.260


def aligned(raw, yaw=0):
    # Flip about X, then level by measured gravity (shortest rotation).
    down = FLOOR_NORMAL * [1, -1, -1]
    v = np.cross(down, [0, 0, -1])
    i,j,k = v
    skew = np.array([[0,-k,j],[k,0,-i],[-j,i,0]])
    level = np.eye(3) + skew + skew @ skew / (1 - down[2])
    a = math.radians(yaw)
    c,s = math.cos(a), math.sin(a)
    trim = np.array([[c,-s,0],[s,c,0],[0,0,1]])
    return (raw * [1,-1,-1]) @ (trim @ level).T


def select(raw, radius, yaw, filtered, original):
    xyz = raw if original else aligned(raw, yaw)
    keep = np.hypot(xyz[:,0], xyz[:,1]) <= radius
    if filtered and not original:
        keep &= (xyz[:,2] > -FLOOR_OFFSET + .075) & (xyz[:,2] < .75)
    return xyz[keep]


class CloudView(QLabel):
    def __init__(self, radius, info, *, simulated=False):
        super().__init__("连接后显示相机画面")
        self.simulated = simulated
        self.radius, self.info = radius, info
        self.raw = self.pick = self.drag = None
        self.points = np.empty((0,3))
        self.screen = np.empty((0,2))
        self.tools = QWidget()
        row = QHBoxLayout(self.tools)
        row.setContentsMargins(0,0,0,0)
        row.setSpacing(5)
        self.mode = QComboBox()
        self.mode.addItems(["3D 点云", "俯视图", "原始俯视"])
        self.clip = QCheckBox("滤地面 / 高处")
        self.clip.setChecked(True)
        self.clip.setToolTip("吊装静态参考。隐藏离地约 7.5 cm 以下和高于雷达 75 cm 的点。")
        self.trim = QDoubleSpinBox()
        self.trim.setRange(-180,180)
        self.trim.setDecimals(1)
        self.trim.setPrefix("偏航 ")
        self.trim.setSuffix("°")
        self.trim.setToolTip("只影响本次显示。正值向左旋转点云，0° 为倒装修正后的默认方向。")
        reset = QPushButton("回正")
        reset.clicked.connect(self.reset)
        for w in (self.mode, self.clip, self.trim, reset):
            row.addWidget(w)
        if simulated:
            self.mode.removeItem(2)
            self.clip.setToolTip("隐藏仿真地面和高处点")
            self.trim.setToolTip("仅旋转显示，正值向左")
        self.tools.hide()
        self.mode.currentIndexChanged.connect(self.reset)
        self.clip.toggled.connect(self.refresh)
        self.trim.valueChanged.connect(self.refresh)
        radius.currentIndexChanged.connect(self.refresh)
        self.reset()

    def reset(self, *_):
        self.az, self.el = 0., 40. if self.mode.currentIndex()==0 else 90.
        self.drag = None
        self.refresh()

    def clear_cloud(self):
        self.raw = self.pick = self.drag = None
        self.screen = np.empty((0,2))
        self.points = np.empty((0,3))
        self.update()

    def receive(self, data):
        if data.get("frame_id") != "livox_frame":
            raise ValueError("雷达坐标系不匹配")
        raw = np.frombuffer(base64.b64decode(data["xyz_f32le"], validate=True), "<f4")
        raw = raw.reshape(data["point_count"], 3)
        self.raw = raw[np.isfinite(raw).all(axis=1)]
        self.refresh(keep_pick=True)

    def refresh(self, *_, keep_pick=False):
        original = self.mode.currentIndex()==2
        self.trim.setEnabled(not original)
        self.clip.setEnabled(not original)
        if not keep_pick:
            self.pick = None
        if self.raw is None:
            return
        self.r = RADII[self.radius.currentIndex()]
        if self.simulated:
            angle = math.radians(self.trim.value())
            c, s = math.cos(angle), math.sin(angle)
            keep = np.hypot(self.raw[:, 0], self.raw[:, 1]) <= self.r
            if self.clip.isChecked():
                keep &= (self.raw[:, 2] > -self.mount_height + .075) & (self.raw[:, 2] < .75)
            self.points = self.raw[keep] @ np.array([[c,s,0],[-s,c,0],[0,0,1]])
        else:
            self.points = select(self.raw,self.r,self.trim.value(),self.clip.isChecked(),original)
        self.screen = np.empty((0,2))
        source = "仿真雷达" if self.simulated else "MID-360"
        self.info.setText(f"{source}   ·   {len(self.points):,} / {len(self.raw):,} 点   ·   "
                          + ("原始坐标，+Z 向下" if original else "拖动旋转  滚轮缩放  点击测距" if self.mode.currentIndex()==0 else "上前下后  左左侧  右右侧  点击测距"))
        self.update()

    def wheelEvent(self, e):
        if self.raw is None:
            return super().wheelEvent(e)
        step = -1 if e.angleDelta().y()>0 else 1
        self.radius.setCurrentIndex(max(0,min(len(RADII)-1,self.radius.currentIndex()+step)))
        e.accept()

    def mousePressEvent(self,e):
        if self.raw is not None and e.button()==Qt.LeftButton:
            self.drag = e.pos(), self.az, self.el

    def mouseMoveEvent(self,e):
        if self.drag and self.mode.currentIndex()==0:
            pos,az,el = self.drag
            delta = e.pos()-pos
            self.az = az + delta.x()*.45
            self.el = max(-80,min(90,el + delta.y()*.4))
            self.update()

    def mouseReleaseEvent(self,e):
        if self.drag and (e.pos()-self.drag[0]).manhattanLength()<5:
            self.pick = None
            if len(self.screen):
                dist = np.linalg.norm(self.screen-[e.x(),e.y()],axis=1)
                if dist.min()<10:
                    self.pick = self.points[dist.argmin()].copy()
            self.update()
        self.drag = None

    def paintEvent(self,event):
        if self.raw is None:
            return super().paintEvent(event)
        w,h = self.width(),self.height()
        original = self.mode.currentIndex()==2
        a,b = np.deg2rad([self.az,self.el])
        right = np.array([np.sin(a),-np.cos(a),0])
        forward = np.array([np.cos(a),np.sin(a),0])
        up = np.sin(b)*forward + np.array([0,0,np.cos(b)])
        depth = np.cross(right, up)
        scale = max(1,min(w*.43,(h-60)/2))/self.r
        center = np.array([w/2,h*.46 if self.mode.currentIndex()==0 else h*.5])
        mat = np.column_stack([right,-up])*scale
        def project(xyz):
            return QPointF(*(np.asarray(xyz)@mat+center))
        p = QPainter(self)
        p.fillRect(self.rect(), QColor("#0b1c2e"))
        p.setRenderHint(QPainter.Antialiasing)
        font=p.font()
        font.setPixelSize(12)
        p.setFont(font)
        ang=np.linspace(0,2*np.pi,101)
        ring=np.stack([np.cos(ang),np.sin(ang),np.zeros_like(ang)],axis=1)
        for frac in (.25,.5,.75,1):
            rr=self.r*frac
            p.setPen(QColor("#2b4962"))
            p.drawPolyline(QPolygonF([QPointF(*q) for q in ring@mat*rr+center]))
            p.setPen(QColor("#97b2ca"))
            p.drawText(QPointF(center[0]+rr*scale-12,center[1]-5),f"{rr:g}")
        p.setPen(QColor("#36556d"))
        for v in np.eye(3)[:2]*self.r:
            p.drawLine(project(-v),project(v))
        pts = self.points
        self.screen = pts@mat + center
        # Orthographic projection with back-to-front compositing.
        order = np.argsort(pts@depth)
        uv=self.screen[order].round().astype(int)
        inside=(uv[:,0]>=2)&(uv[:,1]>=2)&(uv[:,0]<w-2)&(uv[:,1]<h-2)
        u,v=uv[inside].T
        z=pts[order[inside],2]
        t=np.clip((z+1.3)/2,0,1)
        rgb=np.stack([np.interp(t,[0,.5,1],c) for c in [(54,39,255),(126,232,187),(253,204,60)]],axis=1)
        buf=np.zeros((h,w,4),np.uint8)
        for dx,dy in [(0,-1),(-1,0),(1,0),(0,1),(0,0)]:
            buf[v+dy,u+dx,:3]=rgb
            buf[v+dy,u+dx,3]=255
        p.drawImage(0,0,QImage(buf.data,w,h,4*w,QImage.Format_RGBA8888))
        p.setPen(QPen(QColor("#f9fafb"),2))
        origin=QPointF(*center)
        p.drawEllipse(origin,4,4)
        # Heading projected in the same basis as the cloud.
        tip=project([self.r*.36,0,0])
        p.setPen(QPen(QColor("#ffab51"),2))
        p.drawLine(origin,tip)
        p.setBrush(QColor("#ffab51"))
        p.drawPolygon(QPolygonF([tip,project([self.r*.27,self.r*.04,0]),project([self.r*.27,-self.r*.04,0])]))
        p.drawText(tip+QPointF(6,-4),"+X" if original else "前")
        if self.mode.currentIndex()!=0:
            p.setPen(QColor("#d1e8ff"))
            p.drawText(6,h//2,"+Y" if original else "左")
            p.drawText(w-25,h//2,"−Y" if original else "右")
        p.setPen(QColor("#c5dcf2"))
        p.drawText(10,19,f"半径 {self.r} m   ·   圈距 {self.r/4:g} m")
        p.drawText(QRectF(0,3,w-10,22),Qt.AlignRight|Qt.AlignVCenter,
                   "livox_frame" if original else "机身朝向参考")
        if self.pick is not None:
            q=project(self.pick)
            p.setBrush(Qt.NoBrush)
            p.setPen(QPen(QColor("#ffffff"),2))
            p.drawEllipse(q,6,6)
            x,y,z=self.pick
            label=f"选点快照  距雷达 {np.linalg.norm(self.pick):.2f} m   X {x:+.2f}   Y {y:+.2f}   Z {z:+.2f}"
        else:
            label="原始轴   +Y 向右侧   +Z 向下" if original else "蓝 → 青 → 黄    相对雷达高度 −1.3 至 +0.7 m"
        p.fillRect(0,h-25,w,25,QColor("#0b1c2e"))
        p.setPen(QColor("#dcf0ff"))
        p.drawText(QRectF(0,h-25,w,25),Qt.AlignCenter,label)
        p.end()
