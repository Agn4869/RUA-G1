"""Map viewer. No motion API, DDS participant, driver or connection startup."""
from pathlib import Path
import base64
from collections import deque
import math
import threading
import time

import numpy as np
from PyQt5.QtCore import Qt, QPointF, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPolygonF, QFont
from PyQt5.QtWidgets import (QWidget, QHBoxLayout, QVBoxLayout, QLabel, QPushButton,
    QCheckBox, QComboBox, QSlider, QFrame, QFileDialog, QMessageBox, QSizePolicy)

from client.map_fusion import Preview
from client.map_data import default_root, heading, load, snapshot, Recording, read_pcd, poses


class Scene(QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumSize(320, 220)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)
        self.setCursor(Qt.OpenHandCursor)
        self.cloud = self.record = self.cache = self.drag = None
        self.camera=False
        self.leveled=False
        self.fusion=self.cut_top=self.overlay=False
        self.density=0
        self.frame_index=0
        self.rgb=None
        self.mapping_now = False
        self.elapsed = 0.
        self.layers = [True]*3
        self.reset()

    def reset(self, top=False, full=False):
        self.az, self.el = (0., 90.) if top else (-24., 50.)
        self.offset = np.zeros(2)
        self.center = np.zeros(3)
        self.span = 16.
        if self.record and len(self.record.mapping):
            a = self.cloud if full else self.record.mapping[:, 1:4]
            self.center = (a.min(0)+a.max(0))/2
            self.span = max(4. if full else 8., float(np.linalg.norm(np.ptp(a, axis=0)))*(1.12 if full else 1.65))
        if self.camera:
            self.center=np.array([0.,2.,0.])
            self.span=3.
            if self.cloud is not None and len(self.cloud):
                a,b=np.percentile(self.cloud,[1,99],axis=0)
                self.center=(a+b)/2
                self.span=max(.45,float(np.max(b-a))*1.1)
            if self.fusion and not full:
                self.center=np.array([1.,0.,-.4])
                self.span=4.2
            self.az=90. if self.fusion else 0.
            self.el=90. if top else (36. if self.leveled else 6.)
        self.zoom = 1.
        self.invalidate()

    def invalidate(self):
        self.cache = None
        self.update()

    def resizeEvent(self, event):
        self.invalidate()

    def mousePressEvent(self, e):
        self.drag = e.pos()
        self.setCursor(Qt.ClosedHandCursor)

    def mouseReleaseEvent(self, e):
        self.drag = None
        self.setCursor(Qt.OpenHandCursor)

    def mouseMoveEvent(self, e):
        if self.drag is None:
            return
        d = e.pos()-self.drag
        self.drag = e.pos()
        if e.buttons() & Qt.LeftButton:
            self.az += d.x()*.45
            self.el = max(3., min(90., self.el+d.y()*.4))
        else:
            self.offset += [d.x(), d.y()]
        self.invalidate()

    def wheelEvent(self, e):
        self.magnify(1.16 if e.angleDelta().y()>0 else 1/1.16)
        e.accept()

    def magnify(self, factor):
        self.zoom = max(.08, min(25., self.zoom*factor))
        self.invalidate()

    def project(self, xyz):
        return (xyz-self.center) @ self.basis + self.origin

    def background(self):
        w, h = self.width(), self.height()
        az, el = map(math.radians, (self.az, self.el))
        c, s, t = math.cos(az), math.sin(az), math.sin(el)
        self.scale = min(w, h)*self.zoom/self.span
        self.basis = np.array([[c, -s*t], [-s, -c*t], [0, -math.cos(el)]])*self.scale
        self.origin = np.array([w/2, h/2])+self.offset
        img = QImage(w, h, QImage.Format_RGB32)
        img.fill(QColor("#101f32"))
        p = QPainter(img)
        for i in (() if self.camera else range(-32, 33)):
            p.setPen(QPen(QColor("#294157" if i%5 == 0 else "#1b3146"), 1))
            for line in ([[i,-32,0],[i,32,0]], [[-32,i,0],[32,i,0]]):
                a, b = self.project(np.array(line)+self.center)
                p.drawLine(QPointF(*a), QPointF(*b))
        p.end()
        if self.layers[0] and self.cloud is not None:
            a = self.cloud
            rgb=self.rgb
            if self.overlay and self.record and self.record.visual is not None:
                a,rgb=self.record.visible(self.frame_index)
            if self.cut_top and self.mapping_now and len(a):
                a=a[a[:,2]<self.record.mapping[0,3]+.6]
            simplify=self.density and self.record is not None
            if simplify:
                # Keep image observations separate from the uncolored LiDAR background.
                lidar=np.arange(len(a))<len(self.cloud)
                if rgb is not None:
                    lidar &= np.all(rgb==[60,126,168],axis=1)
                height=a[:,2]-self.record.mapping[0,3]
                if self.density==2:
                    keep=np.abs(height)<.12
                else:
                    keep=~lidar|((height>-.96)&(height<.6))
                a,lidar=a[keep],lidar[keep]
                if rgb is not None:
                    rgb=rgb[keep]
            xy = np.rint(self.project(a)).astype(np.int64)
            x, y = xy.T
            mask = (x>=0)&(x<w-1)&(y>=0)&(y<h-1)
            x, y = x[mask], y[mask]
            z = np.clip((a[mask, 2]-self.center[2]+1.7)/4., 0, 1)
            ptr = img.bits()
            ptr.setsize(img.byteCount())
            pixels = np.frombuffer(ptr, np.uint32).reshape(h, w)
            color = (0xff000000 | ((70+110*z).astype(np.uint32)<<16)
                     | ((136+99*z).astype(np.uint32)<<8) | (200+44*z).astype(np.uint32))
            if (self.mapping_now or simplify) and self.record:
                # Height relative to the initial lidar pose. Preserve original map Z.
                height=a[mask,2]-self.record.mapping[0,3]
                stops=[-1.4,-1.,-.4,.3,1.3]
                palette=[[49,109,165],[45,194,218],[81,225,171],[255,194,92],[244,112,87]]
                r,g,b=[np.interp(height,stops,ch).astype(np.uint32) for ch in zip(*palette)]
                color=0xff000000|(r<<16)|(g<<8)|b
            if rgb is not None:
                red,green,blue=rgb[mask].astype(np.uint32).T
                photo=0xff000000 | (red<<16) | (green<<8) | blue
                color=np.where(lidar[mask],color,photo) if simplify else photo
            if rgb is not None or self.mapping_now or simplify:
                depth=np.cross(self.basis[:,0],self.basis[:,1])
                order=np.argsort(-(a[mask]@depth))
                x,y,color=x[order],y[order],color[order]
            if simplify:
                background=lidar[mask][order]
                # One real return per screen cell. Preserve isolated points and RGB-D detail.
                step=4 if self.scale<120 else 3
                ids=np.flatnonzero(background)
                cell=(y[ids]//step)*w+x[ids]//step
                nearest=np.unique(cell[::-1],return_index=True)[1]
                take=ids[::-1][nearest]
                pixels[y[take],x[take]]=color[take]
                if self.scale>95 or self.scale<35:
                    pixels[y[take]+1,x[take]]=color[take]
                x,y,color=x[~background],y[~background],color[~background]
            pixels[y,x] = color
            if self.scale > 26:
                pixels[y+1,x] = pixels[y,x+1] = color
        self.cache = img

    def paintEvent(self, event):
        if self.cache is None:
            self.background()
        p = QPainter(self)
        p.drawImage(0, 0, self.cache)
        p.setRenderHint(QPainter.Antialiasing)
        p.setFont(QFont("Microsoft YaHei UI", 9))
        w, h = self.width(), self.height()
        if self.record:
            a, b = self.record.mapping, self.record.location
            i, j = self.record.indices(self.elapsed)
            for k, track, color, width in [(1,a[:i],"#52f0ac",4), (2,b[:j],"#ffb854",2)]:
                if self.layers[k] and len(track)>1:
                    pts = self.project(track[:, 1:4])
                    # Keep the full data for seeking; thin only the display polyline.
                    step = max(1, len(pts)//800)
                    p.setPen(QPen(QColor(color), width, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
                    p.drawPolyline(QPolygonF([QPointF(*v) for v in pts[::step]]+[QPointF(*pts[-1])]))
            row = self.current()
            if row is not None:
                ang = heading(row)
                tip = np.array([math.cos(ang),math.sin(ang),0]) @ self.basis
                p.save()
                p.translate(QPointF(*self.project(row[1:4])))
                p.rotate(math.degrees(math.atan2(tip[1],tip[0])))
                p.setBrush(QColor(36,138,255,72))
                p.setPen(Qt.NoPen)
                p.drawEllipse(QPointF(),22,22)
                p.setBrush(QColor("#197bff"))
                p.setPen(QPen(Qt.white,2))
                p.drawPolygon(QPolygonF([QPointF(16,0),QPointF(-10,-10),QPointF(-6,0),QPointF(-10,10)]))
                p.restore()
        if self.cloud is None:
            p.setPen(QColor("#c0d7eb"))
            p.drawText(self.rect(), Qt.AlignCenter, "等待数据")
        p.setPen(QColor("#c5daed"))
        p.fillRect(10,h-37,260,30,QColor(16,31,50,224))
        p.drawText(18,26,"MID-360  +  RGB-D   /   静态融合 · 标称外参" if self.fusion else "IMU   /   重力调平 · 躯干原点" if self.leveled else "RGB-D   /   相机局部坐标" if self.camera else "G1   /   真机地图" if self.mapping_now else "MAP   /   离线回放" if self.record else "LIDAR   /   雷达局部坐标" if self.cloud is not None else "RUA G1")
        p.drawText(18,h-16,"左键旋转     右键平移     滚轮缩放")
        origin = np.array([w-51, 49])
        for k, color in enumerate(["#ff987e","#5ee3b2","#79baff"]):
            vec = self.basis[k]/self.scale
            if np.linalg.norm(vec)<.1:
                continue
            p.setPen(QPen(QColor(color),2))
            p.drawLine(QPointF(*origin),QPointF(*(origin+vec*24)))
            p.drawText(QPointF(*(origin+vec*34+[-4,4])), "XYZ"[k])
        p.end()

    def current(self):
        if self.record:
            i, j = self.record.indices(self.elapsed)
            if j and self.elapsed+self.record.mapping[0,0]-self.record.location[j-1,0] < .3:
                return self.record.location[j-1]
            if i:
                return self.record.mapping[i-1]
        return None

STYLE = """
QFrame#mapCard {background:white;border:1px solid #dbe3ee;border-radius:12px}
QLabel {background:transparent;color:#1c3450;border:0;font:14px 'Microsoft YaHei UI'}
QLabel#heading {font: bold 19px 'Microsoft YaHei UI'}
QLabel#sub {font:13px 'Microsoft YaHei UI';color:#536b84}
QLabel#value {color:#0b498a;font:bold 16px 'Consolas','Microsoft YaHei UI'}
QPushButton,QComboBox {background:white;color:#244360;border:1px solid #cfdaea;
border-radius:7px; padding:6px 10px;font:13px 'Microsoft YaHei UI';min-height:18px}
QPushButton:hover {background:#eef6ff;border-color:#83b6f3}
QPushButton#play {background:#086add;color:white;border:0;font-weight:bold}
QPushButton:disabled,QPushButton#play:disabled {background:#edf2f8;color:#90a0af}
QCheckBox {color:#263e58;font:13px 'Microsoft YaHei UI';spacing:6px}
QSlider::groove:horizontal {background:#dae5f2;height:5px;border-radius:2px}
QSlider::sub-page:horizontal {background:#1377ec;border-radius:2px}
QSlider::handle:horizontal {width:14px;background:#086add;margin:-5px 0;border-radius:7px}
"""


def label(text, kind=""):
    obj = QLabel(text)
    obj.setTextFormat(Qt.PlainText)
    obj.setObjectName(kind)
    return obj


def button(layout, title, fn):
    b = QPushButton(title)
    b.clicked.connect(lambda checked=False: fn())
    layout.addWidget(b)
    return b


def card(layout, stretch):
    frame = QFrame()
    frame.setObjectName("mapCard")
    box = QVBoxLayout(frame)
    box.setContentsMargins(16, 14, 16, 14)
    box.setSpacing(11)
    layout.addWidget(frame, stretch)
    return box


class MapPage(QWidget):
    result = pyqtSignal(int, object)
    loaded = pyqtSignal(object, object)
    built = pyqtSignal(object,str)

    def __init__(self, shell):
        super().__init__()
        self.shell = shell
        self.data = self.session = None
        self.playing = self.loading = self.pending = False
        self.epoch = 0
        self.last_raw = None
        self.last_seen = self.request_time = 0.
        self.setStyleSheet(STYLE)
        root = QVBoxLayout(self)
        root.setContentsMargins(20, 12, 20, 16)
        top = QHBoxLayout()
        root.addLayout(top)
        top.addWidget(label("地图与导航", "heading"))
        top.addSpacing(10)
        self.mode_hint = label("只读预览", "sub")
        top.addWidget(self.mode_hint)
        top.addStretch()
        self.source = QComboBox()
        self.source.addItems(["离线回放", "工作台雷达", "G1 实机建图"])
        top.addWidget(self.source)
        self.start_btn = button(top, "开始建图", self.capture)
        self.start_btn.setObjectName("play")
        self.browse = button(top, "打开实机地图", self.browse_map)
        self.nav_trial = None
        self.nav_button = button(top, "Nav2 离线仿真", self.open_trial)
        self.open_btn = button(top, "打开地图包", self.choose)
        self.folder_btn=button(top,"打开实机记录",self.choose_record)
        self.save_btn = button(top, "另存回放", self.save)
        self.save_btn.setToolTip("保存离线地图、已有轨迹和融合数据")
        body = QHBoxLayout()
        root.addLayout(body, 1)
        body.setSpacing(14)
        left = card(body, 1)
        bar = QHBoxLayout()
        left.addLayout(bar)
        self.title = label("Office1")
        self.title.setMaximumWidth(176)
        self.title.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Preferred)
        bar.addWidget(self.title,1)
        bar.addStretch()

        self.scene = Scene()
        self.orbit_buttons=[]
        for text,fn in (("俯视",lambda v:v.reset(True)),("全图",lambda v:v.reset(full=True)),
                        ("复位",lambda v:v.reset()),("−",lambda v:v.magnify(.8)),("+",lambda v:v.magnify(1.25))):
            self.orbit_buttons.append(button(bar,text,lambda f=fn:f(self.views.stack.currentWidget())))
        scene_slot=left.count()
        legend = QHBoxLayout()
        left.addLayout(legend)
        self.checks = []
        for i, (text,color) in enumerate([("点云","#489ac8"),("建图轨迹","#128362"),("定位轨迹","#c17002")]):
            item = QCheckBox(text)
            item.setChecked(True)
            item.setStyleSheet("QCheckBox{color:"+color+";font-weight:600}")
            item.toggled.connect(lambda on,k=i:self.layer(k,on))
            legend.addWidget(item)
            self.checks.append(item)
        self.density=QComboBox()
        self.density.addItems(["完整点云","精简显示","水平切片"])
        self.density.setToolTip("精简显示按屏幕间距取点，隐藏初始雷达下方 96 cm 和上方 60 cm 以外的背景。水平切片只看初始雷达高度上下 12 cm。仅用于查看。")
        self.density.currentIndexChanged.connect(self.set_density)
        legend.addWidget(self.density)
        self.cut=QCheckBox("隐藏顶部")
        self.cut.setToolTip("仅隐藏高于初始雷达位置 0.6 m 的点，地图和栅格保留原数据")
        self.cut.toggled.connect(self.toggle_cut)
        legend.addWidget(self.cut)
        legend.addStretch()
        self.arrow = label("蓝色箭头 · 当前朝向","sub")
        legend.addWidget(self.arrow)
        self.controls = QWidget()
        ctrl = QHBoxLayout(self.controls)
        ctrl.setContentsMargins(0,0,0,0)
        left.addWidget(self.controls)
        self.play = button(ctrl, "播放", self.toggle)
        self.play.setObjectName("play")
        self.play.setFixedWidth(70)
        button(ctrl, "回到起点", lambda:self.seek(0))
        self.focus_btn=button(ctrl,"看融合",self.focus_fusion)
        self.move_btn=button(ctrl,"跳到移动",self.jump_motion)
        self.focus_btn.hide()
        self.move_btn.hide()
        self.slider = QSlider(Qt.Horizontal)
        self.slider.valueChanged.connect(self.seek)
        ctrl.addWidget(self.slider,1)
        self.clock = label("0.0 / 0.0 s","sub")
        ctrl.addWidget(self.clock)
        self.speed = QComboBox()
        self.speed.addItems(["0.5×","1×","2×","4×","16×","32×"])
        self.speed.setCurrentIndex(1)
        ctrl.addWidget(self.speed)
        side = card(body, 0)
        side.parentWidget().setFixedWidth(268)
        side.setSpacing(6)
        side.addWidget(label("数据状态","heading"))
        self.status = label("等待载入","sub")
        self.status.setWordWrap(True)
        side.addWidget(self.status)
        self.values = {}
        for key in ["点数","雷达","IMU","定位","X","Y","Z","航向","三维差"]:
            if key=="X":
                side.addSpacing(8)
                side.addWidget(label("当前位姿","heading"))
            row = QHBoxLayout()
            row.addWidget(label(key,"sub"))
            row.addStretch()
            self.values[key] = label("—","value")
            row.addWidget(self.values[key])
            side.addLayout(row)
        side.addStretch()
        self.continuous=QCheckBox("连续彩色 · 15 cm / 8°")
        self.continuous.setToolTip("同步保存 RGB、深度、雷达与 IMU 关键帧，结束后自动生成彩色回放。仅保存在本机。")
        side.addWidget(self.continuous)
        self.color_state=label("","sub")
        self.color_state.setWordWrap(True)
        side.addWidget(self.color_state)
        self.built.connect(self.color_done)
        self.latest=None
        self.building=False
        self.replay_color=button(side,"打开彩色回放",self.open_color)
        self.thumb=QLabel()
        self.thumb.setFixedSize(240,68)
        side.addWidget(self.thumb)
        self.key_nav=QWidget()
        nav=QHBoxLayout(self.key_nav)
        nav.setContentsMargins(0,0,0,0)
        button(nav,"上一帧",lambda:self.step_color(-1))
        button(nav,"下一帧",lambda:self.step_color(1))
        side.addWidget(self.key_nav)
        self.note = label("","sub")
        self.note.setWordWrap(True)
        side.addWidget(self.note)
        from client.map_views import Views
        self.views=Views(self,Scene,left,bar,side)
        left.insertWidget(scene_slot,self.views.stack,1)
        left.insertWidget(scene_slot+1,self.views.strip)
        self.views.grid_btn.setEnabled(False)
        self.source.currentIndexChanged.connect(self.switch)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.loaded.connect(self.finish)
        self.result.connect(self.receive)
        self.switch()

    def showEvent(self, event):
        self.timer.start(40)
        if not self.data and not self.loading and not self.source.currentIndex():
            self.read(default_root())

    def open_trial(self):
        if self.source.currentIndex() or self.session:
            return
        self.pause()
        if self.nav_trial is None or self.nav_trial.closed:
            from client.nav_trial import TrialDialog
            self.nav_trial = TrialDialog(self)
            self.nav_trial.setAttribute(Qt.WA_DeleteOnClose)
        self.nav_trial.show()
        self.nav_trial.raise_()

    def close_trial(self):
        if self.nav_trial is not None and not self.nav_trial.closed:
            self.nav_trial.reject()

    def hideEvent(self, event):
        self.close_trial()
        self.views.shutdown()
        self.timer.stop()
        if self.session:
            self.end_capture()
        self.pause()
        self.epoch += 1
        if self.source.currentIndex()==1:
            self.clear_live("等待真机数据")

    def layer(self, k, on):
        self.scene.layers[k] = on
        self.scene.invalidate()

    def step_color(self,direction):
        self.pause()
        times=self.data.timeline
        i=np.searchsorted(times,self.scene.elapsed+direction*.001,side="right" if direction>0 else "left")
        i=int(np.clip(i if direction>0 else i-1,0,len(times)-1))
        self.seek(math.ceil(times[i]*1000))

    def open_color(self):
        if self.latest and not self.session:
            self.source.setCurrentIndex(0)
            self.read(self.latest)

    def color_done(self,path,message):
        self.building=False
        self.continuous.setEnabled(not self.session)
        self.color_state.setText(message)
        self.color_state.setVisible(self.source.currentIndex()==2)
        if path:
            self.latest=path
            self.replay_color.setVisible(self.source.currentIndex()==2 and not self.session)

    def generate_color(self,folder,data):
        if "color_error" not in data:
            return
        count=data.get("color_count",0)
        error=data.get("color_error","")
        if not count:
            self.color_done(None,"没有可用彩色帧 · "+(error or "请检查相机与雷达时间配对"))
            return
        self.building=True
        self.continuous.setEnabled(False)
        self.color_state.setText(f"正在融合 {count} 帧，完成前请保持工作台开启")
        def run():
            try:
                from client.map_continuous import build
                output=folder/"color_map"
                report=build(folder,output)
                result=output/"G1_replay.zip"
                message=f"已融合 {report['accepted']}/{count} 帧"+(" · "+error if error else "")
            except Exception as exc:
                result=None
                message="融合失败，原记录保留 · "+str(exc)[:90]
            try:
                self.built.emit(result,message)
            except RuntimeError:
                pass
        threading.Thread(target=run,daemon=True).start()

    def focus_fusion(self):
        self.pause()
        self.views.selector.setCurrentIndex(0)
        self.checks[0].setChecked(True)
        if self.scene.density==2:
            self.density.setCurrentIndex(1)
        self.seek(math.ceil(self.data.fusion_time*1000))
        a,b=np.percentile(self.data.visual,[2,98],axis=0)
        self.scene.reset()
        self.scene.center=(a+b)/2
        self.scene.span=max(.6,float(np.max(b-a))*1.18)
        self.scene.az=90.
        self.scene.el=42.
        self.scene.invalidate()

    def jump_motion(self):
        self.pause()
        self.views.selector.setCurrentIndex(0)
        self.scene.reset()
        rows=self.data.mapping
        ids=np.flatnonzero(np.linalg.norm(rows[:,1:4]-rows[0,1:4],axis=1)>.1)
        if len(ids):
            self.seek(max(0,int((rows[ids[0],0]-rows[0,0]-1)*1000)))
            self.toggle()
        else:
            self.status.setText("没有超过 10 cm 的位移")

    def choose_record(self):
        path=QFileDialog.getExistingDirectory(self,"选择包含 lio.csv 和 map 的 G1 目录",str(default_root()))
        if path:
            archive=Path(path)/"color_map/G1_replay.zip"
            self.read(archive if archive.is_file() else Path(path))

    def choose(self):
        name, _ = QFileDialog.getOpenFileName(self, "打开地图与轨迹", "", "地图回放 (*.zip)")
        if name:
            if self.source.currentIndex()==2:
                self.source.setCurrentIndex(0)
            self.read(Path(name))

    def read(self, path):
        self.pause()
        self.loading = True
        self.folder_btn.setEnabled(False)
        self.key_nav.setEnabled(False)
        self.focus_btn.setEnabled(False)
        self.move_btn.setEnabled(False)
        self.open_btn.setEnabled(False)
        self.save_btn.setEnabled(False)
        self.source.setEnabled(False)
        self.controls.setEnabled(False)
        self.status.setText("正在读取点云与轨迹…")
        def worker():
            try:
                rec, err = load(path), None
            except Exception:
                rec, err = None, "无法读取回放，请检查地图包或 G1 记录目录。"
            try:
                self.loaded.emit(rec,err)
            except RuntimeError:
                pass
        threading.Thread(target=worker, daemon=True).start()

    def finish(self, rec, err):
        self.loading = False
        self.source.setEnabled(True)
        if rec:
            self.data = rec
        self.switch()
        if err:
            self.status.setText(err)

    def save(self):
        path, _ = QFileDialog.getSaveFileName(self,"另存回放","回放.zip","地图回放 (*.zip)",
                                               options=QFileDialog.DontConfirmOverwrite)
        if path:
            try:
                self.data.save(path)
                self.status.setText("回放包已保存")
            except FileExistsError:
                QMessageBox.warning(self,"另存回放","文件已存在，请换一个名称。")
            except OSError:
                QMessageBox.warning(self,"另存回放","写入失败，请检查保存目录。")

    def set_density(self,index):
        self.scene.density=index
        self.scene.invalidate()

    def toggle_cut(self,on):
        self.scene.cut_top=on
        self.scene.invalidate()

    def switch(self):
        self.epoch += 1
        self.pause()
        live = bool(self.source.currentIndex())
        capture = self.source.currentIndex()==2
        self.mode_hint.setText("只读采集 · 顶部仿真急停不控制实机" if capture and self.shell.pages.currentIndex()==0 else "只读预览")
        self.mode_hint.setStyleSheet("color:#a04b08;font-weight:bold" if capture else "")
        self.nav_button.setVisible(not live)
        if live:
            self.close_trial()
        self.start_btn.setVisible(capture)
        self.browse.setVisible(capture)
        self.views.change_source(self.source.currentIndex())
        self.scene.overlay=False
        self.scene.frame_index=-1
        self.thumb.clear()
        progressive=bool(not live and self.data and self.data.timeline is not None)
        self.key_nav.setEnabled(True)
        self.key_nav.setVisible(progressive)
        self.thumb.setVisible(progressive)
        self.continuous.setVisible(capture)
        self.color_state.setVisible(capture and bool(self.color_state.text()))
        self.replay_color.setVisible(capture and bool(self.latest) and not self.session)
        self.folder_btn.setVisible(not live)
        self.folder_btn.setEnabled(not live)
        self.focus_btn.setEnabled(True)
        self.move_btn.setEnabled(True)
        self.focus_btn.setVisible(bool(not live and self.data and self.data.visual is not None))
        self.move_btn.setVisible(bool(not live and self.data and not len(self.data.location)))
        self.scene.mapping_now = capture
        self.density.setVisible(not live or capture)
        self.density.setCurrentIndex(1 if capture or (not live and self.data and not len(self.data.location)) else 0)
        self.cut.setVisible(capture)
        self.arrow.setVisible(self.source.currentIndex()!=1)
        self.controls.setVisible(not live)
        self.controls.setEnabled(bool(self.data))
        self.open_btn.setVisible(not live or capture)
        self.save_btn.setVisible(not live)
        self.open_btn.setEnabled(not live or capture)
        self.save_btn.setEnabled(not live and bool(self.data))
        for item in self.checks[1:]:
            item.setVisible(not live)
        for val in self.values.values():
            val.setText("—")
        self.scene.record = None if live else self.data
        self.scene.cloud = None
        self.title.setToolTip("")
        self.title.setText("MID-360" if live else "未加载")
        if capture:
            self.title.setText("G1 · MID-360")
            self.checks[1].show()
            self.status.setText("等待开始 · SSH G1")
            self.note.setText("从 G1 只读采集雷达和 IMU，在本机运行 FAST-LIVO2。切换页面将结束采集并保存。")
        elif live:
            self.checks[0].setChecked(True)
            self.note.setText("仅显示传感器坐标下的单帧点云。没有原始 IMU 和逐点时间，无法生成全局位姿。")
            self.clear_live("等待真机数据")
        elif self.data:
            self.title.setText(self.data.name)
            self.title.setToolTip(self.data.name)
            self.scene.cloud = self.data.cloud
            self.values["点数"].setText(f"{len(self.data.cloud):,}")
            self.values["雷达"].setText("离线点云")
            self.values["IMU"].setText("未实时采集")
            self.status.setText("已建地图 · 轨迹回放")
            self.note.setText("三维差为同一时刻两条轨迹的位置差，不代表绝对误差。定位缺失时显示建图位姿。")
            if not len(self.data.location):
                self.checks[2].hide()
                self.note.setText("在最终雷达地图上回放建图轨迹。可跳到首次位移超过 10 cm 的前一秒。")
            self.slider.setRange(0,math.ceil(self.data.duration*1000))
            self.seek(self.slider.maximum())
        else:
            self.status.setText("请打开地图包")
            self.note.setText("支持 FAST-LIVO2 Office1 结果包或本页导出的 ZIP。")
        self.scene.reset()
        self.views.update_grid()

    def pause(self):
        self.playing = False
        self.play.setText("播放")

    def toggle(self):
        if self.playing:
            self.pause()
        else:
            if self.slider.value() == self.slider.maximum():
                self.seek(0)
            self.playing = True
            self.start = time.monotonic()
            self.play.setText("暂停")

    def seek(self, ms):
        if not self.scene.record:
            return
        rec = self.data
        ms = min(self.slider.maximum(),ms)
        self.slider.blockSignals(True)
        self.slider.setValue(ms)
        self.slider.blockSignals(False)
        if ms == self.slider.maximum():
            self.pause()
        self.scene.elapsed = min(rec.duration,ms/1000)
        if rec.timeline is not None:
            index=int(np.searchsorted(rec.timeline,self.scene.elapsed,side="right"))
            if index!=self.scene.frame_index:
                self.scene.frame_index=index
                self.scene.overlay=index>0
                self.scene.invalidate()
                self.thumb.clear()
                if index:
                    from PyQt5.QtGui import QImageReader,QPixmap
                    from PyQt5.QtCore import QBuffer,QIODevice
                    buf=QBuffer()
                    buf.setData(rec.thumbs[index-1])
                    buf.open(QIODevice.ReadOnly)
                    reader=QImageReader(buf,b"jpg")
                    size=reader.size()
                    if size.width()==480 and size.height()==135:
                        self.thumb.setPixmap(QPixmap.fromImage(reader.read()).scaledToWidth(240,Qt.SmoothTransformation))
                self.status.setText(f"彩色关键帧 {index} / {len(rec.timeline)}")
                stamp=f"{rec.timeline[index-1]:.1f} s · 左彩色，右深度" if index else "等待首个关键帧"
                self.note.setText(stamp+"。彩色点按采集时间累积。")
        elif rec.visual is not None:
            visible=self.scene.elapsed>=rec.fusion_time
            if self.scene.overlay!=visible:
                self.scene.overlay=visible
                self.scene.invalidate()
            self.status.setText("静态融合 · 局部相机着色" if visible else "雷达地图 · 尚未到融合时刻")
            self.note.setText(f"第 {rec.fusion_time:.1f} 秒起叠加静态彩色点云，非连续录像。点看融合可放大，复位返回地图。")
        self.clock.setText(f"{self.scene.elapsed:.1f} / {rec.duration:.1f} s")
        row = self.scene.current()
        i,j = rec.indices(self.scene.elapsed)
        localized = j and row[0] == rec.location[j-1,0]
        self.values["定位"].setText("定位轨迹" if localized else "建图位姿")
        for key,x in zip("XYZ",row[1:4]):
            self.values[key].setText(f"{x:+.2f} m")
        self.values["航向"].setText(f"{math.degrees(heading(row)):+.1f}°")
        delta = "—"
        if localized:
            k = np.searchsorted(rec.mapping[:,0],row[0])
            if k<len(rec.mapping) and abs(rec.mapping[k,0]-row[0])<.001:
                delta = f"{np.linalg.norm(rec.mapping[k,1:4]-row[1:4]):.3f} m"
        self.values["三维差"].setText(delta)
        self.scene.update()

    def tick(self):
        now = time.monotonic()
        if self.source.currentIndex()==2:
            if self.session and not self.session.stop.is_set():
                if not self.track:
                    self.status.setText(f"{self.stage} · {now-self.start_time:.0f} 秒")
                elif time.monotonic()-self.session.last>3:
                    self.status.setText("等待传感器或建图服务…")
                    self.values["定位"].setText("未更新")
            return
        if self.source.currentIndex()==1:
            self.poll_live(now)
        elif self.playing:
            dt = now-self.start
            self.start = now
            self.seek(self.slider.value()+round(dt*1000*(.5,1,2,4,16,32)[self.speed.currentIndex()]))

    def clear_live(self, message):
        self.status.setText(message)
        self.values["雷达"].setText("无新帧")
        self.values["点数"].setText("—")
        if self.scene.cloud is not None:
            self.scene.cloud = None
            self.scene.invalidate()

    def reason(self):
        r = self.shell.real
        if self.shell.pages.currentIndex()!=1:
            return "请先在顶部选择真机 G1，再连接现有服务。"
        if not r.active or not r.online or not r.token:
            return "等待工作台连接 G1"
        if r.running or r.st.get("busy"):
            return "任务进行中，雷达预览暂停"
        if not r.st.get("lidar") or "lidar" in r.st.get("camera_stale",()):
            return "雷达未就绪或数据已过期"
        return ""

    def poll_live(self, now):
        why = self.reason()
        if why:
            self.clear_live(why)
            return
        if now-self.last_seen > 1.1:
            self.clear_live("等待有效雷达帧")
        if self.pending or now-self.request_time < .5:
            return
        from lab_panel import post
        r = self.shell.real
        port, token, gen, epoch = r.port, r.token, r.generation, self.epoch
        self.request_time = now
        self.pending = True
        def fetch():
            try:
                frame = post(port,token,"lidar",{},timeout=.8)
                from lab_lidar import aligned
                value = gen, frame["raw"], aligned(snapshot(frame))
            except Exception:
                value = None
            try:
                self.result.emit(epoch, value)
            except RuntimeError:
                pass
        threading.Thread(target=fetch,daemon=True).start()

    def receive(self, epoch, value):
        self.pending = False
        if (epoch!=self.epoch or not self.isVisible() or not self.source.currentIndex()
                or self.reason()):
            return
        if not value or value[0]!=self.shell.real.generation:
            self.clear_live("无法读取有效雷达帧")
            return
        gen, stamp, cloud = value
        if not stamp or self.last_raw == (gen,stamp):
            return
        self.last_raw = gen,stamp
        self.last_seen = time.monotonic()
        self.scene.cloud = cloud
        self.scene.invalidate()
        self.status.setText("真机只读 · 单帧点云")
        self.values["点数"].setText(f"{len(cloud):,}")
        self.values["雷达"].setText("MID-360")

    def capture(self):
        if self.session:
            self.end_capture()
            return
        from client.map_session import Session
        self.views.selector.setCurrentIndex(0)
        self.scene.record=self.scene.cloud=None
        self.scene.elapsed=0
        self.scene.reset()
        for val in self.values.values():
            val.setText("—")
        self.checks[0].setChecked(True)
        self.checks[1].setChecked(True)
        self.preview=Preview()
        self.scan_history=deque(maxlen=40)
        self.track = deque(maxlen=12000)
        if not self.views.stop:
            self.views.toggle()
        self.start_time=time.monotonic()
        self.stage="本机 WSL 启动中"
        self.session = Session(self)
        self.session.color_enabled=self.continuous.isChecked() and not self.building
        self.continuous.setEnabled(False)
        self.replay_color.hide()
        if self.session.color_enabled:
            self.latest=None
            self.color_state.setText("等待彩色关键帧")
            self.color_state.show()
        elif not self.building:
            self.color_state.clear()
            self.color_state.hide()
        self.views.update_grid()
        self.session.update.connect(self.sensor)
        self.session.finished.connect(self.complete)
        self.start_btn.setText("结束并保存")
        self.source.setEnabled(False)
        self.browse.setEnabled(False)
        self.open_btn.setEnabled(False)
        self.status.setText("正在连接 SSH G1 与本机 WSL…")
        self.session.start()

    def end_capture(self):
        self.session.stop.set()
        self.start_btn.setEnabled(False)
        self.status.setText("正在结束采集并保存…")

    def sensor(self, event):
        if not self.session or self.session.stop.is_set():
            return
        if getattr(self.session,"recorder",None):
            recorder=self.session.recorder
            self.color_state.setText(f"已记录 {recorder.count} 帧 · "+(recorder.error or
                ("相机已断开" if not self.views.stop else "连续彩色")))
        elif getattr(self.session,"color_error",""):
            self.color_state.setText(self.session.color_error)
        if "stage" in event:
            self.stage=event["stage"]
        if "ready" in event:
            self.stage="已启动建图服务，等待 G1"
            self.title.setText(event["ready"])
            self.status.setText("等待雷达和 IMU…")
        if "scans" in event:
            self.stage="雷达已连接，初始化 IMU"
            self.values["雷达"].setText(f"{event['scans']:,} 帧")
            self.values["IMU"].setText(f"{event['imu']:,} 条")
            self.values["定位"].setText(f"{event['poses']:,} 位姿")
        if "pose" in event:
            self.track.append(event["pose"])
            count=min(len(self.track)-1,30)
            dt=self.track[-1][0]-self.track[-1-count][0]
            rate=f" · {count/dt:.1f} Hz" if dt>0 else ""
            self.status.setText("正在建图 · 只读采集"+rate)
            pts=np.frombuffer(base64.b64decode(event["cloud"]),"<f4").reshape(-1,3)
            if event.get("scan_start"):
                self.scan_history.append((event["scan_start"],event["pose"],event["offset"]))
            cloud=self.preview.add(pts)
            arr=np.asarray(self.track)
            self.show_map(cloud,arr)
            if self.views.selector.currentIndex()==0:
                self.note.setText("3 cm 去重预览 · 蓝低橙高，最多 16 万点。切换页面会结束采集。")

    def show_map(self, cloud, arr):
        self.scene.cloud=cloud
        self.scene.record=Recording(self.title.text(),cloud,arr,np.empty((0,8)))
        self.scene.elapsed=self.scene.record.duration
        self.values["点数"].setText(f"{len(cloud):,}")
        for key,x in zip("XYZ",arr[-1,1:4]):
            self.values[key].setText(f"{x:+.2f} m")
        self.values["航向"].setText(f"{math.degrees(heading(arr[-1])):+.1f}°")
        self.scene.invalidate()

    def browse_map(self):
        name=QFileDialog.getExistingDirectory(self,"选择 G1 建图目录或含 G1_replay.zip 的回放文件夹",str(default_root()))
        if name:
            self.open_map(Path(name))

    def open_map(self,path):
        archive=path/"G1_replay.zip"
        if not self.session and archive.is_file() and not (path/"map/cloudGlobal.pcd").is_file():
            self.source.setCurrentIndex(0)
            self.read(archive)
            return
        try:
            pcd=path/"map/cloudGlobal.pcd"
            csv=path/"lio.csv"
            if pcd.stat().st_size>32*1024**2 or csv.stat().st_size>32*1024**2:
                raise ValueError("size")
            cloud=read_pcd(pcd.read_bytes())
            arr=poses(csv.read_bytes())
        except (ValueError, OSError, IndexError):
            self.status.setText("请选含 lio.csv 和 map 的目录。如需打开 ZIP，请点「打开地图包」。")
            return
        self.title.setText(path.name)
        self.title.setToolTip(str(path))
        self.values["定位"].setText(f"{len(arr):,} 位姿")
        self.values["雷达"].setText("已保存")
        self.values["IMU"].setText("离线")
        self.checks[0].setChecked(True)
        self.show_map(cloud,arr)
        self.scene.reset()
        self.views.update_grid()
        self.status.setText("已加载 · 实机地图")
        self.note.setText("关键帧地图 · 蓝低橙高。蓝色箭头为最后一个位姿。")

    def complete(self, data):
        interrupted=self.session.interrupted or bool(data.get("issue"))
        self.continuous.setEnabled(not self.building)
        self.session.deleteLater()
        self.session=None
        self.start_btn.setText("开始建图")
        self.start_btn.setEnabled(True)
        self.browse.setEnabled(True)
        self.open_btn.setEnabled(True)
        self.source.setEnabled(True)
        if data.get("map_saved") and data.get("exit")==[0]:
            self.open_map(default_root()/data["done"])
            self.generate_color(default_root()/data["done"],data)
            if interrupted:
                self.status.setText("连接中断 · 仅保存了部分地图")
        else:
            if "color_error" in data:
                self.color_state.setText("建图未完成，未生成融合回放")
            self.status.setText("未保存地图，请检查 SSH G1、WSL 与传感器。")
            self.values["定位"].setText("已停止")
