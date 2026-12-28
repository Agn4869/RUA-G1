"""Live-only thumbnail overlays for the shared pose viewport."""
import time
from PyQt5.QtCore import Qt, QEvent, QObject, QTimer
from PyQt5.QtGui import QPixmap
from PyQt5.QtWidgets import QLabel, QDialog, QVBoxLayout, QComboBox


class ViewTiles(QObject):
    modes = (("左侧四窗", (3,0,1,2), 1), ("左侧双窗", (3,0), 1),
             ("四宫格", (3,0,1,2), 2), ("底部横排", (3,0,1,2), 4),
             ("仅手机", (3,), 1), ("隐藏小窗", (), 1))
    titles = ("头部彩色","头部深度","雷达距离 · m","手机视角")

    def __init__(self, panel):
        super().__init__(panel)
        self.panel = panel
        self.enabled = False
        self.frames = {}
        self.next_fetch = 0
        self.choice = QComboBox()
        self.choice.addItems([name for name,_,_ in self.modes])
        self.choice.setToolTip("第三视角与传感器小窗布局")
        self.choice.hide()
        panel.preview_row.addWidget(self.choice)
        self.tiles = []
        for i,title in enumerate(self.titles):
            box = QLabel(panel.twin)
            box.setAlignment(Qt.AlignCenter)
            box.setStyleSheet("background:rgba(16,32,53,225);color:#d0def0;border:1px solid rgba(108,148,194,135);border-radius:10px;font-size:13px")
            box.setCursor(Qt.PointingHandCursor)
            box.mousePressEvent = lambda e, i=i:self.open(i)
            box.setToolTip("点击放大"+title)
            caption = QLabel(title,box)
            caption.setStyleSheet("background:rgba(8,22,38,215);color:white;border:none;border-radius:5px;padding:3px 8px;font-size:12px;font-weight:600")
            caption.adjustSize()
            caption.move(6,6)
            box.hide()
            self.tiles.append(box)
        self.zoom = QDialog(panel)
        self.zoom.setWindowTitle("手机第三视角")
        self.zoom.resize(800,500)
        self.large = QLabel()
        self.large.setAlignment(Qt.AlignCenter)
        self.large.setMinimumSize(1,1)
        self.large.setStyleSheet("background:#101c2c;color:white")
        QVBoxLayout(self.zoom).addWidget(self.large)
        self.choice.currentIndexChanged.connect(self.layout)
        panel.twin.installEventFilter(self)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.zoom.finished.connect(lambda _: None if self.enabled else self.timer.stop())

    def activate(self, on):
        if on == self.enabled:
            return
        self.enabled = on
        self.choice.setVisible(on)
        if on:
            self.timer.start(250)
        else:
            self.timer.stop()
            self.frames.clear()
            self.zoom.hide()
        self.layout()

    def eventFilter(self, obj, event):
        if event.type()==QEvent.Resize and self.enabled:
            self.layout()
        return False

    def layout(self):
        _, feeds, cols = self.modes[self.choice.currentIndex()]
        twin = self.panel.twin
        for i, tile in enumerate(self.tiles):
            tile.setVisible(self.enabled and i in feeds)
        if not self.enabled or not feeds:
            return
        rows = (len(feeds)+cols-1)//cols
        h = min(176 if rows<=2 else 164,(twin.height()-20)//rows-8)
        w = max(1,min(int(h*1.75),(twin.width()-24)//cols-8,int(twin.width()*(.32 if cols==1 else .24 if cols==2 else .245))))
        h = max(1,min(h,round(w*.64)))
        for j, i in enumerate(feeds):
            x = 12+(j%cols)*(w+8)
            y = twin.height()-8-(rows-j//cols)*(h+8)
            self.tiles[i].setGeometry(x,y,w,h)
        self.refresh()

    def open(self,i):
        p = self.panel
        if i!=3:
            p.view.setCurrentIndex(i)
            p.visual_tabs.setCurrentIndex(1)
        elif p.phone.latest():
            self.timer.start(250)
            self.zoom.show()
            self.zoom.raise_()
            self.refresh()
        else:
            p.phone.open_panel()

    def ingest(self, frame):
        if not self.enabled or not self.panel.twin.isVisible():
            return
        from lab_panel import decode_frame
        for i,key in enumerate(("rgb_jpeg","depth_f32le_m")):
            if frame.get(key) and not self.tiles[i].isHidden():
                try:
                    pic = QPixmap.fromImage(decode_frame(frame,i))
                    self.frames[i] = time.monotonic(),pic.scaled(360,225,Qt.KeepAspectRatio,Qt.SmoothTransformation)
                except (ValueError,KeyError,TypeError):
                    self.frames.pop(i,None)

    def fetch(self,now):
        p = self.panel
        if (not self.enabled or not p.twin.isVisible() or not p.online or p.running
                or p.live_task or p.scene_sampling.is_set() or "tile" in p.pending
                or now < self.next_fetch or not p.st.get("camera")):
            return
        due = [i for i in (0,1) if not self.tiles[i].isHidden() and i!=p.view.currentIndex()
               and now-self.frames.get(i,(0,None))[0]>1.1]
        if due:
            self.next_fetch = now+1.25
            from lab_panel import post
            port,token = p.port,p.token
            params = {} if len(due)==2 else {"view":("rgb","depth")[due[0]]}
            p.async_call("tile",lambda:post(port,token,"frame",params,timeout=1))

    @staticmethod
    def show_image(box,pic,missing):
        if pic and not pic.isNull():
            box.setPixmap(pic.scaled(box.size(),Qt.KeepAspectRatio,Qt.SmoothTransformation))
        else:
            box.setText(missing)

    def refresh(self):
        p = self.panel
        if not self.zoom.isVisible() and not (self.enabled and p.twin.isVisible()):
            return
        if not p.online:
            self.frames.clear()
        if self.zoom.isVisible() or self.tiles[3].isVisible():
            raw = p.phone.latest()
            pic = QPixmap()
            if raw:
                pic.loadFromData(raw,"JPEG")
            for box in (self.tiles[3], self.large):
                if box.isVisible():
                    self.show_image(box,pic,"点击连接" if box is self.tiles[3] else "等待手机画面")
        for i in (0,1):
            stamp,pic = self.frames.get(i,(0,None))
            if self.tiles[i].isVisible():
                self.show_image(self.tiles[i],pic if time.monotonic()-stamp<2 else None,"等待新帧")
        if self.tiles[2].isVisible():
            ranges = ((p.st.get("lidar") or {}).get("ranges_mm") or {}) if p.online else {}
            def distance(key):
                v = ranges.get(key)
                return "—" if v is None else f"{v/1000:.2f}"
            f,b,l,r = map(distance, ("front","back","left","right"))
            self.tiles[2].setText(f"\n前 {f}\n左 {l}    ↑    右 {r}\n后 {b}" if self.tiles[2].height()>=84
                                  else f"\n前 {f}  后 {b}\n左 {l}  右 {r}")

