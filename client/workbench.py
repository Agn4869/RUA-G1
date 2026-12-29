"""Local operator views. Only LabPanel owns the real transport."""

from pathlib import Path
import time, csv, json, math
from datetime import datetime
from PyQt5.QtWidgets import QLineEdit,QListWidgetItem,QTableWidget,QTableWidgetItem,QHeaderView,QAbstractItemView
from PyQt5.QtCore import QSize
from PyQt5.QtCore import Qt, QRectF, QPointF
from PyQt5.QtGui import QColor, QPen, QPainter, QPolygonF, QLinearGradient, QBrush
from PyQt5.QtWidgets import (
    QWidget,
    QLabel,
    QFrame,
    QPushButton,
    QListWidget,
    QVBoxLayout,
    QHBoxLayout,
    QComboBox,
    QFileDialog,
    QMessageBox,
    QGridLayout,
    QSizePolicy,
)

from desktop_theme import decorate
from joint_controls import NAMES

BASE = Path(__file__).resolve().parents[1] / "audit"


def button(row, text, fn, name=""):
    b = QPushButton(text)
    b.setObjectName(name)
    b.setCursor(Qt.PointingHandCursor)
    b.clicked.connect(fn)
    row.addWidget(b)
    return b


def card(row, title, stretch=1):
    box = QFrame()
    box.setObjectName("sheet")
    row.addWidget(box, stretch)
    layout = QVBoxLayout(box)
    layout.setContentsMargins(20, 18, 20, 18)
    layout.setSpacing(12)
    head = QLabel(title)
    head.setObjectName("head")
    layout.addWidget(head)
    return layout


class Settings(QWidget):
    def __init__(self, w):
        super().__init__()
        r = w.real
        self.setStyleSheet("""
            QLabel, QLabel#muted, QLabel#number, QCheckBox, QLineEdit,
            QComboBox, QComboBox QAbstractItemView, QPushButton {
                font: 14px 'Microsoft YaHei UI';
            }
            QLabel#head { font: bold 16px 'Microsoft YaHei UI'; }
            QLabel#muted { color:#555e6c; }
            QLabel#warning, QCheckBox:checked {
                color:#bc252b;
                font-weight:bold;
            }
            QCheckBox { spacing:8px; }
            QCheckBox:disabled { color:#747b85; }
        """)
        row = QHBoxLayout(self)
        row.setContentsMargins(21, 20, 21, 20)
        row.setSpacing(18)
        left = card(row, "连接 G1")
        left.setSpacing(12)
        while r.connection_bar.count():
            widget = r.connection_bar.takeAt(0).widget()
            if isinstance(widget, QLabel):
                widget.hide()
                widget.deleteLater()
        for title, field in [
            ("SSH 主机   /   已建隧道时留空", r.host),
            ("读取令牌   /   仅本次连接有效", r.secret),
        ]:
            left.addWidget(QLabel(title))
            left.addWidget(field)
        actions = QHBoxLayout()
        left.addLayout(actions)
        for widget in [r.connectbtn, r.disconnectbtn, r.unlockbtn]:
            actions.addWidget(widget)
        r.halt.hide()
        self.connection = QLabel()
        self.connection.setWordWrap(True)
        left.addWidget(self.connection)
        mode_head = QHBoxLayout()
        left.addLayout(mode_head)
        mtitle = QLabel("当前模式")
        mtitle.setObjectName("head")
        mode_head.addWidget(mtitle)
        mode_head.addStretch(1)
        self.fsm_btn = button(mode_head, "读取底层 FSM", lambda: self.query_fsm_now(w))
        self.mode_box = QLabel()
        self.mode_box.setWordWrap(True)
        self.mode_box.setStyleSheet("background:#f5f7fb;border:1px solid #e1e7f0;border-radius:10px;padding:10px 12px;")
        left.addWidget(self.mode_box)
        left.addSpacing(12)
        label = QLabel("设备与传感器")
        label.setObjectName("head")
        left.addWidget(label)
        self.sensors = QLabel()
        self.indicators = {}
        for key, name, kind in [
            ("body", "Unitree G1", "29 轴"),
            ("camera", "RealSense D435i", "RGB-D"),
            ("lidar", "MID-360", "激光雷达"),
            ("hands", "Revo2", "灵巧手"),
        ]:
            line = QHBoxLayout()
            line.setContentsMargins(0, 4, 0, 4)
            left.addLayout(line)
            label = QLabel(name)
            label.setObjectName("number")
            label.setMinimumWidth(125)
            line.addWidget(label)
            note = QLabel(kind)
            note.setObjectName("muted")
            line.addWidget(note, 1)
            state = QLabel()
            state.setFixedSize(78, 25)
            state.setAlignment(Qt.AlignCenter)
            self.indicators[key] = state
            line.addWidget(state)
        left.addWidget(r.capture_note)
        left.addWidget(r.capture_btn)
        r.capture_btn.show()
        left.addStretch()
        middle = card(row, "大语言模型（LLM）设置")
        middle.setSpacing(10)
        decorate(button(middle, "配置 LLM API", lambda: w.sim.configure(1)), "spark")

        def section(title):
            middle.addSpacing(4)
            divider = QFrame()
            divider.setFixedHeight(1)
            divider.setStyleSheet("background:#e5e8ef;border:none")
            middle.addWidget(divider)
            heading = QLabel(title)
            heading.setObjectName("head")
            middle.addWidget(heading)

        section("行走权限")
        middle.addWidget(r.walk_permission)
        self.walk_note=QLabel()
        self.walk_note.setObjectName("muted")
        self.walk_note.setWordWrap(True)
        middle.addWidget(self.walk_note)
        warning=QLabel("断开连接后，行走权限自动关闭。")
        warning.setObjectName("warning")
        warning.setWordWrap(True)
        middle.addWidget(warning)
        from PyQt5.QtCore import QSettings
        prefs=QSettings("RUA","G1")
        section("手部模型")
        self.model_choice=QComboBox()
        self.model_choice.setAccessibleName("手部模型")
        self.model_choice.addItem("强脑科技 Revo 2","revo2")
        self.model_choice.addItem("宇树橡胶手","rubber")
        self.model_choice.setCurrentIndex(int(prefs.value("view/hand","revo2")=="rubber"))
        def apply_choice():
            model=self.model_choice.currentData()
            prefs.setValue("view/hand",model)
            r.twin.set_model(model=="revo2")
        self.model_choice.currentIndexChanged.connect(apply_choice)
        if self.model_choice.currentIndex():apply_choice()
        middle.addWidget(self.model_choice)
        note=QLabel("左右手同步切换，仅改变三维显示。实机控制与抓取碰撞模型保持不变。")
        note.setWordWrap(True)
        note.setObjectName("muted")
        middle.addWidget(note)
        section("仿真场景")
        self.sim_scene=QComboBox()
        self.sim_scene.setAccessibleName("仿真场景")
        self.sim_scene.addItems(["有桌子 · 桌面抓取","无桌子 · 自由调试"])
        self.sim_scene.setCurrentIndex(int(not w.agent.with_table))
        def change_scene(index):
            if not w.agent.change_scene(index==0):
                self.sim_scene.blockSignals(True)
                self.sim_scene.setCurrentIndex(int(not w.agent.with_table))
                self.sim_scene.blockSignals(False)
        self.sim_scene.currentIndexChanged.connect(change_scene)
        middle.addWidget(self.sim_scene)
        scene_note=QLabel("无桌模式移除桌子、果篮和可乐罐，保留关节限位与自碰撞检查。切换会重置仿真。")
        scene_note.setWordWrap(True)
        scene_note.setObjectName("muted")
        middle.addWidget(scene_note)
        section("手机连接 · 第三视角")
        from phone_view import PhoneSettings
        self.phone_settings = PhoneSettings(r.phone)
        middle.addWidget(self.phone_settings)
        middle.addStretch()

        right = card(row, "安全与控制")
        right.setSpacing(16)
        for label, value in [
            ("下肢  0 – 11", "只读"),
            ("上身  12 – 28", "rt/arm_sdk"),
            ("单步角度", "±28.6°"),
            ("规划速度", "0.4 rad/s"),
            ("实测速度保护", "1.5 rad/s"),
            ("过程跟踪 / 最终到位", "0.15 / 0.06 rad"),
        ]:
            pair = QHBoxLayout()
            pair.setContentsMargins(0, 6, 0, 6)
            pair.addWidget(QLabel(label), 1)
            v = QLabel(value)
            if label in ("单步角度", "实测速度保护", "过程跟踪 / 最终到位"):
                v.setObjectName("warning")
            v.setStyleSheet("padding:5px 0")
            pair.addWidget(v)
            right.addLayout(pair)
        limits=QLabel("实际限制以 Orin 服务为准。")
        limits.setWordWrap(True)
        limits.setObjectName("warning")
        right.addWidget(limits)
        desc = QLabel("上方为设计基线。保持和缓慢释放在关节调试页操作。")
        desc.setWordWrap(True)
        desc.setObjectName("muted")
        right.addWidget(desc)
        self.connection.setObjectName("muted")
        right.addStretch()

        self.w = w

    def query_fsm_now(self, w):
        r = w.real
        r.last_fsm = None
        fid = r.probe_fsm_id()
        if fid is None:
            self.mode_box.setText(self.mode_box.text() + "\n本次未读到 FSM（请确认 Orin 已开启 loco 且未占用）。")
        else:
            self.refresh(r, w.pages.currentIndex() == 1)

    def refresh(self, r, live):
        r.walk_permission.setEnabled(live)
        self.walk_note.setText(("仅适用于真机。切换到真机 G1 后可设置。" if not live else
            "已关闭，手动与 AI 短步均不可用。" if not r.walk_allowed else
            "已允许，等待连接真机。" if not r.online else
            "已允许，Orin 行走服务尚未开启。" if not r.st.get("loco_enabled") else
            "已允许手动短步。AI 行走需在行走页单独授权。"))
        for field in (r.host, r.secret):
            field.setEnabled(live and not r.active)
        r.connectbtn.setEnabled(live and not r.active and not r.running)
        self.connection.setText(
            (r.banner() + "   ·   " + r.result.text())
            if live
            else "当前为仿真。切换到真机 G1 后可手动连接。"
        )
        for key, state in self.indicators.items():
            available = live and r.online and bool(r.st.get(key) or (key=="hands" and r.sdk_live.frames))
            text = (
                "有数据" if available else "无数据" if r.online and live else "未连接"
            )
            if state.text() != text:
                state.setText(text)
                colors = (
                    "background:#e4f8ed;color:#087148"
                    if available
                    else "background:#f2f2f5;color:#73737d"
                )
                state.setStyleSheet(colors + ";border-radius:12px")
        self.fsm_btn.setEnabled(bool(live and r.online and r.st.get("loco_enabled") and not r.running and not r.st.get("busy")))
        if not live:
            self.mode_box.setText("工作模式：纯仿真\n整机权限：—\n底层 FSM：—\n灵巧手：仿真模型")
        elif not r.online:
            self.mode_box.setText("工作模式：真机 G1（未连接）\n整机权限：—\n底层 FSM：—\n灵巧手：等待连接")
        else:
            flags = [n for k, n in (("arm_enabled","手臂"),("hand_enabled","手部"),("loco_enabled","短步"))
                     if r.st.get(k) and (k!="loco_enabled" or r.walk_allowed)]
            perm = "已锁停" if r.st.get("latched") else ("保持中" if r.at_hold else "执行中") if r.running else ("、".join(flags)+"已启用" if flags else "整机只读")
            fid = (r.st.get("body") or {}).get("fsm_id")
            if fid is None:
                fid = getattr(r, "last_fsm", None)
            fsm_txt = ("FSM 501（常规运控 · 可迈步抗扰）" if fid==501 else
                       f"FSM {fid}（非 501 · 原地站立不迈步，注意吊绳）" if fid is not None else
                       "未回读（可点击右上角读取，需开启 loco）")
            hand_txt = r.hand_feed.text() if hasattr(r, "hand_feed") and r.hand_feed.text() else ("机载服务" if r.st.get("hand_enabled") else "独立通道未连接")
            self.mode_box.setText(f"工作模式：真机 G1\n整机权限：{perm}\n底层状态：{fsm_txt}\n灵巧手：{hand_txt}")
        self.sensors.setText(
            "\n\n".join(
                n + "      " + ("有数据" if live and r.online and (r.st.get(k) or (k=="hands" and r.sdk_live.frames)) else "—")
                for n, k in [
                    ("G1  ·  29 轴", "body"),
                    ("D435i  ·  RGB-D", "camera"),
                    ("MID-360  ·  雷达", "lidar"),
                    ("Revo2  ·  灵巧手", "hands"),
                ]
            )
        )


from PyQt5.QtWidgets import QStyledItemDelegate, QStyle, QStackedWidget, QButtonGroup, QToolTip
from PyQt5.QtCore import QRect, QPoint
from PyQt5.QtGui import QFont

def tone(status):
    if status in ("已完成","已到位","已释放","已停稳","已保持","完成"):
        return "#057452","#e6f6ee"
    if any(x in status for x in ("异常","失败","碰撞","未完成","不完整","超时","中断","未到位")):
        return "#ba2936","#ffedef"
    return "#80500f","#fff3df"


class RunDelegate(QStyledItemDelegate):
    def paint(self,p,opt,index):
        p.save()
        p.setRenderHint(QPainter.Antialiasing)
        r=opt.rect.adjusted(1,3,-3,-3)
        p.setClipRect(r)
        title,meta,status=index.data(Qt.UserRole)
        selected=bool(opt.state & QStyle.State_Selected)
        p.setPen(QColor("#a7caff" if selected else "#e6ebf2"))
        p.setBrush(QColor("#edf5ff" if selected else "#f6f9fd" if opt.state & QStyle.State_MouseOver else "#ffffff"))
        p.drawRoundedRect(r.adjusted(1,1,-1,-1),10,10)
        f=QFont("Microsoft YaHei UI")
        f.setPixelSize(12)
        p.setFont(f)
        fg,bg=tone(status)
        width=p.fontMetrics().horizontalAdvance(status)+18
        badge=QRect(r.right()-width-12,r.top()+11,width,23)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(bg))
        p.drawRoundedRect(badge,6,6)
        p.setPen(QColor(fg))
        p.drawText(badge,Qt.AlignCenter,status)
        p.setPen(QColor("#546a83"))
        p.drawText(r.adjusted(14,34,-9,-5),Qt.AlignVCenter,p.fontMetrics().elidedText(meta,Qt.ElideRight,r.width()-24))
        f.setPixelSize(14)
        f.setBold(True)
        p.setFont(f)
        p.setPen(QColor("#095eb9" if selected else "#182d47"))
        p.drawText(r.adjusted(14,6,-width-19,-29),Qt.AlignVCenter,p.fontMetrics().elidedText(title,Qt.ElideRight,r.width()-width-36))
        p.restore()


def seek_feedback(fp,stamp):
    """Skip earlier samples in chronological bridge logs without loading their payloads."""
    if stamp is None:return
    lo,hi=0,fp.seek(0,2)
    while hi-lo>262144:
        mid=(lo+hi)//2
        fp.seek(mid)
        fp.readline(65536)
        line=fp.readline(65536)
        if not line.startswith(b'{"event":"feedback"'):
            hi=mid
            continue
        try:
            current=json.loads(line)["stamp"]
        except (ValueError,KeyError):
            hi=mid
            continue
        if current<stamp-.1:lo=fp.tell()
        else:hi=mid
    fp.seek(lo)


class DeltaDelegate(QStyledItemDelegate):
    """Signed change from the initial reading, on one scale for this execution."""
    def paint(self,p,opt,index):
        super().paint(p,opt,index)
        data=index.data(Qt.UserRole)
        if not data:return
        diff,limit=data
        p.save()
        p.setRenderHint(QPainter.Antialiasing)
        box=opt.rect.adjusted(7,0,-7,0)
        center=box.left()+(box.width()-69)/2
        y=box.center().y()
        width=(box.width()-69)*.48
        p.setPen(QPen(QColor("#dce5ef"),2))
        p.drawLine(QPointF(center-width,y),QPointF(center+width,y))
        p.setPen(QPen(QColor("#9cacc2"),1))
        p.drawLine(QPointF(center,y-7),QPointF(center,y+7))
        if diff:
            p.setPen(QPen(QColor("#3477dc" if diff>0 else "#148576"),6,Qt.SolidLine,Qt.RoundCap))
            p.drawLine(QPointF(center,y),QPointF(center+width*diff/limit,y))
        p.setPen(QColor("#253d55"))
        p.drawText(box,Qt.AlignRight|Qt.AlignVCenter,f"{diff:+.2f}°")
        p.restore()


class Plot(QWidget):
    suffix="°"
    points = []
    marker = None
    def mouseMoveEvent(self,event):
        if not self.points:return
        frac=max(0,min(1,(event.x()-69)/max(1,self.width()-109)))
        t=self.points[0][0]+frac*(self.points[-1][0]-self.points[0][0])
        at,x,y=min(self.points,key=lambda pt:abs(pt[0]-t))
        self.marker=at
        self.update()
        QToolTip.showText(event.globalPos(),f"{at:.2f} s    目标 {x:.2f}{self.suffix}    反馈 {y:.2f}{self.suffix}",self)

    def leaveEvent(self,event):
        self.marker=getattr(self,"phase_time",None)
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        font=QFont("Microsoft YaHei UI")
        font.setPixelSize(12)
        p.setFont(font)
        rect = self.rect().adjusted(69, 20, -40, -35)
        if not self.points:
            p.setPen(QColor("#e5e5ea"))
            p.setBrush(QColor("#fafafa"))
            p.drawRoundedRect(rect, 12, 12)
            p.setPen(QColor("#6e6e73"))
            p.drawText(rect, Qt.AlignCenter, "该记录没有连续采样数据")
            return
        vals = [v for t, x, y in self.points for v in [x, y]]
        lo, hi = min(vals) - 0.5, max(vals) + 0.5
        start, end = self.points[0][0], self.points[-1][0]
        span = max(0.001, end - start)
        for i in range(6):
            y = rect.top() + rect.height() * i / 5
            x = rect.left() + rect.width() * i / 5
            p.setPen(QPen(QColor("#e6eaf0"), 1, Qt.DashLine))
            p.drawLine(QPointF(rect.left(), y), QPointF(rect.right(), y))
            p.drawLine(QPointF(x, rect.top()), QPointF(x, rect.bottom()))
            p.setPen(QColor("#6e6e73"))
            p.drawText(3, int(y) + 5, f"{hi-(hi-lo)*i/5:.1f}{self.suffix}")
            p.drawText(QRectF(x-36,rect.bottom()+7,72,22),Qt.AlignCenter,f"{start+span*i/5:.2f} s")
        for j, color in [(2, "#129879"), (1, "#246ad9")]:
            pts = [
                QPointF(
                    rect.left() + rect.width() * (v[0] - start) / span,
                    rect.bottom() - rect.height() * (v[j] - lo) / (hi - lo),
                )
                for v in self.points
            ]
            if j == 2 and len(pts) > 1:
                fill_poly = QPolygonF(
                    [QPointF(pts[0].x(), rect.bottom())] + pts + [QPointF(pts[-1].x(), rect.bottom())]
                )
                grad = QLinearGradient(0, rect.top(), 0, rect.bottom())
                grad.setColorAt(0, QColor(27, 159, 102, 42))
                grad.setColorAt(1, QColor(27, 159, 102, 0))
                p.setPen(Qt.NoPen)
                p.setBrush(QBrush(grad))
                p.drawPolygon(fill_poly)
            p.setPen(QPen(QColor(color), 1.65 if j==1 else 2.6, Qt.DashLine if j == 1 else Qt.SolidLine))
            p.setBrush(Qt.NoBrush)
            poly = QPolygonF(pts)
            p.drawPolyline(poly)
            if len(poly) == 1:
                p.setBrush(QColor(color))
                p.drawEllipse(poly[0], 3.5, 3.5)
        if self.marker is not None:
            t,x,y=min(self.points,key=lambda v:abs(v[0]-self.marker))
            xx=rect.left()+rect.width()*(t-start)/span
            p.setPen(QPen(QColor("#486b9a"),1,Qt.DashLine))
            p.drawLine(QPointF(xx,rect.top()),QPointF(xx,rect.bottom()))
            p.setBrush(QColor("#087d60"))
            p.setPen(QPen(Qt.white,1.5))
            p.drawEllipse(QPointF(xx,rect.bottom()-rect.height()*(y-lo)/(hi-lo)),5,5)


class Records(QWidget):
    def __init__(self):
        super().__init__()
        self.trace = []
        self.live=False
        self.records=[]
        self.entries=[]
        self.setStyleSheet("""
            QLabel {font:14px 'Microsoft YaHei UI';color:#243952}
            QLabel#muted {font-size:13px;color:#5b7089}
            QLabel#head {font:bold 16px 'Microsoft YaHei UI';color:#172b45}
            QTableWidget {font:14px 'Microsoft YaHei UI';background:white;alternate-background-color:#f7f9fc;border:none;selection-background-color:#e6f1ff;selection-color:#094c98}
            QTableWidget::item {padding:5px}
            QHeaderView::section {background:#eef3fa;color:#48617c;font:13px 'Microsoft YaHei UI';padding:5px;border:0}
            QListWidget {border:none;background:white;outline:0}
            QLineEdit,QComboBox {background:white;border:1px solid #d7e0ec;padding:6px 9px}
        """)
        row=QHBoxLayout(self)
        row.setContentsMargins(16,14,16,14)
        row.setSpacing(14)
        left=card(row,"执行记录",26)
        left.parentWidget().setMinimumWidth(284)
        left.parentWidget().setMaximumWidth(435)
        left.setContentsMargins(16,16,16,12)
        top=QHBoxLayout()
        top.addWidget(left.takeAt(0).widget())
        self.filter=QLabel(objectName="muted")
        top.addWidget(self.filter,1)
        decorate(button(top,"刷新",self.reload,"quiet"),"reset")
        left.addLayout(top)
        self.search=QLineEdit()
        self.search.setClearButtonEnabled(True)
        self.search.setPlaceholderText("搜索动作、关节、场景或日期")
        left.addWidget(self.search)
        filters=QHBoxLayout()
        self.category=QComboBox()
        self.outcome=QComboBox()
        self.outcome.addItems(["全部结果","成功","异常","其他"])
        filters.addWidget(self.category,1)
        filters.addWidget(self.outcome)
        left.addLayout(filters)
        self.files=QListWidget()
        self.files.setItemDelegate(RunDelegate(self.files))
        self.files.setMouseTracking(True)
        self.files.setVerticalScrollMode(QAbstractItemView.ScrollPerPixel)
        self.files.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        left.addWidget(self.files,1)
        right=card(row,"执行详情",74)
        right.takeAt(0).widget().deleteLater()
        right.setSpacing(10)
        heading=QHBoxLayout()
        self.title=QLabel()
        self.title.setTextFormat(Qt.PlainText)
        self.title.setStyleSheet("font:bold 21px 'Microsoft YaHei UI';color:#102944")
        self.title.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Preferred)
        heading.addWidget(self.title,1)
        self.state=QLabel()
        heading.addWidget(self.state)
        self.exportbtn=decorate(button(heading,"导出 JSON",self.export),"download")
        right.addLayout(heading)
        self.meta=QLabel(objectName="muted")
        self.meta.setWordWrap(True)
        right.addWidget(self.meta)
        self.summary=QLabel()
        self.summary.setTextFormat(Qt.PlainText)
        self.summary.setWordWrap(True)
        self.summary.setMaximumHeight(68)
        right.addWidget(self.summary)
        line=QFrame()
        line.setFixedHeight(1)
        line.setStyleSheet("background:#e3eaf2")
        right.addWidget(line)
        body=QHBoxLayout()
        body.setSpacing(18)
        right.addLayout(body,1)
        self.rail=QWidget()
        self.rail.setFixedWidth(176)
        rail=QVBoxLayout(self.rail)
        rail.setContentsMargins(0,6,0,0)
        rail.addWidget(QLabel("执行过程",objectName="head"))
        self.timeline=QListWidget()
        self.timeline.setVerticalScrollMode(QAbstractItemView.ScrollPerPixel)
        self.timeline.setStyleSheet("QListWidget{font:13px 'Microsoft YaHei UI'} QListWidget::item {padding:9px 4px;border-radius:6px;color:#415975} QListWidget::item:selected{background:#eaf3ff;color:#0862c3} QListWidget::item:hover:!selected{background:#f4f7fc}")
        self.timeline.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        rail.addWidget(self.timeline,1)
        body.addWidget(self.rail)
        main=QVBoxLayout()
        main.setSpacing(12)
        body.addLayout(main,1)
        bar=QHBoxLayout()
        main.addLayout(bar)
        self.tabs=QButtonGroup(self)
        for n,label in enumerate(("关节轨迹","关节明细")):
            b=button(bar,label,lambda _,i=n:self.view(i),"segment")
            b.setCheckable(True)
            b.setStyleSheet("QPushButton#segment {padding:7px 10px;font-size:14px} QPushButton#segment:checked{color:#0961c2;background:#eaf3ff;border-color:#dceafa;font-weight:bold}")
            self.tabs.addButton(b,n)
        bar.addStretch()
        self.axis=QComboBox()
        self.axis.setMinimumWidth(120)
        bar.addWidget(self.axis)
        self.pages=QStackedWidget()
        main.addWidget(self.pages,1)
        chart=QWidget()
        chartcol=QVBoxLayout(chart)
        chartcol.setContentsMargins(0,0,0,0)
        chartcol.setSpacing(14)
        measures=QHBoxLayout()
        self.values=[]
        for name in ("起始反馈","末次目标","末次反馈","末次偏差"):
            cell=QFrame()
            cell.setStyleSheet("QFrame{background:#f3f6fa;border-radius:9px}")
            box=QVBoxLayout(cell)
            box.setContentsMargins(10,10,8,10)
            box.addWidget(QLabel(name,objectName="muted"))
            value=QLabel()
            value.setStyleSheet("font:bold 17px 'Microsoft YaHei UI';color:#173451")
            self.values.append(value)
            box.addWidget(value)
            measures.addWidget(cell,1)
        chartcol.addLayout(measures)
        self.legend=QLabel()
        chartcol.addWidget(self.legend)
        self.plot=Plot()
        self.plot.setMouseTracking(True)
        self.plot.setMinimumHeight(170)
        chartcol.addWidget(self.plot,1)
        self.pages.addWidget(chart)
        self.stats=QTableWidget(0,6)
        self.stats.setItemDelegateForColumn(5,DeltaDelegate(self.stats))
        self.stats.setHorizontalHeaderLabels(["关节","起始反馈","末次目标","末次反馈","末次偏差","角度变化"])
        self.stats.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.stats.verticalHeader().hide()
        self.stats.horizontalHeader().setFixedHeight(36)
        self.stats.verticalHeader().setDefaultSectionSize(36)
        self.stats.horizontalHeader().setDefaultAlignment(Qt.AlignLeft|Qt.AlignVCenter)
        self.stats.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.stats.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.stats.setSelectionMode(QAbstractItemView.SingleSelection)
        self.stats.setShowGrid(False)
        self.stats.setAlternatingRowColors(True)
        self.pages.addWidget(self.stats)
        self.empty=QLabel(objectName="muted")
        self.empty.setAlignment(Qt.AlignCenter)
        self.empty.setWordWrap(True)
        self.pages.addWidget(self.empty)
        self.files.currentRowChanged.connect(self.select)
        self.axis.currentIndexChanged.connect(self.draw)
        self.stats.cellDoubleClicked.connect(self.open_axis)
        self.timeline.currentRowChanged.connect(self.phase)
        self.category.currentIndexChanged.connect(self.apply_filter)
        self.outcome.currentIndexChanged.connect(self.apply_filter)
        self.search.textChanged.connect(self.apply_filter)

    def fit_table(self):
        self.stats.setColumnHidden(5,not getattr(self,"has_delta",False) or self.width()<1450)
        self.rail.setFixedWidth(157 if self.width()<1250 else 184)

    def resizeEvent(self,event):
        super().resizeEvent(event)
        if hasattr(self,"stats"):self.fit_table()

    def open_axis(self,i,*_):
        idx=self.axis.findData(self.stats.item(i,0).text())
        if idx>=0:
            self.axis.setCurrentIndex(idx)
            self.view(0)

    def view(self,index):
        self.pages.setCurrentIndex(index)
        self.axis.setVisible(index==0)
        if index<2:self.tabs.button(index).setChecked(True)

    def phase(self,index):
        item=self.timeline.item(index)
        self.plot.phase_time=self.plot.marker=item.data(Qt.UserRole) if item else None
        self.plot.update()

    def begin_move(self,loop):
        import numpy as np
        active=np.flatnonzero(abs(loop.goal-loop.start)>1e-7)
        self.move_axes={NAMES[15+i]:int(i) for i in active}
        if not self.move_axes:
            self.move_axes={NAMES[j+15]:j for j in range(14)}
        title="回位并释放" if loop.releasing else "、".join(list(self.move_axes)[:2])
        if len(active)==1 and not loop.releasing:
            i=active[0]
            title+=f" {math.degrees(loop.goal[i]-loop.start[i]):+.1f}°"
        elif len(active)>2 and not loop.releasing:title+=f" 等 {len(active)} 轴"
        self.move_path=BASE/"sim_moves"/datetime.now().strftime("%Y%m%d-%H%M%S-%f.json")
        self.move_data=dict(title=title,detail="有桌模式" if loop.a.with_table else "无桌模式",
                            unit="°",rows={name:[] for name in self.move_axes})
        self.move_sample(loop)

    def move_sample(self,loop,paused=False):
        if not getattr(self,"move_data",None):return
        data=self.move_data
        for name,i in self.move_axes.items():
            pts=data["rows"][name]
            if not pts or pts[-1][0]!=round(loop.elapsed,3):
                pts.append([round(loop.elapsed,3),math.degrees(loop.a.ref[i]),math.degrees(loop.a.d.qpos[i])])
        if loop.phase=="moving" and not paused:return
        status="已暂停" if paused else "碰撞" if loop.a.collisions else "未到位" if loop.phase=="end" else "已释放" if loop.releasing else "已到位"
        data.update(status=status,duration=round(loop.elapsed,3))
        try:
            self.move_path.parent.mkdir(exist_ok=True,parents=True)
            self.move_path.write_text(json.dumps(data,ensure_ascii=False),encoding="utf8")
        except OSError as exc:
            import logging
            logging.warning("仿真动作记录未保存 %s",exc)

    def sample(self, a):
        if a.d.time < 0.015:
            self.trace = []
        if round(a.d.time * 100) % 4 == 0 or a.phase >= 9:
            self.trace.append(
                [
                    round(a.d.time, 3),
                    *[round(math.degrees(x), 3) for x in (*a.ref, *a.d.qpos[:14])],
                ]
            )
        if a.phase >= 9:
            folder = BASE / "agent_runs"
            try:
                folder.mkdir(exist_ok=True, parents=True)
                (
                    folder
                    / (
                        time.strftime("%Y%m%d-%H%M%S-")
                        + str(time.time_ns() % 1000000)
                        + ".json"
                    )
                ).write_text(
                    json.dumps(
                        dict(
                            seed=a.seed,
                            result=a.reason,
                            events=a.events,
                            trace=self.trace,
                        ),
                        ensure_ascii=False,
                    ),
                    encoding="utf8",
                )
            except OSError as exc:
                self.summary.setText(str(exc))

    def reload(self,*_,live=None):
        if live is not None and self.live!=live or not self.category.count():
            self.live=bool(live)
            self.category.blockSignals(True)
            self.category.clear()
            self.category.addItems(["全部执行","灵巧手","手臂","行走","旧版预演反馈"] if self.live else ["全部执行","桌面抓取","AI 动作","手动调试"])
            self.category.blockSignals(False)
            self.outcome.setCurrentIndex(0)
            self.search.clear()
        self.entries=[]
        def add(path,kind,title,status,stamp,**extra):
            self.entries.append(dict(path=path,kind=kind,title=title,status=status,stamp=stamp,**extra))
        if self.live:
            for f in (BASE/"executions").glob("*.json"):
                try:
                    o=json.loads(f.read_text(encoding="utf8"))
                    add(f,o['kind'],o['title'],o['status'],f.stem[:15],duration=o['duration'],axes=list(o.get('rows',{})),unit=o['unit'],detail=o.get('detail',''),task_id=o.get('task_id'),round=o.get('round'))
                except (ValueError,OSError,KeyError,TypeError):continue
            for f in (BASE/"feedback").glob("*.csv"):
                try:
                    with f.open(encoding="utf-8-sig") as fp:
                        joint=int(next(csv.DictReader(fp))["joint"])
                    add(f,"旧版预演反馈",NAMES[joint]+" 等 · 预演反馈","执行未核实",f.stem[:15])
                except (OSError,StopIteration,ValueError,KeyError,IndexError):continue
            self.load_tasks()
        else:
            for f in (BASE/"agent_runs").glob("*.json"):
                try:
                    o=json.loads(f.read_text(encoding="utf8"))
                    events=o.get("events",[])
                    end=events[-1][0] if events else None
                    status={9:"已完成",10:"未完成"}.get(end,"未核实")
                    trace=o.get("trace",[])
                    add(f,"桌面抓取","可乐罐入篮",status,f.stem[:15],seed=o["seed"],detail=o.get("result",""),
                        duration=trace[-1][0] if trace else None,axes=NAMES[15:29])
                except (ValueError,TypeError,KeyError,OSError,IndexError):
                    add(f,"桌面抓取","桌面抓取","记录不完整",f.stem[:15])
            for f in (BASE/"sim_moves").glob("*.json"):
                try:
                    o=json.loads(f.read_text(encoding="utf8"))
                    add(f,"手动调试",o["title"],o["status"],f.stem[:15],duration=o["duration"],detail=o.get("detail",""),axes=list(o["rows"]))
                except (ValueError,TypeError,KeyError,OSError):continue
            self.load_sim_tasks()
        self.entries.sort(key=lambda e:(e["stamp"],e["path"].name,e.get("round") or 0),reverse=True)
        self.apply_filter()

    def load_sim_tasks(self):
        for f in (BASE/"agent_runs").glob("*-sim-*/events.jsonl"):
            obs={}
            task=""
            runs={}
            try:
                with f.open(encoding="utf8") as stream:
                    for line in stream:
                        e=json.loads(line)
                        n=e.get("round")
                        if e["event"]=="task":task=e.get("instruction","")
                        if e["event"]=="observation":obs[n]=e.get("q_rad",[])[-14:]
                        if e["event"]!="execution":continue
                        status=e.get("status")
                        now=datetime.fromisoformat(e["time"])
                        if status=="started":
                            start=obs.get(n,[])
                            targets=[]
                            for k,v in enumerate(e.get("target_rad",[])[:14]):
                                a=start[k] if k<len(start) else None
                                if a is None or abs(v-a)>1e-6:
                                    targets.append([NAMES[k+15],None if a is None else math.degrees(a),math.degrees(v),None,k])
                            item=dict(path=f,kind="AI 动作",title=task or "双臂调试",stamp=now.strftime("%Y%m%d-%H%M%S"),
                                      round=n,targets=targets,status="已请求",events=[e])
                            runs[n]=item,now
                            self.entries.append(item)
                        elif n in runs:
                            item,began=runs[n]
                            item["events"].append(e)
                            item["status"]={"holding":"已到位","released":"已释放","not_settled":"未到位","collision":"碰撞","paused":"已暂停"}.get(status,status)
                            item["duration"]=(now-began).total_seconds()
                            item["detail"]=e.get("detail","")
                            actual=e.get("actual_rad",[])
                            for t in item["targets"]:
                                if t[4]<len(actual):t[3]=math.degrees(actual[t[4]])
            except (ValueError,TypeError,KeyError,OSError,IndexError):continue

    def load_tasks(self):
        # Older agent sessions have execution events, not one CSV per motion.
        for f in (BASE/'agent_runs').glob('*-live-*/events.jsonl'):
            current=None
            instruction=''
            links={}
            try:
                with f.open(encoding='utf8') as fp:
                    for line in fp:
                        if not any(x in line for x in ('"event": "execution"','"event": "task"','"event": "trace_link"')):continue
                        e=json.loads(line)
                        if e['event']=='task':
                            instruction=e.get('instruction','')
                            continue
                        if e['event']=='trace_link':
                            links[e['round']]=e
                            continue
                        status=e.get('status')
                        if status not in ('sent','walk_requested','holding','released','walk_settled','ended','error'):continue
                        now=datetime.fromisoformat(e['time'])
                        if status in ('sent','walk_requested'):
                            current=None
                            kind='行走' if status=='walk_requested' else '手臂'
                            title='短步 · '+dict(left='左转',right='右转',forward='前进',backward='后退').get(e.get('direction'),'行走')
                            targets=[]
                            if kind=='手臂':
                                for j,(a,b) in enumerate(zip(e.get('start_rad',[]),e.get('target_rad',[]))):
                                    if abs(b-a)>1e-6:targets.append([NAMES[j+12],math.degrees(a),math.degrees(b),None,j+12])
                                title='、'.join(x[0] for x in targets[:2]) or '手臂动作'
                                if len(targets)>2:title+=f' 等 {len(targets)} 轴'
                            stamp=now.strftime('%Y%m%d-%H%M%S')
                            if any(r.get('task_id')==f.parent.name and r.get('round')==e.get('round') for r in self.entries):continue
                            current=dict(path=f,kind=kind,title=title,status='已请求',stamp=stamp,detail=instruction,targets=targets,events=[e])
                            current['link']=links.get(e['round'])
                            self.entries.append(current)
                            began=now
                        elif current:
                            current['events'].append(e)
                            current['duration']=round((now-began).total_seconds(),2)
                            current['status']={'holding':'已到位','released':'已释放','walk_settled':'已停稳','ended':'已结束','error':'异常'}.get(status,current['status'])
                            if status=='holding' and e.get('q_rad'):
                                for t in current['targets']:t[3]=math.degrees(e['q_rad'][t[4]])
                            if status in ('released','walk_settled','ended','error'):current=None
            except (OSError,ValueError,IndexError,TypeError,KeyError):continue

    def apply_filter(self,*_):
        key=self.category.currentText()
        query=self.search.text().strip().lower()
        old=self.files.currentRow()
        previous=self.records[old] if 0<=old<len(self.records) else None
        self.files.blockSignals(True)
        self.files.clear()
        self.records=[]
        selected=0
        for e in self.entries:
            if key=='全部执行' and e['kind']=='旧版预演反馈':continue
            if key!='全部执行' and e['kind']!=key:continue
            outcome={"#057452":1,"#ba2936":2}.get(tone(e["status"])[0],3)
            if self.outcome.currentIndex() not in (0,outcome):continue
            try:when=datetime.strptime(e['stamp'],'%Y%m%d-%H%M%S').strftime('%Y-%m-%d  %H:%M:%S')
            except ValueError:when=e['stamp']
            title=e["title"]
            if e.get("round") is not None:title+=f" · 第 {e['round']} 轮"
            if e.get("seed") is not None:title+=f" · 场景 {e['seed']}"
            meta=when[5:].replace("-","/")+"  ·  "+e["kind"]
            if e.get('duration') is not None:meta+=f"   ·   {e['duration']:.2f} s"
            axes=e.get("axes",[]) or [t[0] for t in e.get("targets",[])]
            match=" ".join([title,meta,e["status"],str(e.get("detail","")),when,e["stamp"],*axes])
            if query not in match.lower():continue
            if previous and previous["path"]==e["path"] and previous["stamp"]==e["stamp"] and previous.get("round")==e.get("round"):selected=len(self.records)
            self.records.append(e)
            it=QListWidgetItem()
            it.setData(Qt.UserRole,(title,meta,e["status"]))
            it.setData(Qt.AccessibleTextRole,title+" "+meta+" "+e["status"])
            it.setSizeHint(QSize(0,72))
            it.setToolTip(title+"  "+when)
            self.files.addItem(it)
        self.files.blockSignals(False)
        self.filter.setText(f"{'真机' if self.live else '仿真'} · {len(self.records)} 条")
        if self.records:self.files.setCurrentRow(selected)
        else:self.select(-1)

    def select(self,i):
        self.rows={}
        self.axis.blockSignals(True)
        self.axis.clear()
        self.stats.setRowCount(0)
        e=self.records[i] if 0<=i<len(self.records) else {}
        self.title.setText(e.get("title","没有匹配记录"))
        self.title.setToolTip("")
        self.unit=e.get('unit','°')
        self.plot.suffix='°' if self.unit=='°' else ''
        self.payload={}
        msg=''
        when=e.get('stamp','')
        if e:
            f=e['path']
            try:
                when=datetime.strptime(e['stamp'],'%Y%m%d-%H%M%S').strftime('%Y-%m-%d  %H:%M:%S')
                if e.get('detail'):msg+='\n'+str(e['detail'])[:220]
                if 'events' in e:
                    self.payload={"events":e["events"],"targets":e["targets"],"title":e["title"],"status":e["status"],"unit":self.unit}
                    link=e.get('link') or {}
                    tid=link.get('trace_id','')
                    trace=f.parent/('arm-'+tid+'.jsonl')
                    if len(tid)==32 and tid.isalnum() and trace.is_file() and e['targets']:
                        start=link.get('stamp')
                        with trace.open("rb") as fp:
                            seek_feedback(fp,start)
                            while True:
                                line=fp.readline(65536)
                                if not line:break
                                if line.startswith(b'{"event":"post_release"'):break
                                if len(line)==65536 and not line.endswith(b"\n"):
                                    while line and not line.endswith(b"\n"):line=fp.readline(65536)
                                    continue
                                if b'"feedback"' not in line:continue
                                item=json.loads(line)
                                if item.get('event')!='feedback':continue
                                if start is None:start=item['stamp']
                                t=item['stamp']-start
                                if t<-.01:continue
                                if e.get('duration') and t>e['duration']+.15:break
                                for name,_,_,_,idx in e['targets']:
                                    j=idx-12
                                    self.rows.setdefault(name,[]).append([max(0,t),math.degrees(item['cmd_rad'][j]),math.degrees(item['actual_rad'][j])])
                        self.payload['axes']=self.rows
                    if e['targets'] and not self.rows:msg+='\n仅保留关键时刻的数值，无连续轨迹。'
                elif f.suffix=='.csv':
                    with f.open(encoding='utf-8-sig') as fp:
                        for v in csv.DictReader(fp):
                            pt=[float(v[k]) for k in ('elapsed_s','preview_deg','actual_deg')]
                            if all(map(math.isfinite,pt)):self.rows.setdefault(NAMES[int(v['joint'])],[]).append(pt)
                    msg+='\n旧文件从预演开始采样，不能据此认定已执行。'
                else:
                    o=json.loads(f.read_text(encoding='utf8'))
                    self.payload=o
                    if 'trace' in o:
                        for j in range(14):self.rows[NAMES[15+j]]=[[v[0],v[j+1],v[j+15]] for v in o['trace']]
                    else:
                        self.rows={k:v for k,v in o['rows'].items() if v}
                        if self.unit==' / 1000':msg+='\n归一化位置 0–1000，虚线表示目标位置。'
            except (OSError,ValueError,KeyError,IndexError,TypeError):msg='记录不完整'
        if self.payload.get('kind')=='行走':
            self.payload['events']=[dict(time=when.replace('  ','T'),status="walk_requested"),dict(time=" "*11+"+%.2f s"%e['duration'],status="walk_settled" if e['status']=='已完成' else e['status'])]
        self.state.setVisible(bool(e))
        self.exportbtn.setEnabled(bool(e))
        self.meta.setVisible(bool(e))
        if e:
            status=e['status'] if msg!="记录不完整" else msg
            fg,bg=tone(status)
            self.state.setText(status)
            self.state.setStyleSheet(f"background:{bg};color:{fg};border-radius:7px;padding:6px 12px;font-weight:bold")
            title=e['title']
            if e.get("round") is not None:title+=f" · 第 {e['round']} 轮"
            self.title.setText(self.title.fontMetrics().elidedText(title,Qt.ElideRight,max(300,self.width()*2//3-240)))
            self.title.setToolTip(title)
            meta=["真机" if self.live else "仿真",e["kind"],when]
            if e.get("seed") is not None:meta.append(f"场景 {e['seed']}")
            if e.get("duration") is not None:
                clock="事件间隔" if e["kind"]=="AI 动作" else "用时"
                meta.append(f"{clock} {e['duration']:.2f} 秒")
            self.meta.setText("     /     ".join(meta))
        self.summary.setText(msg.strip())
        self.summary.setToolTip(msg.strip())
        self.summary.setVisible(bool(msg.strip()))
        self.summary.setStyleSheet("color:#b82130" if e and tone(e["status"])[0]=="#ba2936" else "color:#425976")
        self.rows={name:[v for v in pts if isinstance(v,(list,tuple)) and len(v)==3 and all(isinstance(x,(int,float)) and math.isfinite(x) for x in v)] for name,pts in self.rows.items()}
        self.rows={name:pts for name,pts in self.rows.items() if pts}
        cols=e.get('targets') or [[name,pts[0][2],pts[-1][1],pts[-1][2]] for name,pts in self.rows.items()]
        self.stats.setRowCount(len(cols))
        self.stats.horizontalHeader().setSectionResizeMode(5,QHeaderView.Fixed)
        self.stats.setColumnWidth(5,220)
        self.has_delta=self.unit=="°" and any(t[1] is not None and t[3] is not None for t in cols)
        self.fit_table()
        limit=max([.01]+[abs(t[3]-t[1]) for t in cols if t[1] is not None and t[3] is not None])
        self.stats.setHorizontalHeaderItem(2,QTableWidgetItem("末次预演" if e.get("kind")=="旧版预演反馈" else "末次目标"))
        for row,values in enumerate(cols):
            name,a,b,c=values[:4]
            change=QTableWidgetItem()
            if self.has_delta and a is not None and c is not None:
                change.setData(Qt.UserRole,(c-a,limit))
                change.setToolTip("末次反馈减去起始反馈，各行使用相同刻度")
            else:change.setText("—")
            self.stats.setItem(row,5,change)
            for j,x in enumerate((name,a,b,c,None if b is None or c is None else abs(b-c))):
                txt=str(x) if j==0 else '—' if x is None else self.format_value(x)
                item=QTableWidgetItem(txt)
                if name in self.rows:item.setToolTip("双击查看该关节轨迹")
                self.stats.setItem(row,j,item)
        self.stats.setToolTip("双击有连续数据的关节查看轨迹")
        for name in self.rows:self.axis.addItem(name,name)
        self.axis.blockSignals(False)
        self.timeline.clear()
        self.phase(-1)
        self.values[1].parentWidget().layout().itemAt(0).widget().setText("末次预演" if e.get("kind")=="旧版预演反馈" else "末次目标")
        from agent.bimanual import STAGES
        labels={'started':'开始执行','walk_requested':'发出短步请求','walk_settled':'停步并确认站稳','sent':'已下发动作','holding':'到位保持','released':'释放控制权','ended':'动作结束','error':'执行异常','collision':'碰撞','not_settled':'未到位','paused':'暂停'}
        for ev in self.payload.get('events',[]):
            elapsed=None
            if isinstance(ev,list) and len(ev)==2 and isinstance(ev[0],int) and 0<=ev[0]<len(STAGES):
                name=STAGES[ev[0]]
                elapsed=ev[1]
                stamp=f"{elapsed:05.2f} s"
            elif isinstance(ev,dict):
                name=labels.get(ev.get("status"),ev.get("status",""))
                stamp=ev.get("time","")[11:19]
                if e.get("kind")=="AI 动作":
                    elapsed=(datetime.fromisoformat(ev["time"])-datetime.fromisoformat(e["events"][0]["time"])).total_seconds()
                    stamp=f"+{elapsed:.3f} s"
            else:continue
            item=QListWidgetItem(f"{stamp}    {name}")
            item.setData(Qt.UserRole,elapsed)
            item.setToolTip(item.text()+("  "+str(ev.get("error") or "") if isinstance(ev,dict) else ""))
            self.timeline.addItem(item)
        self.rail.setVisible(bool(self.timeline.count()))
        self.stats.verticalHeader().setDefaultSectionSize(49 if len(cols)<=7 else 36)
        for idx,enabled in enumerate((self.rows,cols)):
            self.tabs.button(idx).setVisible(bool(enabled))
        self.empty.setText("可调整筛选条件或清空搜索框" if not e else "该记录没有关节采样数据")
        self.view(0 if self.rows else 1 if cols else 2)
        self.draw()

    def format_value(self,x):
        return f"{x:.2f}°" if self.unit=="°" else f"{x:g}"

    def draw(self,*_):
        name=self.axis.currentData()
        pts=self.plot.points=self.rows.get(name,[])
        self.plot.marker=getattr(self.plot,"phase_time",None)
        if pts:
            for row in range(self.stats.rowCount()):
                if self.stats.item(row,0).text()==name:
                    self.stats.selectRow(row)
                    break
            for box,x in zip(self.values,(pts[0][2],pts[-1][1],pts[-1][2],abs(pts[-1][1]-pts[-1][2]))):
                box.setText(self.format_value(x))
            target="预演" if self.records[self.files.currentRow()]["kind"]=="旧版预演反馈" else "目标"
            self.legend.setText(f'<span style="color:#246ad9">┄┄ {target}</span>　　 <span style="color:#087d60">━━ 反馈</span>　　 <span style="color:#64748b">{len(pts)} 个采样点</span>')
        self.plot.update()

    def export(self):
        path,_=QFileDialog.getSaveFileName(self,'导出执行记录','execution.json','JSON (*.json)')
        if path:
            try:
                data=self.payload or dict(source=self.summary.text(),unit=self.unit,axes=self.rows)
                Path(path).write_text(json.dumps(data,ensure_ascii=False),encoding='utf8')
            except OSError as exc:QMessageBox.warning(self,'导出失败',str(exc))
