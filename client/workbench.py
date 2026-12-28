"""Local operator views. Only LabPanel owns the real transport."""

from pathlib import Path
import time, csv, json, math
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
        row = QHBoxLayout(self)
        row.setContentsMargins(21, 20, 21, 20)
        row.setSpacing(18)
        left = card(row, "连接 G1")
        left.setSpacing(14)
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
            label.setMinimumWidth(158)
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
            v.setStyleSheet(
                "color:#0066cb;background:#eef5ff;border-radius:8px;padding:5px 12px;font-weight:600"
            )
            pair.addWidget(v)
            right.addLayout(pair)
        desc = QLabel(
            "以上为设计基线，实际限制以 Orin 服务为准。\n保持与缓慢释放在关节调试页操作。"
        )
        desc.setWordWrap(True)
        desc.setObjectName("muted")
        right.addWidget(desc)
        self.connection.setObjectName("muted")
        right.addStretch()
        decorate(button(right, "模型 API 设置", lambda: w.sim.configure(1)), "spark")

    def refresh(self, r, live):
        for field in (r.host, r.secret):
            field.setEnabled(live and not r.active)
        r.connectbtn.setEnabled(live and not r.active and not r.running)
        self.connection.setText(
            (r.banner() + "   ·   " + r.result.text())
            if live
            else "当前为仿真。切换到真机 G1 后可手动连接。"
        )
        for key, state in self.indicators.items():
            available = live and r.online and bool(r.st.get(key))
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
                state.setStyleSheet(colors + ";border-radius:12px;font-size:12px")
        self.sensors.setText(
            "\n\n".join(
                n + "      " + ("有数据" if live and r.online and r.st.get(k) else "—")
                for n, k in [
                    ("G1  ·  29 轴", "body"),
                    ("D435i  ·  RGB-D", "camera"),
                    ("MID-360  ·  雷达", "lidar"),
                    ("Revo2  ·  灵巧手", "hands"),
                ]
            )
        )


class Plot(QWidget):
    points = []

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        rect = self.rect().adjusted(68, 22, -25, -48)
        if not self.points:
            p.setPen(QColor("#e5e5ea"))
            p.setBrush(QColor("#fafafa"))
            p.drawRoundedRect(rect, 12, 12)
            p.setPen(QColor("#6e6e73"))
            p.drawText(rect, Qt.AlignCenter, "选择左侧有轨迹数据的记录以查看角度曲线")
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
            p.drawText(3, int(y) + 5, f"{hi-(hi-lo)*i/5:.1f}°")
            p.drawText(int(x) - 14, rect.bottom() + 25, f"{span*i/5:.1f}s")
        for j, color in [(1, "#0071e3"), (2, "#1b9f66")]:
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
            p.setPen(QPen(QColor(color), 2.3, Qt.DashLine if j == 1 else Qt.SolidLine))
            p.setBrush(Qt.NoBrush)
            poly = QPolygonF(pts)
            p.drawPolyline(poly)
            if len(poly) == 1:
                p.setBrush(QColor(color))
                p.drawEllipse(poly[0], 3.5, 3.5)


class Records(QWidget):
    def __init__(self):
        super().__init__()
        self.trace = []
        row = QHBoxLayout(self)
        row.setContentsMargins(20, 18, 20, 18)
        left = card(row, "任务与动作历史", 2)
        self.live = False
        self.filter = QLabel("仿真抓取")
        left.addWidget(self.filter)
        self.files = QListWidget()
        left.addWidget(self.files)
        button(left, "刷新记录", self.reload)
        right = card(row, "轨迹与反馈   /   角度", 5)
        bar = QHBoxLayout()
        right.addLayout(bar)
        self.axis = QComboBox()
        bar.addWidget(self.axis)
        bar.addStretch()
        decorate(button(bar, "导出 JSON", self.export), "download")
        self.summary = QLabel()
        self.summary.setWordWrap(True)
        self.summary.setStyleSheet(
            "background:#f5f5f7;color:#383841;padding:14px;border-radius:12px"
        )
        right.addWidget(self.summary)
        right.addWidget(
            QLabel(
                '<span style="color:#1671d8">┄┄ 规划 / 预演目标</span>　　　 <span style="color:#099974">━━ 关节反馈</span>'
            )
        )
        self.plot = Plot()
        right.addWidget(self.plot, 1)
        self.files.currentRowChanged.connect(self.select)
        self.axis.currentTextChanged.connect(self.draw)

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

    def reload(self, *_, live=None):
        if live is not None:
            self.live = live
        self.filter.setText("真机反馈" if self.live else "仿真抓取")
        self.files.clear()
        paths = (BASE / "feedback").glob("*.csv") if self.live else (BASE / "agent_runs").glob("*.json")
        self.paths = []
        for path in sorted(paths, reverse=True, key=lambda p: p.name):
            kind = 1 if path.suffix == ".json" else 2
            self.paths.append(path)
            stamp = path.stem[:15]
            try:
                stamp = time.strftime(
                    "%m/%d    %H:%M:%S", time.strptime(stamp, "%Y%m%d-%H%M%S")
                )
            except ValueError:
                pass
            self.files.addItem(
                ("仿真抓取" if kind == 1 else "真机反馈") + "      " + stamp
            )
            self.files.item(self.files.count() - 1).setToolTip(path.stem)
        self.files.setCurrentRow(0)
        if not self.paths:
            self.select(-1)

    def select(self, i):
        self.rows = {}
        self.message = ""
        self.axis.clear()
        if i >= 0:
            path = self.paths[i]
            try:
                with path.open(encoding="utf-8-sig") as f:
                    if path.suffix == ".json":
                        obj = json.load(f)
                        self.message = f"场景 {obj['seed']}   ·   {obj['result']}"
                        for j in range(14):
                            self.rows[str(15 + j)] = [
                                [v[0], v[j + 1], v[j + 15]] for v in obj["trace"]
                            ]
                    else:
                        self.message = (
                            "真机记录   ·   虚线为预演目标，不代表电机逐帧指令"
                        )
                        for v in csv.DictReader(f):
                            pt = [
                                float(v[k])
                                for k in ("elapsed_s", "preview_deg", "actual_deg")
                            ]
                            if all(map(math.isfinite, pt)):
                                self.rows.setdefault(v["joint"], []).append(pt)
            except (OSError, ValueError, KeyError, IndexError, TypeError):
                self.message = "记录不完整"
                self.rows = {}
        for key in self.rows:
            name = NAMES[int(key)] if key.isdigit() and int(key) < len(NAMES) else ""
            self.axis.addItem(f"{key} 轴    {name}", key)
        self.draw()

    def draw(self, *_):
        pts = self.rows.get(self.axis.currentData(), [])
        text = self.message
        if pts:
            text += f"\n{self.axis.currentText()}      最大差值 {max(abs(x-y) for _,x,y in pts):.2f}°    时长 {pts[-1][0]-pts[0][0]:.2f} s"
        self.summary.setText(text)
        self.plot.points = pts
        self.plot.update()

    def export(self):
        if not self.rows:
            return
        path, _ = QFileDialog.getSaveFileName(
            self, "导出轨迹", "trajectory.json", "JSON (*.json)"
        )
        if path:
            try:
                Path(path).write_text(
                    json.dumps(
                        dict(
                            source=self.message,
                            columns=["elapsed_s", "target_deg", "actual_deg"],
                            axes=self.rows,
                        ),
                        ensure_ascii=False,
                    ),
                    encoding="utf8",
                )
            except OSError as e:
                QMessageBox.warning(self, "导出失败", str(e))
