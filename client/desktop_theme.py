"""Light desktop theme and original vector symbols for the G1 console."""

from PyQt5.QtCore import Qt, QSize, QRectF, QPointF
from PyQt5.QtGui import (
    QPixmap,
    QPainter,
    QPainterPath,
    QIcon,
    QColor,
    QPen,
    QLinearGradient,
    QFont,
)
from PyQt5.QtSvg import QSvgRenderer
from PyQt5.QtWidgets import (
    QLabel,
    QWidget,
    QFrame,
    QHBoxLayout,
    QGraphicsDropShadowEffect,
)

STYLE = """
QWidget#work,QWidget#lab,QWidget#agent,QStackedWidget#content{background:#f5f5f7}
QFrame#bar{background:#fcfcfd;border-bottom:1px solid #e2e2e7}
QFrame#sheet,QFrame#card,QFrame#chat,QFrame#drawer{background:white;border-radius:16px;border:1px solid #e5e5ea}
QLabel{color:#1d1d1f;font:14px 'Microsoft YaHei UI';background:transparent}
QLabel#brand{font:700 18px 'Segoe UI';color:#151519;letter-spacing:0.3px}
QLabel#title{font:bold 22px 'Microsoft YaHei UI';color:#19191d}
QLabel#head,QLabel#section{font:bold 16px 'Microsoft YaHei UI';color:#19191d}
QLabel#stage{font:bold 21px 'Microsoft YaHei UI';color:#17171c}
QLabel#muted{font-size:13px;color:#6e6e73}
QLabel#number{color:#1d1d1f;font:600 14px 'Segoe UI'}
QLabel#status{font-size:12px;font-weight:600;color:#48484f;background:#efeff4;border:1px solid #e2e2e8;border-radius:12px;padding:4px 12px}
QLabel#image{background:#0f1928;color:#c1c8d3;border-radius:14px;border:1px solid #1e2d42}
QFrame#segments{background:#eaeaef;border-radius:10px}
QPushButton,QComboBox,QLineEdit,QDoubleSpinBox,QSpinBox{font:14px 'Microsoft YaHei UI';color:#1d1d1f;border-radius:9px;background:#efeff3;border:1px solid transparent;padding:7px 12px}
QComboBox,QLineEdit,QDoubleSpinBox,QSpinBox{background:white;border:1px solid #dadadf}
QComboBox:hover,QLineEdit:hover,QDoubleSpinBox:hover,QSpinBox:hover{border:1px solid #c5c5cc}
QComboBox{padding-right:24px} QComboBox::drop-down{subcontrol-origin:padding;subcontrol-position:center right;width:21px;border:none}
QComboBox::down-arrow{image:url(CHEVRON);width:12px;height:12px}
QComboBox QAbstractItemView{background:white;color:#1d1d1f;border:1px solid #dadadf;border-radius:8px;selection-background-color:#0071e3;selection-color:white}
QPushButton{font-weight:500}
QPushButton:hover{background:#e4e4ea}
QPushButton:pressed{background:#d8d8e0}
QPushButton:focus,QLineEdit:focus,QComboBox:focus,QDoubleSpinBox:focus,QSpinBox:focus{border:1px solid #0071e3}
QPushButton:checked{color:#0065d6;background:#e4f0ff}
QPushButton#segment{background:transparent;font-size:13px;color:#56565e;border-radius:7px;padding:5px 12px}
QPushButton#segment:checked{background:white;border:1px solid #dcdce2;color:#161617;font-weight:600}
QPushButton#nav,QPushButton#quiet{background:transparent;color:#4a4a52;padding:7px 11px;border-radius:9px}
QPushButton#nav:hover,QPushButton#quiet:hover{background:#ededf2;color:#1d1d1f}
QPushButton#nav:checked,QPushButton#quiet:checked{background:#e5f0ff;color:#0066d5;font-weight:600}
QPushButton#blue,QPushButton#go{background:#0071e3;color:white;font-weight:600}
QPushButton#go{padding:10px;border-radius:12px;font-size:15px}
QPushButton#go:hover,QPushButton#blue:hover{background:#0077ed}
QPushButton#go:pressed,QPushButton#blue:pressed{background:#0063c7}
QPushButton#stop,QPushButton#red{background:#d92c31;color:white;font-weight:600;padding:7px 14px;border-radius:10px}
QPushButton#stop:hover,QPushButton#red:hover{background:#c22429}
QPushButton#orange{background:#c45308;color:white;font-weight:600}
QPushButton#orange:hover{background:#ad4705}
QPushButton:disabled,QPushButton#blue:disabled,QPushButton#orange:disabled,QPushButton#red:disabled,QPushButton#stop:disabled,QLineEdit:disabled{background:#f0f0f4;color:#93939c;border-color:transparent}
QFrame#chat QLineEdit{border:0;background:transparent;font-size:14px;padding:7px}
QFrame#chat QPushButton#blue{border-radius:14px;padding:7px 16px}
QFrame#chat{border-radius:20px;border:1px solid #dcdce3}
QListWidget{border:0;background:white;font-size:14px;color:#1d1d1f;outline:0}
QListWidget::item{border-radius:10px;padding:12px 14px;margin:2px}
QListWidget::item:hover{background:#f5f5f8}
QListWidget::item:selected{background:#e6f1ff;color:#0063ce;font-weight:600}
QTableWidget{color:#2c2c32;background:white;alternate-background-color:#f8f8fb;border:0;font-size:13px;gridline-color:transparent}
QHeaderView::section{background:#f3f3f7;color:#585862;font-size:12px;font-weight:600;padding:6px;border:0;border-bottom:1px solid #e5e5ea}
QTabWidget::pane{border:0}
QTabBar::tab{color:#5d5d65;padding:6px 14px;background:#f1f1f4;border-radius:8px;margin-right:4px}
QTabBar::tab:selected{background:#e4efff;color:#0063d4;font-weight:600}
QSlider::groove:horizontal{height:5px;border-radius:2px;background:#e4e4ea}
QSlider::sub-page:horizontal{background:#0071e3;border-radius:2px}
QSlider::handle:horizontal{width:16px;margin:-6px 0;border:1px solid #c4c5ca;border-radius:8px;background:white}
QScrollBar:vertical{background:transparent;width:8px;margin:2px}
QScrollBar::handle:vertical{background:#d1d1d8;min-height:32px;border-radius:4px}
QScrollBar::handle:vertical:hover{background:#b8b8c2}
QScrollBar::add-line:vertical,QScrollBar::sub-line:vertical{height:0}
"""
from pathlib import Path

STYLE = STYLE.replace("CHEVRON", Path(__file__).with_name("chevron.svg").as_posix())
LAB = (
    STYLE
    + """
QWidget#lab QPushButton{padding:5px 9px;font-size:13px}
QWidget#lab QDoubleSpinBox,QWidget#lab QSpinBox,QWidget#lab QComboBox{padding:4px 6px;font-size:13px}
QWidget#lab QLabel{font-size:13px}
QWidget#lab QLabel#section{font-size:16px}
"""
)

PATHS = {
    "cube": "M12 2 21 7 21 17 12 22 3 17 3 7Z M3 7 12 12 21 7 M12 12V22 M7.5 4.5 16.5 9.5",
    "joint": "M3 6H8 M13 6H21 M3 17H13 M18 17H21 M13 6A2.5 2.5 0 1 1 8 6A2.5 2.5 0 1 1 13 6 M18 17A2.5 2.5 0 1 1 13 17A2.5 2.5 0 1 1 18 17",
    "link": "M10 13a5 5 0 0 0 7 0l3-3a5 5 0 1 0-7-7l-2 2 M14 11a5 5 0 0 0-7 0l-3 3a5 5 0 1 0 7 7l2-2",
    "history": "M3 11a9 9 0 1 1 2 7 M3 5v6h6 M12 7v5l4 2",
    "stop": "M21.5 12A9.5 9.5 0 1 1 2.5 12A9.5 9.5 0 1 1 21.5 12 M9 9h6v6H9z",
    "play": "M6 4 19 12 6 20Z",
    "pause": "M8 5v14 M16 5v14",
    "send": "M12 20V4 M5 11 12 4 19 11",
    "shuffle": "M3 6h3c5 0 7 12 12 12h3 M18 15l3 3-3 3 M3 18h3q2 0 4-3 M14 9q2-3 4-3h3 M18 3l3 3-3 3",
    "reset": "M4 11a8.5 8.5 0 1 1 1.8 7 M4 5v6h6",
    "skills": "M3 3h7v7H3Z M14 3h7v7h-7Z M3 14h7v7H3Z M14 14h7v7h-7Z",
    "spark": "M10 3q0 9 8 10-8 1-8 9-1-8-8-9 7-1 8-10Z M19 2v6 M16 5h6",
    "pin": "M10 3h10l-3 3v6l2 2v1H5v-1l3-2V6L5 3Z M12 15v7",
    "chat": "M3 6q0-3 3-3h12q3 0 3 3v9q0 3-3 3H9l-6 4Z M8 9h8 M8 13h5",
    "camera": "M3 7h4l2-3h6l2 3h4v13H3Z M16 13a4 4 0 1 1-8 0 4 4 0 1 1 8 0",
    "download": "M12 3v12 M7 10l5 5 5-5 M4 15v5h16v-5",
    "minimize": "M5 12h14",
    "maximize": "M6 6h12v12H6z",
    "close": "M6 6l12 12 M18 6L6 18",
    "map": "M3 5l6-2 6 2 6-2v16l-6 2-6-2  -6 2z M9 3v16 M15 5v16",
    "skydive": "M12 2v5 M12 17v5 M2 12h5 M17 12h5 M12 12m-4 0a4 4 0 1 0 8 0a4 4 0 1 0 -8 0",
}


def symbol(name, color="#54545c", size=18):
    path = PATHS[name]
    svg = f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 24 24"><path d="{path}" fill="none" stroke="{color}" stroke-width="1.9" stroke-linejoin="round" stroke-linecap="round"/></svg>'
    pix = QPixmap(size * 2, size * 2)
    pix.fill(Qt.transparent)
    paint = QPainter(pix)
    QSvgRenderer(svg.encode()).render(paint)
    paint.end()
    pix.setDevicePixelRatio(2)
    return pix


def decorate(b, name, color="#53535b", size=17):
    icon = QIcon(symbol(name, color, size))
    if b.isCheckable():
        icon.addPixmap(symbol(name, "#006ce3", size), QIcon.Normal, QIcon.On)
    b.setIcon(icon)
    b.setIconSize(QSize(size, size))
    return b


def depth(widget):
    fx = QGraphicsDropShadowEffect(widget)
    fx.setBlurRadius(16)
    fx.setOffset(0, 3)
    fx.setColor(QColor(0, 0, 20, 20))
    widget.setGraphicsEffect(fx)


def logo():
    w = QLabel()
    w.setFixedSize(34, 34)
    w.setAlignment(Qt.AlignCenter)
    w.setStyleSheet(
        "background:qlineargradient(x1:0,y1:0,x2:.75,y2:1,stop:0 #63b6ff,stop:1 #0060df);border-radius:10px"
    )
    w.setPixmap(symbol("cube", "white", 23))
    return w


class StageLine(QWidget):
    def __init__(self):
        super().__init__()
        self.setFixedHeight(64)
        self.index = 0
        self.error = False

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        span = (self.width() - 52) / 3
        for i in range(3):
            x = 26 + i * span
            p.setPen(QPen(QColor("#36ac77" if i < self.index else "#e2e3e8"), 2))
            p.drawLine(QPointF(x + 16, 17), QPointF(x + span - 16, 17))
        for i, text in enumerate(("定位", "夹持", "搬运", "入篮")):
            x = 26 + i * span
            done = i < self.index
            active = i == self.index
            p.setPen(Qt.NoPen)
            p.setBrush(
                QColor(
                    "#1b9f66"
                    if done
                    else (
                        ("#d92c31" if self.error else "#007aff")
                        if active
                        else "#efeff3"
                    )
                )
            )
            p.drawEllipse(QPointF(x, 17), 12, 12)
            p.setPen(QColor("white" if done or active else "#787881"))
            if done:
                p.setPen(QPen(QColor("white"), 2, Qt.SolidLine, Qt.RoundCap))
                p.drawLine(QPointF(x - 5, 17), QPointF(x - 1, 21))
                p.drawLine(QPointF(x - 1, 21), QPointF(x + 5, 13))
            else:
                p.setFont(QFont("Segoe UI", 10, QFont.DemiBold))
                p.drawText(QRectF(x - 12, 5, 24, 24), Qt.AlignCenter, str(i + 1))
            p.setPen(QColor("#1c1c1e" if active or done else "#717179"))
            font = QFont("Microsoft YaHei UI")
            font.setPixelSize(13)
            p.setFont(font)
            p.drawText(QRectF(x - 26, 34, 52, 24), Qt.AlignCenter, text)


class Viewport(QLabel):
    """Fit the live frame without distorting the robot or drawing letterboxes."""

    def __init__(self, text):
        super().__init__(text)
        self.frame = None
        self.caption = ""
        self.clock = ""

    def paintEvent(self, e):
        if not self.frame:
            return super().paintEvent(e)
        p = QPainter(self)
        p.setRenderHints(QPainter.Antialiasing | QPainter.SmoothPixmapTransform)
        box = QRectF(self.rect())
        clip = QPainterPath()
        clip.addRoundedRect(box, 18, 18)
        p.setClipPath(clip)
        src = QRectF(self.frame.rect())
        k = min(src.width() / box.width(), src.height() / box.height())
        window = QRectF(0, 0, box.width() * k, box.height() * k)
        window.moveCenter(src.center())
        p.drawPixmap(box, self.frame, window)
        shade = QLinearGradient(0, self.height() - 80, 0, self.height())
        shade.setColorAt(0, QColor(5, 10, 22, 0))
        shade.setColorAt(1, QColor(5, 10, 22, 164))
        p.fillRect(QRectF(0, self.height() - 80, self.width(), 80), shade)
        font = QFont("Microsoft YaHei UI")
        font.setPixelSize(13)
        p.setFont(font)
        p.setPen(QColor("#ffffff"))
        p.drawText(
            box.adjusted(20, 0, -20, -16), Qt.AlignBottom | Qt.AlignLeft, self.caption
        )
        p.drawText(
            box.adjusted(20, 0, -20, -16), Qt.AlignBottom | Qt.AlignRight, self.clock
        )
