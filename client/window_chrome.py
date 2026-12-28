"""Draggable top toolbar using native window move and resize operations."""

from PyQt5.QtCore import Qt, QObject, QEvent, QSize
from PyQt5.QtGui import QIcon
from PyQt5.QtWidgets import QApplication, QPushButton, QLabel
from desktop_theme import symbol


class WindowChrome(QObject):
    def __init__(self, window, banner, row):
        super().__init__(window)
        self.window = window
        self.banner = banner
        window.setWindowFlag(Qt.FramelessWindowHint, True)
        for icon_name, name, fn in [
            ("minimize", "最小化", window.showMinimized),
            ("maximize", "最大化或还原", self.maximize),
            ("close", "关闭", window.close),
        ]:
            b = QPushButton()
            b.setToolTip(name)
            b.setAccessibleName(name)
            b.setFixedSize(30, 30)
            b.setCursor(Qt.PointingHandCursor)
            icon = QIcon(symbol(icon_name, "#52525b", 15))
            if icon_name == "close":
                icon.addPixmap(symbol(icon_name, "#ffffff", 15), QIcon.Active)
            b.setIcon(icon)
            b.setIconSize(QSize(15, 15))
            b.setStyleSheet(
                "QPushButton{background:transparent;padding:0;border:0;border-radius:8px} QPushButton:hover{"
                + (
                    "background:#e03137"
                    if icon_name == "close"
                    else "background:#e8e8ee"
                )
                + "}"
            )
            b.clicked.connect(fn)
            row.addWidget(b)
        QApplication.instance().installEventFilter(self)

    def maximize(self):
        if self.window.isMaximized():
            self.window.showNormal()
        else:
            self.window.showMaximized()

    def eventFilter(self, obj, event):
        if (
            event.type() not in (QEvent.MouseButtonPress, QEvent.MouseButtonDblClick)
            or event.button() != Qt.LeftButton
        ):
            return False
        w = self.window
        if not hasattr(obj, "window") or obj.window() != w or w.windowHandle() is None:
            return False
        pos = w.mapFromGlobal(event.globalPos())
        if not w.isMaximized() and event.type() == QEvent.MouseButtonPress:
            edges = Qt.Edges()
            if pos.x() < 6:
                edges |= Qt.LeftEdge
            if pos.x() > w.width() - 7:
                edges |= Qt.RightEdge
            if pos.y() < 6:
                edges |= Qt.TopEdge
            if pos.y() > w.height() - 7:
                edges |= Qt.BottomEdge
            if edges:
                return w.windowHandle().startSystemResize(edges)
        if obj == self.banner or (
            isinstance(obj, QLabel) and self.banner.isAncestorOf(obj)
        ):
            if event.type() == QEvent.MouseButtonDblClick:
                self.maximize()
                return True
            return w.windowHandle().startSystemMove()
        return False
