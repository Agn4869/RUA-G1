"""Pair a phone from the live workbench, independently of the robot connection."""
import ipaddress
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtNetwork import QNetworkInterface
from PyQt5.QtWidgets import (QDialog, QLabel, QComboBox, QPushButton, QHBoxLayout,
                             QVBoxLayout, QApplication, QWidget, QLineEdit, QSizePolicy)

from phone_camera import Receiver


def lan_addresses():
    for nic in QNetworkInterface.allInterfaces():
        if not nic.flags() & QNetworkInterface.IsRunning:
            continue
        for entry in nic.addressEntries():
            addr = entry.ip().toString()
            if not entry.ip().toIPv4Address():
                continue
            ip = ipaddress.ip_address(addr)
            if any(ip in ipaddress.ip_network(net) for net in ("10.0.0.0/8","172.16.0.0/12","192.168.0.0/16")):
                yield nic.humanReadableName(), addr


class PhoneView(QDialog):
    updated = pyqtSignal()
    def __init__(self, parent):
        super().__init__(parent)
        self.setWindowTitle("手机第三视角")
        self.receiver = None
        self.inline_panel = None
        self.button = QPushButton("手机视角", parent)
        self.button.clicked.connect(self.open_panel)
        col = QVBoxLayout(self)
        row = QHBoxLayout()
        self.host = QComboBox()
        row.addWidget(self.host, 1)
        self.toggle = QPushButton("开启共享")
        self.toggle.clicked.connect(self.switch)
        row.addWidget(self.toggle)
        col.addLayout(row)
        self.status = QLabel("未开启")
        col.addWidget(self.status)
        self.url = QLabel()
        self.url.setTextInteractionFlags(Qt.TextSelectableByMouse)
        col.addWidget(self.url)
        images = QHBoxLayout()
        self.code, self.preview = QLabel(), QLabel()
        for box, w in [(self.code, 196), (self.preview, 320)]:
            box.setFixedSize(w, 196)
            box.setAlignment(Qt.AlignCenter)
            box.setStyleSheet("background:#102034;color:white;border-radius:10px")
            images.addWidget(box)
        col.addLayout(images)
        hint = QLabel("选择与手机同网的电脑地址，手机扫码或输入完整链接。仅在可信局域网核对地址后接受自签名证书，允许相机并保持页面开启。"
                      "在线画面会发送给任务模型并录入任务视频。关闭窗口仍会共享，点「关闭共享」可停止。")
        hint.setWordWrap(True)
        col.addWidget(hint)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        QApplication.instance().aboutToQuit.connect(self.shutdown)

    def reload_hosts(self):
        if not self.receiver:
            previous = self.host.currentData()
            self.host.clear()
            for name, addr in sorted(lan_addresses(),key=lambda item:
                    ("virtual" in item[0].lower(), not any(x in item[0].lower() for x in ("wlan","wi-fi","无线")))):
                self.host.addItem(f"{name} · {addr}", addr)
            if previous and self.host.findData(previous) >= 0:
                self.host.setCurrentIndex(self.host.findData(previous))
            self.toggle.setEnabled(bool(self.host.count()))
            self.status.setText("未开启" if self.host.count() else "未找到局域网地址，请连接 Wi-Fi 后刷新")
            self.updated.emit()

    def open_panel(self):
        self.reload_hosts()
        self.show()
        self.raise_()

    def latest(self):
        receiver = self.receiver
        return receiver.latest() if receiver else None

    def switch(self):
        if self.receiver:
            self.shutdown()
            return
        try:
            self.receiver = Receiver(self.host.currentData(), 18840).start()
        except Exception as exc:
            self.status.setText("启动失败 · "+str(exc))
            self.updated.emit()
            return
        self.host.setEnabled(False)
        self.toggle.setText("关闭共享")
        self.url.setText(self.receiver.url)
        try:
            import cv2
            qr = cv2.QRCodeEncoder_create().encode(self.receiver.url)
            qr = cv2.copyMakeBorder(qr, 3, 3, 3, 3, cv2.BORDER_CONSTANT, value=255)
            n = qr.shape[0]
            img = QImage(qr.data,n,n,n,QImage.Format_Grayscale8)
            self.code.setPixmap(QPixmap.fromImage(img).scaledToWidth(n*(192//n)))
        except Exception:
            self.code.setText("请使用上方链接")
        self.timer.start(250)
        self.refresh()

    def refresh(self):
        raw = self.latest()
        self.button.setText("手机在线" if raw else "手机待连")
        self.status.setText("在线 · 第三视角" if raw else "等待手机新帧 · 模型使用头部双图")
        if not raw:
            self.preview.setText("暂无新画面")
        elif self.isVisible() or (self.inline_panel is not None and self.inline_panel.isVisible()):
            pic = QPixmap()
            pic.loadFromData(raw, "JPEG")
            self.preview.setPixmap(pic.scaled(self.preview.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

        self.updated.emit()

    def shutdown(self):
        self.timer.stop()
        receiver, self.receiver = self.receiver, None
        if receiver:
            receiver.stop()
        self.button.setText("手机视角")
        self.host.setEnabled(True)
        self.toggle.setText("开启共享")
        self.status.setText("已关闭")
        for label in (self.url, self.code, self.preview):
            label.clear()
        self.updated.emit()



class PhoneSettings(QWidget):
    """Inline view of the same receiver and pairing session as PhoneView."""
    def __init__(self, phone):
        super().__init__()
        self.phone = phone
        phone.inline_panel = self
        col = QVBoxLayout(self)
        col.setContentsMargins(0, 0, 0, 0)
        col.setSpacing(9)
        row = QHBoxLayout()
        self.host = QComboBox()
        self.host.setAccessibleName("手机连接网卡")
        self.host.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Fixed)
        self.host.setModel(phone.host.model())
        self.host.activated.connect(phone.host.setCurrentIndex)
        phone.host.currentIndexChanged.connect(self.host.setCurrentIndex)
        row.addWidget(self.host, 1)
        self.reload = QPushButton("刷新")
        self.reload.clicked.connect(phone.reload_hosts)
        row.addWidget(self.reload)
        self.toggle = QPushButton("开启共享")
        self.toggle.setObjectName("blue")
        self.toggle.clicked.connect(phone.switch)
        row.addWidget(self.toggle)
        col.addLayout(row)
        self.status = QLabel()
        self.status.setWordWrap(True)
        self.status.setObjectName("muted")
        col.addWidget(self.status)
        self.pair = QWidget()
        area = QVBoxLayout(self.pair)
        area.setContentsMargins(0,0,0,0)
        images = QHBoxLayout()
        self.code = QLabel()
        self.code.setFixedSize(196,196)
        self.preview = QLabel()
        self.preview.setFixedHeight(196)
        self.preview.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Fixed)
        self.preview.setStyleSheet("background:#102034;color:white;border-radius:9px")
        for box in (self.code,self.preview):
            box.setAlignment(Qt.AlignCenter)
            images.addWidget(box)
        area.addLayout(images)
        self.link = QLineEdit()
        self.link.setAccessibleName("手机配对链接")
        self.link.setReadOnly(True)
        self.link.setMinimumWidth(0)
        area.addWidget(self.link)
        col.addWidget(self.pair)
        note=QLabel("手机和电脑连接同一可信局域网。扫码或打开链接，核对地址后允许相机并保持页面开启。")
        note.setWordWrap(True)
        note.setObjectName("muted")
        col.addWidget(note)
        alert=QLabel("真机任务会将手机画面发送给模型并录入视频。离开本页仍会共享，请手动关闭。")
        alert.setWordWrap(True)
        alert.setObjectName("warning")
        col.addWidget(alert)
        phone.updated.connect(self.sync)
        self.sync()

    def showEvent(self,event):
        super().showEvent(event)
        if self.phone.receiver:
            self.phone.refresh()
        else:
            self.phone.reload_hosts()
        self.sync()

    def sync(self):
        p=self.phone
        active=p.receiver is not None
        self.host.setCurrentIndex(p.host.currentIndex())
        self.host.setEnabled(not active)
        self.reload.setEnabled(not active)
        self.toggle.setEnabled(active or bool(p.host.count()))
        self.toggle.setText(p.toggle.text())
        self.status.setText(p.status.text())
        self.pair.setVisible(active)
        if not active:
            for box in (self.code,self.preview,self.link):
                box.clear()
            return
        if self.link.text()!=p.url.text():
            self.link.setText(p.url.text())
            self.link.setCursorPosition(0)
            qr=p.code.pixmap()
            if qr and not qr.isNull():
                self.code.setPixmap(qr)
            else:
                self.code.setText("请使用下方链接")
        if self.isVisible():
            frame=p.preview.pixmap()
            if frame and not frame.isNull():
                self.preview.setPixmap(frame.scaled(self.preview.size(),Qt.KeepAspectRatio,Qt.SmoothTransformation))
            else:
                self.preview.setText("等待手机画面")
