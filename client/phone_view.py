"""Pair a phone from the live workbench, independently of the robot connection."""
import ipaddress
from PyQt5.QtCore import Qt, QTimer
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtNetwork import QNetworkInterface
from PyQt5.QtWidgets import (QDialog, QLabel, QComboBox, QPushButton, QHBoxLayout,
                             QVBoxLayout, QApplication)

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
    def __init__(self, parent):
        super().__init__(parent)
        self.setWindowTitle("手机第三视角")
        self.receiver = None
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

    def open_panel(self):
        if not self.receiver:
            self.host.clear()
            for name, addr in sorted(lan_addresses(),key=lambda item:
                    ("virtual" in item[0].lower(), not any(x in item[0].lower() for x in ("wlan","wi-fi","无线")))):
                self.host.addItem(f"{name} · {addr}", addr)
            self.toggle.setEnabled(bool(self.host.count()))
            self.status.setText("未开启" if self.host.count() else "未找到局域网地址，请连接 Wi-Fi 后重新打开")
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
        elif self.isVisible():
            pic = QPixmap()
            pic.loadFromData(raw, "JPEG")
            self.preview.setPixmap(pic.scaled(self.preview.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))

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

