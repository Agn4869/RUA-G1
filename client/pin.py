import ctypes as c
from PyQt5.QtWidgets import QPushButton
from PyQt5.QtCore import Qt
def add_pin(window,layout):
    pin=QPushButton('置顶')
    pin.setCheckable(True);pin.setCursor(Qt.PointingHandCursor)
    pin.setStyleSheet('QPushButton{background:#fff;color:#24537d;border:1px solid #cbdceb;border-radius:8px;padding:7px 13px} QPushButton:checked{background:#126ee4;color:white}')
    def change(enabled):
        hwnd=c.c_void_p(int(window.winId()))
        ok=c.windll.user32.SetWindowPos(hwnd,c.c_void_p(-1 if enabled else -2),0,0,0,0,0x13)
        if not ok:
            pin.blockSignals(True);pin.setChecked(not enabled);pin.blockSignals(False)
        pin.setText('取消置顶' if pin.isChecked() else '置顶')
    pin.toggled.connect(change);layout.addWidget(pin)
    window.pin=pin
def verify_pin(window):
    for enabled in (True,False):
        window.pin.click()
        assert bool(c.windll.user32.GetWindowLongW(c.c_void_p(int(window.winId())),-20)&8)==enabled

