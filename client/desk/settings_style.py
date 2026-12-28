"""Shared visual language for RUA settings. All actions stay in the dialogs."""
from PyQt5.QtCore import Qt, QPointF, QSize
from PyQt5.QtGui import QColor, QPainter, QPen
from PyQt5.QtWidgets import (QComboBox, QFrame, QLabel, QHBoxLayout, QVBoxLayout,
                             QScrollArea, QWidget, QApplication)


CSS = """
QDialog#prefs { background:#f1f4f8; }
QDialog#prefs QWidget { color:#142f3c; font-family:"Microsoft YaHei UI"; font-size:15px; }
QDialog#prefs QScrollArea, QDialog#prefs QWidget#body {border:none;background:#f1f4f8;}
QDialog#prefs QFrame#box {background:white; border:1px solid #dfe9ee; border-radius:16px;}
QDialog#prefs QLabel#title {font-size:19px; font-weight:700;}
QDialog#prefs QLabel#caption {font-size:13px; color:#597384;}
QDialog#prefs QLabel#tag {background:#e9f2ff; color:#1963bc; font-size:13px; font-weight:600; padding:4px 10px; border-radius:8px;}
QDialog#prefs QLabel#tip {font-size:14px;color:#1267be;}
QDialog#prefs QPushButton {border:1px solid #d5e2e8; background:white; padding:0px 14px; min-height:38px; border-radius:9px; font-weight:400;}
QDialog#prefs QPushButton:hover {background:#f0f6fe; border-color:#82afe4;}
QDialog#prefs QPushButton:focus {border-color:#1478ec;}
QDialog#prefs QPushButton:pressed {background:#ddebff;}
QDialog#prefs QPushButton#target, QDialog#prefs QPushButton#current {padding:0px 6px;}
QDialog#prefs QPushButton#current {background:#e7f2ff; color:#165ead; font-weight:700; border-color:#86b7f3;}
QDialog#prefs QPushButton#save {background:#1478ec; color:white; font-weight:700; border-color:#1478ec; padding:0px 21px;}
QDialog#prefs QPushButton#save:hover {background:#075fc6;}
QDialog#prefs QPushButton#save:pressed {background:#0856a8;}
QDialog#prefs QPushButton#clear {background:transparent; color:#994a40; border:1px solid transparent; padding:0px 7px;}
QDialog#prefs QPushButton#clear:hover {background:#faeae6;}
QDialog#prefs QPushButton#browse {padding:0px 9px; min-height:36px; font-size:14px; color:#355465;}
QDialog#prefs QPushButton:disabled, QDialog#prefs QPushButton#save:disabled {background:#e5edf0; color:#78909c; border-color:#dce6eb;}
QDialog#prefs QLineEdit, QDialog#prefs QComboBox {background:#f8fafc; padding:0px 11px; min-height:36px; border:1px solid #d6e2e9; border-radius:8px; selection-background-color:#1478ec; selection-color:white;}
QDialog#prefs QLineEdit:focus, QDialog#prefs QComboBox:focus {background:white; border-color:#1478ec;}
QDialog#prefs QComboBox::drop-down {border:none;width:24px;}
QDialog#prefs QComboBox::down-arrow {image:none;}
QDialog#prefs QComboBox QAbstractItemView {background:white; border:1px solid #d6e2e9; selection-background-color:#d8eaff; selection-color:#165ead; outline:none;}
QDialog#prefs QComboBox QAbstractItemView::item {padding:6px;}
"""


class Picker(QComboBox):
    def paintEvent(self,event):
        super().paintEvent(event)
        p=QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.setPen(QPen(QColor('#476174'),1.7,Qt.SolidLine,Qt.RoundCap))
        x,y=self.width()-18,self.height()/2
        p.drawLine(QPointF(x-4,y-2),QPointF(x,y+2))
        p.drawLine(QPointF(x,y+2),QPointF(x+4,y-2))


def body(dialog,width,height):
    dialog.setObjectName('prefs')
    dialog.setStyleSheet(CSS)
    screen=dialog.screen() or QApplication.primaryScreen()
    area=screen.availableGeometry()
    dialog.resize(min(width,area.width()-32),min(height,area.height()-64))
    layout=QVBoxLayout(dialog)
    layout.setContentsMargins(0,0,0,0)
    scroll=QScrollArea()
    scroll.setWidgetResizable(True)
    scroll.setFrameShape(QFrame.NoFrame)
    scroll.setFocusPolicy(Qt.NoFocus)
    layout.addWidget(scroll)
    panel=QWidget()
    panel.setObjectName('body')
    scroll.setWidget(panel)
    outer=QVBoxLayout(panel)
    outer.setContentsMargins(20,18,20,18)
    outer.setSpacing(14)
    return outer


def icon(widget,name,color='#1478ec',size=20):
    try:
        from symbols import glyph
    except ImportError:
        return
    g=glyph(name,color,size)
    if isinstance(widget,QLabel):
        widget.setPixmap(g.pixmap(size,size))
    else:
        widget.setIcon(g)
        widget.setIconSize(QSize(size,size))


def card(outer,title,symbol,note='',tag=False):
    panel=QFrame()
    panel.setObjectName('box')
    outer.addWidget(panel)
    inner=QVBoxLayout(panel)
    inner.setContentsMargins(19,15,19,15)
    inner.setSpacing(9)
    header=QHBoxLayout()
    header.setSpacing(9)
    art=QLabel()
    icon(art,symbol,size=22)
    if art.pixmap():header.addWidget(art)
    header.addWidget(QLabel(title,objectName='title'))
    header.addStretch()
    if note:
        subtitle=QLabel(note,objectName='tag' if tag else 'caption')
        subtitle.setWordWrap(False)
        subtitle.setAlignment(Qt.AlignRight|Qt.AlignVCenter)
        header.addWidget(subtitle)
    inner.addLayout(header)
    return inner
