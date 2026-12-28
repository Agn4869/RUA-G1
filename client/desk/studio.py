"""Workstation surfaces and window chrome."""
from PyQt5.QtCore import Qt,QRectF,QSize
from PyQt5.QtGui import QPainter,QColor
from PyQt5.QtWidgets import QGraphicsDropShadowEffect,QFrame,QLabel,QPushButton,QHBoxLayout,QWidget
from panels import Panel,rounded,label,ink,faint
from symbols import glyph

BLUE='#096bda'
CSS="""
QWidget#desk{background:qlineargradient(x1:0,y1:0,x2:1,y2:1,stop:0 #e9eff8,stop:0.52 #f4f5f9,stop:1 #e9eff5);color:#20242b;}
QFrame#top {background:transparent;border:0;}
QFrame#card {background:white;border:1px solid #e2e6ef;border-radius:24px;}
QFrame#composer {background:#f4f5f8;border:1px solid #eaebef;border-radius:24px;}
QFrame#composer QLineEdit{font-size:16px;color:#1e252c; padding-left:14px;}
QPushButton#mode {background:white;color:#202835;font-weight:600;border-radius:18px;padding:7px 34px 7px 12px;border:1px solid #e2e6ee;}
QPushButton#mode:hover{background:#f8faff;}
QPushButton#mode[real=true]{background:#ffeed7;color:#874511;}
QLabel#brand {color:#171f2a;font-size:23px;letter-spacing:0px;}
QLabel#state,QLabel#small {color:#677382;font-size:14px;}
QFrame#top QPushButton#tool {background:transparent;color:#273240;font-size:15px;padding:7px 13px;border-radius:16px;}
QFrame#top QPushButton#tool:hover {background:#edf3fc;}
QFrame#toolbarGroup{background:white;border:1px solid #e2e6ee;border-radius:20px;}
QLabel#chatTitle {font-size:17px;color:#1e2531;}
QPushButton#send{background:#1377eb;border-radius:18px;padding:0px;}
QPushButton#send:disabled{background:#9fc7ef;}
QPushButton#send:hover{background:#0767d8;}
QMenu{border:1px solid #e4e9f0;padding:8px;color:#202834;}
QMenu::item{padding:9px 24px;border-radius:7px;}
QMenu::item:selected{color:white;background:#1478ee;}
"""
class ViewMenuButton(QPushButton):
    # Qt styles reserve a native drop-down indicator even with image:none.
    # Size and draw this menu label in the same logical coordinate system.
    def sizeHint(self):
        fm=self.fontMetrics()
        text=self.text().strip()
        return QSize(max(fm.horizontalAdvance(text),fm.boundingRect(text).width())+55,max(34,fm.height()+10))
    def minimumSizeHint(self):return self.sizeHint()
    def paintEvent(self,event):
        p=QPainter(self)
        p.setRenderHints(QPainter.Antialiasing|QPainter.TextAntialiasing)
        if self.underMouse() or self.isDown() or self.hasFocus():
            rounded(p,QRectF(0,0,self.width(),self.height()),'#edf3fc',16)
        if not self.isEnabled():p.setOpacity(.55)
        self.icon().paint(p,12,(self.height()-18)//2,18,18)
        p.setPen(QColor('#273240'))
        p.drawText(QRectF(36,0,self.width()-39,self.height()),Qt.AlignVCenter|Qt.AlignLeft|Qt.TextSingleLine,self.text().strip())
        p.end()

class Selector(QPushButton):
    def sizeHint(self):
        return QSize(max(145,self.fontMetrics().horizontalAdvance(self.text())+76),38)
    def paintEvent(self,event):
        p=QPainter(self)
        p.setRenderHints(QPainter.Antialiasing|QPainter.TextAntialiasing)
        bg='#ffeed7' if self.property('real') else '#f2f7ff' if self.underMouse() else 'white'
        rounded(p,QRectF(0,0,self.width(),self.height()),bg,18)
        self.icon().paint(p,10,10,18,18)
        p.setPen(QColor('#874511' if self.property('real') else '#202835'))
        p.drawText(QRectF(31,0,self.width()-60,38),Qt.AlignLeft|Qt.AlignVCenter,self.text())
        glyph('down','#45566c',18).paint(p,self.width()-28,self.height()//2-9,18,18)
        p.end()

def shadow(obj):
    effect=QGraphicsDropShadowEffect(obj)
    effect.setBlurRadius(14);effect.setOffset(0,3)
    effect.setColor(QColor(35,52,78,19))
    obj.setGraphicsEffect(effect)

def style(w):
    top=w.findChild(QFrame,'top')
    top.layout().setContentsMargins(24,17,24,1)
    group=QFrame();group.setObjectName('toolbarGroup')
    tools=QHBoxLayout(group)
    tools.setContentsMargins(3,2,3,2);tools.setSpacing(0)
    for b,k in [(w.scene,'sliders'),(w.skills,'skills'),(w.joints,'joint'),(w.settings,'settings'),(w.records,'ledger')]:
        b.setObjectName('tool')
        b.setIcon(glyph(k,'#475466',18))
        tools.addWidget(b)
    top.layout().addWidget(group)
    shadow(group);shadow(w.mode)
    w.mode.setFixedHeight(34)
    for item in (w.photo,w.map,w.findChild(QFrame,'card')):shadow(item)
    w.split.setHandleWidth(20)
    w.send.setText('')
    w.send.setToolTip('发送  Enter')
    w.send.setAccessibleName('发送')
    w.send.setFixedSize(36,36)
    w.send.setIconSize(QSize(22,22))
    w.send.setIcon(glyph('send','white',22))
    w.ai.setIcon(glyph('spark',BLUE))
    w.history.setStyleSheet(w.history.styleSheet()+"""
        QLabel#question {color:white;background:#1778eb;padding:8px 16px;border-radius:16px;}
        QLabel#message {color:#202631;}
        QLabel#speaker {background:#f0f3f8;color:#526378;border-radius:10px;font-size:13px;}
        QPushButton#more {color:#53697d;font-size:13px;font-weight:400;}
    """)
    w.map.layer.setStyleSheet('QPushButton{color:#155aa7;background:#edf4fd;border-radius:16px;font-size:14px;} QPushButton:hover{background:#dceafa;}')
    w.map.layer.setFixedSize(114,32)

class Surface(Panel):
    def __init__(self,radar=False):
        super().__init__(radar)
        self.office_view=''
        self.office=False
        if not radar:
            self.segments=QFrame(self)
            self.segments.setObjectName('views')
            self.segments.setStyleSheet('QFrame#views {background:#edf1f6;border-radius:11px;} QPushButton {padding:0px;border:none;font-size:13px;color:#516172;border-radius:8px;} QPushButton:checked {background:white;color:#0b61c6;font-weight:600;} QPushButton:hover:!checked {background:#e1e9f2;}')
            self.segments.setFixedSize(232,33)
            row=QHBoxLayout(self.segments)
            row.setContentsMargins(3,3,3,3);row.setSpacing(1)
            self.viewButtons={}
            for view,title in [('overview','全景'),('head','机器人'),('table','桌边'),('fridge','冰箱')]:
                b=QPushButton(title)
                b.setCheckable(True)
                b.setAutoExclusive(True)
                b.setCursor(Qt.PointingHandCursor)
                b.setFixedHeight(27)
                row.addWidget(b)
                self.viewButtons[view]=b
            self.segments.hide()
    def resizeEvent(self,event):
        if not self.radar:
            self.segments.setFixedWidth(min(232,max(182,self.width()-167)))
            self.segments.move(self.width()-self.segments.width()-14,12)
        super().resizeEvent(event)
    def paintEvent(self,event):
        p=QPainter(self)
        p.setRenderHints(QPainter.Antialiasing|QPainter.SmoothPixmapTransform)
        w,h=self.width(),self.height()
        rounded(p,QRectF(0,0,w,h),'#e2e6ef',24)
        rounded(p,QRectF(1,1,w-2,h-2),'#ffffff',23)
        u=self.data
        r=QRectF(10,55,w-20,h-65)
        rounded(p,r,'#f4f7fa' if self.radar else '#edf1f6',16)
        glyph('scan' if self.radar else 'camera',BLUE,22).paint(p,21,17,22,22)
        office_names={'overview':'办公室布局','head':'机器人视野','room':'室内全景','table':'果篮桌','fridge':'冰箱'}
        label(p,QRectF(51,0,w-62,55),office_names[self.office_view] if self.office_view else '激光雷达' if self.laser else '相机深度' if self.radar else '机器人视野',17,'#1e2531',True,Qt.AlignLeft|Qt.AlignVCenter)
        src='相机 XZ 投影' if self.radar else '头部相机 · RGB-D'
        if self.radar:
            if self.laser:src=('合成点云 · 测试' if getattr(self.cloud,'synthetic',False) else '本机点云 · 只读') if self.real else 'MID360 · 仿真近似'
            if w>365:label(p,QRectF(136,0,w-270,55),src,13 if w>430 else 12,'#778292',False,Qt.AlignLeft|Qt.AlignVCenter)
        elif self.office_view:
            if w>555:label(p,QRectF(160,0,w-420,55),'Gala Office',13,'#68798a',False,Qt.AlignLeft|Qt.AlignVCenter)
        else:
            if u and u.f:src='模拟头部相机  ·  RGB-D' if u.f.demo else 'D435i  ·  RGB-D'
            label(p,QRectF(0,0,w-23,55),src,13,'#778292',False,Qt.AlignRight|Qt.AlignVCenter)
        if self.laser and self.real:
            if self.cloud is None or not self.cloud.fresh(2.):label(p,r,self.cloud_status,15,faint)
            else:self.topview(p,r,self.cloud.xyz)
            return
        if not u or not u.f:
            label(p,r,self.message,17,faint)
            return
        if self.laser:
            if u.f.cloud is None:label(p,r,'未接入激光点云',16,faint)
            else:self.topview(p,r,u.f.cloud)
        elif self.radar and getattr(u.f,'view','head')!='head':label(p,r,'切换机器人视角查看相机深度',15,faint)
        elif not u.f.camera_ok:label(p,r,'相机已关闭',16,faint)
        elif self.radar:self.map(p,r,u)
        else:self.photo(p,r,u)
