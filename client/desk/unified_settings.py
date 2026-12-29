"""Unified settings dialog. Selecting a page never starts hardware I/O."""
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QDialog, QFrame, QLabel, QPushButton, QHBoxLayout, QVBoxLayout, QStackedWidget, QApplication
from ai_settings import SettingsDialog
from connection_dialog import ConnectionDialog
from settings_style import icon

_STYLE = """
QDialog#settings {background:#f1f4f8;}
QFrame#nav {background:#ffffff; border-right:1px solid #dfe6ed;}
QFrame#nav QLabel {color:#5b7186; font:14px 'Microsoft YaHei UI';padding-left:10px;}
QFrame#nav QLabel#title {color:#172f41; font-size:22px; font-weight:700;}
QFrame#nav QLabel#state {font-size:13px;padding:7px;color:#166f67;background:#e6f6f3;border-radius:8px;}
QFrame#nav QPushButton {text-align:left; font:16px 'Microsoft YaHei UI';padding:12px 13px; border:none;
    color:#243f52;background:transparent;border-radius:10px;}
QFrame#nav QPushButton:hover {background:#f2f6fa;}
QFrame#nav QPushButton:checked {background:#e5f1ff;color:#125eb7;font-weight:600;}
QFrame#nav QPushButton#disconnect {color:#98452f;}
QFrame#nav QPushButton#disconnect:hover {background:#fff3ec;}
QFrame#nav QPushButton:disabled {color:#a2b2bd;}
"""


class Settings(QDialog):
    def __init__(self,parent):
        super().__init__(parent)
        self.desk=parent
        self.setWindowTitle('RUA  ·  工作台设置')
        self.setObjectName('settings')
        self.setStyleSheet(_STYLE)
        area=(self.screen() or QApplication.primaryScreen()).availableGeometry()
        self.resize(min(855,area.width()-38),min(665,area.height()-64))
        outer=QHBoxLayout(self)
        outer.setContentsMargins(0,0,0,0)
        outer.setSpacing(0)
        nav=QFrame(objectName='nav')
        nav.setFixedWidth(178)
        outer.addWidget(nav)
        side=QVBoxLayout(nav)
        side.setContentsMargins(14,23,14,16)
        side.setSpacing(6)
        side.addWidget(QLabel('设置',objectName='title'))
        side.addSpacing(10)
        self.current=QLabel(objectName='state')
        self.current.setAlignment(Qt.AlignCenter)
        side.addWidget(self.current)
        side.addSpacing(22)
        side.addWidget(QLabel('连接'))

        def button(title,symbol,action):
            b=QPushButton('  '+title)
            b.setAutoDefault(False)
            b.setCursor(Qt.PointingHandCursor)
            b.clicked.connect(action)
            icon(b,symbol,'#526c81',18)
            side.addWidget(b)
            return b

        self.sim=button('仿真','scan',self.simulate)
        self.real=button('真机','link',lambda:self.page(0))
        side.addSpacing(19)
        side.addWidget(QLabel('大语言模型（LLM）'))
        self.api=button('LLM API 设置','spark',lambda:self.page(1))
        self.real.setCheckable(True)
        self.api.setCheckable(True)
        side.addStretch()
        self.disconnect=button('断开连接','back',self.disconnect_now)
        self.disconnect.setObjectName('disconnect')
        self.pages=QStackedWidget()
        outer.addWidget(self.pages,1)
        self.conn=ConnectionDialog(parent)
        self.ai=SettingsDialog(parent)
        for panel in (self.conn,self.ai):
            panel.setWindowFlags(Qt.Widget)
            self.pages.addWidget(panel)
        self.conn.stop.hide()
        self.conn.cancel.clicked.disconnect()
        self.conn.cancel.clicked.connect(self.reject)
        self.conn.joinRequested.connect(self.connect_now)
        self.ai.saved.connect(self.forget_model)
        if getattr(parent,'busy',False) and getattr(parent,'kind',None)=='chat':
            self.ai.setEnabled(False)
            self.ai.setToolTip('本轮结束后可修改模型，避免任务中途切换服务。')
        self.update_status()
        # Initially show the current model configuration when using simulation.
        # Selecting '真机' only displays the local SSH form.
        self.page(0 if parent.target=='real' else 1)

    def update_status(self):
        label={'office':'仿真','real':'真机只读','off':'已断开'}.get(self.desk.target,'已断开')
        if self.desk.target=='real' and self.desk.failed:label='真机连接中断'
        self.current.setText('当前 · '+label)
        self.disconnect.setEnabled(self.desk.target!='off')

    def page(self,index):
        self.pages.setCurrentIndex(index)
        self.real.setChecked(index==0)
        self.api.setChecked(index==1)

    def forget_model(self):
        session=getattr(self.desk,'session',None)
        if session is not None:
            if hasattr(session,'memory'):session.memory.clear()
            if hasattr(session,'inference'):session.inference=None

    def simulate(self):
        self.accept()
        self.desk.selectTarget('office')

    def connect_now(self,profile):
        self.accept()
        self.desk.open(False,profile)

    def disconnect_now(self):
        self.conn.cancelProbe()
        self.desk.selectTarget('off')
        self.accept()

    def done(self,result):
        self.conn.cancelProbe()
        self.ai.key.clear()
        super().done(result)
        self.deleteLater()
