"""RUA · G1 desktop. Always starts in the local simulator."""
import sys, threading, time
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent))
from PyQt5.QtCore import Qt,pyqtSignal,QTimer,QSize
from PyQt5.QtWidgets import (QApplication,QWidget,QHBoxLayout,QVBoxLayout,QLabel,
 QPushButton,QFrame,QLineEdit,QSizePolicy,QMenu,QGraphicsDropShadowEffect)
from PyQt5.QtGui import QColor,QIcon,QPixmap,QPainter,QPen,QFont
from studio import Surface as Panel,style as style_window,CSS as STUDIO_CSS,Selector,ViewMenuButton
from panels import font,teal
from history import Conversation
from PyQt5.QtWidgets import QSplitter,QSplitterHandle
from symbols import glyph
from backend import connect,Update
from inference import run_turn

CSS="""
QWidget {color:#1d1d1f;font-family:"Microsoft YaHei UI";font-size:14px;}
QWidget#desk {background:#f5f5f7;}
QFrame#top{background:#fcfcfd;border-bottom:1px solid #e2e2e7;}
QFrame#composer{background:#f5f5f7;border:1px solid #dadadf;border-radius:14px;}
QFrame#composer QLineEdit {background:transparent;border:none;font-size:14px;padding:6px 9px;}
QLabel#chatTitle{font-size:16px;font-weight:600;color:#19191d;}
QFrame#card {background:white;border:1px solid #e5e5ea;border-radius:16px;}
QLabel#brand {font-size:21px;font-weight:700;letter-spacing:0.5px;}
QPushButton#mode {color:#0066d5;background:#e5f0ff;border-radius:10px;font-size:14px;font-weight:600;padding:7px 12px;}
QPushButton#mode[real=true]{color:#9e5200;background:#fff3e0;}
QLabel#small{color:#6e6e73;font-size:13px;}
QLabel#state{color:#585862;font-size:13px;}
QLabel#bot{font-size:17px;font-weight:600;background:#fff;}
QLabel#progress{color:#0071e3;font-size:14px;}
QLabel#user{color:#585862;font-size:14px;}
QPushButton{background:transparent;color:#3c3c43;border-radius:9px;padding:7px 10px;font-size:14px;font-weight:500;}
QPushButton:hover{background:#ededf2;}
QPushButton:pressed{background:#e0e0e6;}
QPushButton:disabled{color:#93939c;}
QPushButton#chip{color:#0066d5;background:#eef5ff;padding:7px 14px;font-size:14px;}
QPushButton#chip:hover{background:#dcebff;}
QPushButton#send{color:white;background:#0071e3;font-weight:600;border-radius:10px;padding:7px 14px;}
QPushButton#send:hover{background:#0077ed;}
QPushButton#send:disabled{background:#9ec8f5;}
QLineEdit {background:#ffffff;border:1px solid #dadadf;border-radius:12px;padding:8px 14px;font-size:15px;selection-background-color:#0071e3;}
QLineEdit:focus{border:1px solid #0071e3;background:white;}
QMenu{background:white;padding:6px;border:1px solid #dadadf;border-radius:10px;}
QMenu::item{padding:8px 22px;border-radius:6px;}
QMenu::item:selected{background:#e5f0ff;color:#0066d5;}
QPushButton::menu-indicator{image:none;}
"""+STUDIO_CSS
def icon():
    im=QPixmap(80,80)
    im.fill(Qt.transparent)
    p=QPainter(im)
    p.setRenderHint(QPainter.Antialiasing)
    p.setBrush(QColor('#1478e9'));p.setPen(Qt.NoPen)
    p.drawRoundedRect(0,0,80,80,23,23)
    p.setPen(QPen(QColor('white'),6,Qt.SolidLine,Qt.RoundCap))
    p.drawArc(15,15,50,50,38*16,282*16)
    p.drawLine(41,39,63,22)
    p.setPen(Qt.NoPen);p.setBrush(QColor('#aedbff'));p.drawEllipse(31,31,18,18)
    p.end()
    return im

class Handle(QSplitterHandle):
    def paintEvent(self,event):
        p=QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.setPen(QPen(QColor('#9eb7bb'),4,Qt.SolidLine,Qt.RoundCap))
        p.drawLine(self.width()//2-25,self.height()//2,self.width()//2+25,self.height()//2)

class Divider(QSplitter):
    def createHandle(self):
        return Handle(self.orientation(),self)

class Desk(QWidget):
    updateReceived=pyqtSignal(object,object)
    cloudReceived=pyqtSignal(object,object,str)
    finished=pyqtSignal(object)
    recordReceived=pyqtSignal(object,object)
    jointReceived=pyqtSignal(object,object,str)
    def __init__(self,factory=connect):
        super().__init__()
        self.factory=factory
        self.setWindowTitle('RUA    /    G1 工作台    ·    v2.9.6    /    关节调试')
        self.state_only=True
        self.setWindowIcon(QIcon(icon()))
        self.setObjectName('desk')
        self.setStyleSheet(CSS)
        area=QApplication.primaryScreen().availableGeometry()
        self.resize(min(1550,area.width()-36),min(888,area.height()-70))
        self.setMinimumSize(860,600)
        layout=QVBoxLayout(self)
        layout.setContentsMargins(0,0,0,0)
        layout.setSpacing(0)
        toolbar=QFrame()
        toolbar.setObjectName('top')
        top=QHBoxLayout(toolbar)
        top.setContentsMargins(23,12,20,12)
        top.setSpacing(10)
        logo=QLabel()
        logo.setPixmap(icon().scaled(36,36,Qt.KeepAspectRatio,Qt.SmoothTransformation))
        top.addWidget(logo)
        def add(row,text,name):
            l=QLabel(text);l.setObjectName(name);l.setTextFormat(Qt.PlainText);row.addWidget(l);return l
        add(top,'RUA','brand')
        top.addSpacing(8)
        divider=QFrame()
        divider.setStyleSheet('background:#dce6ea;')
        divider.setFixedSize(1,23)
        top.addWidget(divider)
        top.addSpacing(7)
        self.mode=QLabel()
        self.mode.setStyleSheet('background:white;border-radius:16px;padding:4px 15px;font-size:15px;font-weight:600;color:#1267c5;')
        top.addWidget(self.mode)
        self.state=add(top,'','state')
        top.addStretch()
        def button(row,title,fn,name=''):
            b=QPushButton(title)
            b.setObjectName(name)
            b.setCursor(Qt.PointingHandCursor)
            b.clicked.connect(fn)
            row.addWidget(b)
            return b
        self.ai=QPushButton('API · 关')
        self.ai.setCursor(Qt.PointingHandCursor)
        self.ai.setIcon(glyph('spark','#087e71'))
        self.ai.clicked.connect(self.toggleAI)
        self.sim_ai=True
        self.scene=ViewMenuButton('视角')
        self.scene.setCursor(Qt.PointingHandCursor)
        top.addWidget(self.scene)
        self.skills=button(top,' 技能',lambda:None)
        self.skills.setCheckable(True)
        self.skills.setToolTip('查看当前能做什么')
        self.joints=button(top,' 关节调试',lambda:None)
        self.joints.setCheckable(True)
        self.joints.setToolTip('关节调试 · 仿真试调，真机默认只读')
        self.settings=button(top,' 设置',self.configure)
        self.officeMenu=QMenu(self)
        for key,title in [('overview','全景布局'),('head','机器人视角'),('room','室内全景'),('table','果篮桌'),('fridge','冰箱'),('reset','重置办公室')]:
            if key=='reset':self.officeMenu.addSeparator()
            self.officeMenu.addAction(title,lambda checked=False,k=key:self.officeView(k))
        self.scene.setMenu(self.officeMenu)
        self.records=button(top,' 执行记录',self.layoutRecords)
        self.records.setCheckable(True)
        self.records.setChecked(False)
        self.records.setToolTip('展开或收起执行记录')
        self.turn=0
        self.events=[]
        layout.addWidget(toolbar)
        self.split=Divider(Qt.Vertical)
        self.split.setChildrenCollapsible(False)
        self.split.setHandleWidth(17)
        self.bodyLayout=QHBoxLayout()
        self.bodyLayout.setContentsMargins(18,15,18,16)
        self.bodyLayout.setSpacing(15)
        self.bodyLayout.addWidget(self.split,1)
        layout.addLayout(self.bodyLayout,1)
        views=QWidget()
        self.split.addWidget(views)
        row=QHBoxLayout(views)
        row.setContentsMargins(0,0,0,0)
        row.setSpacing(17)
        self.photo=Panel();self.map=Panel(True)
        row.addWidget(self.photo,12);row.addWidget(self.map,11)

        card=QFrame();card.setObjectName('card')
        col=QVBoxLayout(card)
        col.setContentsMargins(20,13,20,15);col.setSpacing(7)
        header=QHBoxLayout()
        chatIcon=QLabel()
        chatIcon.setPixmap(glyph('chat','#1679ed').pixmap(20,20))
        header.addWidget(chatIcon)
        add(header,'对话','chatTitle')
        header.addSpacing(7)
        self.progress=add(header,'','progress')
        self.pause=button(header,'停止本轮',self.pauseOffice,'pause')
        self.pause.hide()
        header.addStretch()
        self.user=QLabel()
        col.addLayout(header)
        self.reply=QLabel()
        self.history=Conversation()
        col.addWidget(self.history,1)
        self.reply.setWordWrap(True)
        self.reply.setMinimumHeight(30)
        self.age=add(header,'','small')
        composer=QFrame()
        composer.setObjectName('composer')
        bar=QHBoxLayout(composer)
        bar.setContentsMargins(6,5,6,5);bar.setSpacing(6)
        self.entry=QLineEdit()
        self.entry.setMaximumWidth(2200)
        self.entry.setMaxLength(800)
        self.entry.returnPressed.connect(self.submit)
        bar.addWidget(self.entry)
        bar.addWidget(self.ai)
        self.send=button(bar,' 发送',lambda _:self.submit(),'send')
        self.send.setIcon(glyph('send','#ffffff',18))
        col.addWidget(composer)
        card.setMinimumHeight(192)
        bottom=QWidget()
        self.bottomLayout=QHBoxLayout(bottom)
        self.bottomLayout.setContentsMargins(0,0,0,0)
        self.bottomLayout.setSpacing(12)
        self.bottomLayout.addWidget(card,1)
        self.split.addWidget(bottom)
        from execution_panel import ExecutionPanel
        self.trail=ExecutionPanel(self)
        self.trail.closeRequested.connect(lambda:self.records.setChecked(False))
        from skill_panel import SkillsPanel
        self.skillsPane=SkillsPanel(self)
        self.skillsPane.hide()
        from joint_panel import JointPanel
        self.jointPane=JointPanel(self)
        self.jointPane.hide()
        self.joints.toggled.connect(self.toggleJoints)
        self.jointPane.requested.connect(self.startJoint)
        self.jointReceived.connect(self.jointDone)
        self.skills.toggled.connect(self.toggleSkills)
        self.records.toggled.connect(self.toggleTrail)
        self.recordReceived.connect(self.recordEvent)
        self.compact=None
        self.layoutRecords()
        self.split.setSizes([470,318])
        self.split.setStretchFactor(0,3)
        self.split.setStretchFactor(1,2)
        self.session=None
        self.timer=QTimer(self);self.timer.timeout.connect(self.tick);self.timer.start(240)
        self.updateReceived.connect(self.display)
        self.cloudReceived.connect(self.displayCloud)
        self.finished.connect(self.done)
        style_window(self)
        for key,button_view in self.photo.viewButtons.items():
            button_view.clicked.connect(lambda checked=False,v=key:self.officeView(v))
        self.open(True)
        if '--skills' in sys.argv:self.skills.setChecked(True)
        if '--joints' in sys.argv:self.joints.setChecked(True)
    def toggleJoints(self,opened):
        if not opened:self.jointPane.drop()
        if opened:
            self.skills.setChecked(False);self.records.setChecked(False)
            self.jointPane.refresh()
            self.next_joint_poll=0
        self.layoutRecords()
    def toggleSkills(self,opened):
        if opened:self.records.setChecked(False);self.joints.setChecked(False)
        self.layoutRecords()
    def toggleTrail(self,opened):
        if opened:self.skills.setChecked(False);self.joints.setChecked(False)
        self.layoutRecords()
    def layoutRecords(self,*_):
        compact=self.width()<1110
        if compact!=self.compact:
            self.compact=compact
            dock=self.bottomLayout if compact else self.bodyLayout
            dock.addWidget(self.trail)
            dock.addWidget(self.skillsPane)
            dock.addWidget(self.jointPane)
        self.jointPane.setFixedWidth(min(372,max(306,round(self.width()*.268))))
        self.jointPane.setVisible(self.joints.isChecked())
        self.joints.setText(' 关节' if compact else ' 关节调试')
        self.joints.setIcon(glyph('joint','#1478ee' if self.joints.isChecked() else '#475466',18))
        self.joints.setStyleSheet('color:#1267c5;background:#eaf3ff;' if self.joints.isChecked() else '')
        self.skillsPane.setFixedWidth(min(386,max(312,round(self.width()*(.372 if compact else .252)))))
        self.skillsPane.setVisible(self.skills.isChecked())
        self.skills.setIcon(glyph('skills','#1478ee' if self.skills.isChecked() else '#475466',18))
        self.skills.setStyleSheet('color:#1267c5;background:#eaf3ff;' if self.skills.isChecked() else '')
        self.trail.setFixedWidth(min(346,max(286,round(self.width()*(.337 if compact else .236)))))
        self.trail.setVisible(self.records.isChecked())
        if self.records.isChecked():QTimer.singleShot(60,self.trail._bottom)
        self.records.setIcon(glyph('ledger','#1478ee' if self.records.isChecked() else '#475466',18))
        self.records.setStyleSheet('color:#1267c5;background:#eaf3ff;' if self.records.isChecked() else '')
    def recordEvent(self,session,e):
        if self.session is not session:return
        if e['phase']=='running' and self.events and self.events[-1]['phase']=='running' and self.events[-1]['turn']==e['turn'] and self.events[-1]['step']==e['step']:
            self.events[-1]=e
        else:self.events.append(e)
        self.trail.push(e)
    def startRecord(self,text,local=False):
        self.turn+=1
        current=self.turn
        session=self.session
        def report(phase,title,summary='',detail='',step=0):
            if session.closed.is_set() or self.session is not session:return
            event=dict(turn=current,step=step,phase=phase,title=title,summary=summary,detail=detail,ts=time.strftime('%H:%M:%S'))
            self.recordReceived.emit(session,event)
        session.report=report
        try:
            from agent_api import _text
            q=_text(text,800)
        except Exception:q='内容已隐藏'
        if self.target=='real' and not local:q='真机模式 · 纯文字问答'
        report('request',q[:42],'' if len(q)<=42 else q[42:96],q if len(q)>96 else '')
    def officeView(self,view):
        if self.target!='office':return
        if view=='reset':
            self.open(True,office=True)
            return
        session=self.session
        if self.busy:
            session.change_camera(view,lambda u:self.updateReceived.emit(session,u))
        else:
            session.manual_view+=1
            session.view=view
        if view in self.photo.viewButtons:
            self.photo.viewButtons[view].setChecked(True)
        if not self.busy:self.systemEvent('@refresh')
    def pauseOffice(self):
        if self.session and self.busy and self.kind in ('chat','field','joint','board','commit'):
            if self.kind=='commit' and hasattr(self.task,'home'):
                self.task.home.set()
                self.progress.setText('已请求慢速回位，非急停')
                return
            self.session.cancel.set()
            if self.kind=='commit':
                self.session.device.reader.close()
                self.failed=True
                self.session.report('unknown','已断开申请','请使用独立急停并现场核对，未确认停机。')
                self.progress.setText('未确认停机，请现场急停')
                return
            self.session.report('stopped','已请求停止','禁止后续调用，正在核对当前步骤。')
            self.pause.hide()
            self.progress.setText('正在停止')
    def clearView(self,text):
        self.data=None
        self.age.setText('')
        for panel in (self.photo,self.map):panel.setData(None,text)
    def note(self,text,evidence=()):
        self.reply.setText(text)
        src={'office':'办公室模拟','real':'真机只读','off':'已断开'}[self.target]
        if self.target=='real' and getattr(self,'kind','')=='commit':src='真机 · 手动请求'
        if not evidence or 'API 成功' not in evidence[0]:src+=' · 本地'
        self.history.answer(text,evidence or ('界面状态提示',),src)
    def configure(self):
        from unified_settings import Settings
        Settings(self).exec_()
    def showAI(self):
        self.ai.setText('AI · 开' if self.model_on else 'AI · 关')
        self.ai.setStyleSheet('background:#e5f0fe;color:#145db4;border-radius:14px;' if self.model_on else '')
        self.ai.setToolTip('仅发本次手输文字，不传现场信息。' if self.target=='real' else '对话使用已配置的模型，附本场景最近对话和模拟状态，不发图片。关闭后不处理对话。')
    def toggleAI(self):
        if not self.session or self.busy:return
        self.model_on=not self.model_on
        if self.session.simulated:self.sim_ai=self.model_on
        self.showAI()
        if self.skills.isChecked():self.skillsPane.refresh()
        self.note(('API 已开启，仅发送本次手输文字，不传现场数据。' if self.target=='real' else 'API 已开启，对话使用模拟状态和近期上下文，不发送画面。') if self.model_on else 'API 已关闭，对话不会执行动作。')
    def selectTarget(self,key):
        if key=='real':return self.configure()
        if key not in ('office','off'):return
        if self.target==key and not self.failed:return
        self.open(True if key=='office' else None)
    def open(self,sim,profile=None,office=False):
        if sim is False and profile is None:return self.configure()
        office=sim is True
        try:
            if office:
                from office_session import OfficeSession
                next_session=OfficeSession()
            else:next_session=None if sim is None else self.factory(False,profile)
        except (ValueError,OSError):
            self.note('无法打开目标，请核对连接设置和密钥文件。')
            return
        if self.session:
            if self.busy and self.kind in ('chat','field','joint','board','commit'):
                self.session.cancel.set()
                self.session.report('stopped','会话已切换','旧结果失效，未确认的动作不计为成功。')
            self.session.close()
        self.target='office' if office else 'off' if sim is None else 'real'
        self.session=next_session
        self.jointPane.reset()
        self.next_joint_poll=time.monotonic()+2
        if sim is False and hasattr(next_session.device.reader,'state_only'):
            next_session.device.reader.state_only=self.state_only
            next_session.device.reader.keep_state=bool(self.state_only and getattr(self,'keep_state',False))
        self.retry_state=False
        self.backoff=0
        if next_session:
            next_session.memory=[]
            if not hasattr(next_session,'cancel'):next_session.cancel=threading.Event()
        self.pause.hide()
        self.scene.setMenu(self.officeMenu)
        self.photo.segments.setVisible(office)
        if office:
            next_session.view='overview' if '--overview' in sys.argv else 'head'
            self.photo.viewButtons[next_session.view].setChecked(True)
        self.photo.office_view=next_session.view if office else ''
        self.map.office=office
        self.map.real=sim is False
        self.map.cloud=None
        self.map.cloud_status='未接入激光点云'
        self.cloud_due=0
        self.cloud_busy=False
        self.address=profile.address if profile else ''
        self.state.setToolTip(self.address)
        self.state.setMinimumWidth(0)
        self.state.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Preferred)
        self.state.setMaximumWidth(310 if self.address else 190)
        self.state.parentWidget().layout().setStretchFactor(self.state,3)
        self.history.source={'office':'办公室模拟','real':'真机只读','off':'已断开'}[self.target]
        self.mode.setToolTip('选择连接目标')
        self.entry.setEnabled(sim is not None)
        self.entry.setReadOnly(False)
        self.send.setEnabled(sim is not None)
        self.settings.setEnabled(True)
        self.progress.clear()
        self.model_on=bool(sim and self.sim_ai)
        self.ai.setVisible(sim is not None)
        self.ai.setEnabled(True)
        self.showAI()
        self.busy=self.failed=False
        self.pending=None
        self.mode.setText('仿真   ·   Gala Office' if office else '已断开' if sim is None else '真机   ·   正在连接')
        self.mode.setToolTip('当前连接状态')
        self.scene.setVisible(sim is not None)
        if sim is False:
            readonly=QMenu(self.scene)
            readonly.addAction('采集状态样本',lambda:self.dispatch('field','采集状态样本'))
            readonly.addAction('运控与权限预检',lambda:self.dispatch('field','运控与权限预检'))
            readonly.addAction('检查旧版单肩通道',lambda:self.dispatch('field','检查单肩执行通道'))
            readonly.addAction('原厂预置动作核验',lambda:self.dispatch('field','原厂预置动作核验'))
            readonly.addSeparator()
            readonly.addAction('查看只读状态',lambda:self.systemEvent('@state'))
            if not getattr(next_session.device.reader,'state_only',False):
                readonly.addAction('刷新传感器',lambda:self.systemEvent('@refresh'))
            elif type(self) is Desk or getattr(self,'arm_menu',False):
                request=readonly.addAction('手臂调试申请 · 不用相机')
                request.setCheckable(True)
                request.toggled.connect(lambda on:self.armRequests(next_session,on))
            self.scene.setMenu(readonly)
        self.scene.setText('现场实测' if sim is False else '视角')

        self.setState('本机模拟' if sim else '正在连接')
        self.user.clear();self.entry.clear()
        if self.skills.isChecked():self.skillsPane.refresh()
        if sim is None:
            self.clearView('已断开')
            self.state.clear()
            self.entry.setPlaceholderText('请在设置中连接仿真或真机')
            self.note('已断开，历史消息仅供回看。')
            return
        self.entry.setPlaceholderText('告诉我你想做什么' if office else '仅文字问答，开启 API 后发送手输内容，不传现场数据')
        self.clearView('正在载入 Gala Office' if office else '等待真机画面')
        if not office and getattr(next_session.device.reader,'state_only',False):
            self.clearView('仅查看状态 · 相机已停用')
            self.joints.setChecked(True)
        self.reply.setText('正在观察…')
        self.systemEvent('@open')
    def armRequests(self,s,on):
        if self.session is not s or self.target!='real' or not s.device.reader.state_only:return
        self.jointPane.drop()
        if self.busy and self.kind=='commit' and not on:self.pauseOffice()
        s.device.reader.request_arm=bool(on)
        self.history.source='真机 · 手臂申请' if on else '真机只读'
        self.mode.setText('真机   ·   人工申请' if on else '真机   ·   只读连接')
        self.joints.setChecked(True)
        self.note('不取图。需现场防护与独立授权，请先预检。' if on else '已关闭手臂申请。')
    def setState(self,label):
        txt=(self.address+'   ·   '+label) if self.address else label
        self.state.setToolTip(txt)
        self.fitState()
    def fitState(self):
        txt=self.state.toolTip()
        if self.target=='office':txt=txt.split(' · ')[-1]
        width=max(0,self.state.width()-2)
        self.state.setText(self.state.fontMetrics().elidedText(txt,Qt.ElideMiddle,width) if width>46 else '')
    def resizeEvent(self,event):
        super().resizeEvent(event)
        if hasattr(self,'target'):
            self.layoutRecords()
            QTimer.singleShot(0,self.fitState)
    def submit(self,text=None):
        # A typed string can never impersonate a lifecycle event or a menu button.
        self.dispatch('chat',text if isinstance(text,str) else self.entry.text().strip())
    def systemEvent(self,code):
        if code in ('@open','@refresh','@state','@joint-state'):self.dispatch('system',code)
    def startJoint(self,target):
        if self.target!='office' or self.busy or self.failed:return
        self.dispatch('joint',target)
    def jointDone(self,s,target,text):
        if self.session is s:
            from board_preview import Permit
            if type(target)==Permit and self.joints.isChecked():self.jointPane.offer=target
            if isinstance(target,str) and target:
                self.jointPane.drop()
                self.jointPane.commit.setText(target)
            self.jointPane.receipt.setText(text)
    def jointEvent(self,s,target,emit):
        from joint_panel import title
        from native.joint_trial import trial
        label=title(target.axis)
        s.report('selected',label+' · 仿真单轴',f'绝对目标 {target.degrees:.2f}°，到达后回位',step=1)
        r=s.worker.submit(trial,s,target.axis,target.degrees,emit,s.report).result()
        if s.closed.is_set():return
        sent=r.get('sent',0)
        info=f"SDK2 隔离回环 · 发送 {sent}，接收 {r.get('received',0)}，应用 {r.get('applied',0)}，释放 {r.get('released',0)}。"
        msg=r['message']
        if r['ok']:
            detail=f"{label}  {r['start']:.2f}° → {r['peak']:.2f}° → {r['end']:.2f}° · 偏差 {abs(r['error']):.4f}°"
        else:
            detail='未确认回位，请核对当前姿态。' if sent else '未发动作。'
        s.report('feedback' if r['ok'] else 'unknown' if sent else 'denied',label,msg,info+'\n'+detail,step=1)
        self.jointReceived.emit(s,target,detail if r['ok'] else msg+detail)
        emit(Update(None,None,'',answer=msg,evidence=(info,detail,'仅仿真运动学回读，不证明真机精度。')))
    def boardEvent(self,s,target,emit):
        from board_preview import send_preview
        s.report('selected','板端预检',f'q{target.axis} · {target.goal:.2f}° · {target.speed:.1f}°/s，仅核对目标。',step=1)
        r=send_preview(s,target)
        if s.closed.is_set():return
        msg=r['message']
        detail=r.get('detail','未确认板端接收，未发运动命令。')
        s.report('feedback' if r['ok'] else 'unknown','预检回执' if r['ok'] else '预检未完成',msg,detail,step=1)
        self.jointReceived.emit(s,r.get('permit',r.get('blocked','预检未完成')),'上次预检 · '+msg+' '+detail)
        emit(Update(None,None,'',answer=msg,evidence=(detail,)))
    def commitEvent(self,s,offer,emit):
        from board_preview import submit_once
        s.report('selected','申请单关节执行','右臂关节同步试调，不自动重试。',step=1)
        phase,msg=submit_once(s,offer)
        if s.closed.is_set():return
        s.report(phase,'现场执行回执',msg,step=1)
        self.jointReceived.emit(s,None,msg)
        monitor_only=phase=='unknown' and getattr(self,'step_panel',False) and s.device.reader.state_only
        if phase=='unknown':
            s.device.reader.request_arm=False
            if monitor_only:s.device.reader.step_used=True
            else:s.device.reader.close()
        emit(Update(None,None,'请现场核对' if phase=='unknown' else '',answer=msg,failed=phase=='unknown' and not monitor_only,
                    evidence=('本地人工申请，不经模型。',)))
    def dispatch(self,kind,text):
        if self.session is None or not text:return
        if self.busy:
            if self.kind=='system' and self.task in ('@refresh','@joint-state') and kind not in ('system','joint','board','commit'):
                self.pending=(kind,text)
                self.progress.setText('等待新画面')
            return
        chat=kind=='chat'
        session=self.session
        scene=self.target
        if kind in ('chat','field'):self.startRecord(text,kind=='field')
        if kind=='commit':
            self.pause.setText('慢速回位')
            from board_preview import Permit,ShoulderStep
            if (scene!='real' or session.simulated or self.failed or type(text) not in (Permit,ShoulderStep)
                or not text.valid(session,text.target)):return
            self.startRecord('右臂往返 · '+' / '.join(f'{v:+.2f}°' for v in text.target.goal) if type(text)==ShoulderStep else
                             f'申请执行 q{text.target.axis} · {text.target.goal:.2f}°',True)
            self.jointPane.receipt.setText('正在执行；慢速回位不是急停。')
            self.jointPane.editor.setEnabled(False)
        if kind=='board':
            from board_preview import Preview
            if scene!='real' or session.simulated or type(text)!=Preview or self.failed:return
            self.startRecord(f'板端预检 q{text.axis} · {text.goal:.2f}°',True)
            self.jointPane.receipt.setText('等待板端核对目标，未发动作…')
            self.jointPane.editor.setEnabled(False)
        if kind=='joint':
            from joint_panel import Target,title
            if scene!='office' or not session.simulated or type(text) is not Target:return
            self.startRecord(f'试调{title(text.axis)} {text.degrees:.2f}°',True)
            self.jointPane.receipt.setText('正在检查关节范围和碰撞…')
        if kind=='field' and self.failed:
            session.report('denied','连接异常','请先重新连接。')
            self.note('真机连接异常，未开始实测。请重新连接。')
            return
        if chat:
            self.history.question(text)
            self.entry.clear()
            if not self.model_on:
                session.report('denied','API 已关闭','未发送请求或执行动作。')
                self.note('API 已关闭，没有发送请求或执行动作。',('API 关闭 · 未请求',))
                return
            if scene=='office':session.turn_view=session.manual_view
        self.busy=True
        self.task=text
        self.kind=kind
        self.pause.setVisible(kind in ('chat','field','joint','board','commit'))
        if kind!='system':session.cancel.clear()
        if kind!='system' or text not in ('@refresh','@joint-state'):
            self.reply.setText('…')
            self.progress.setText('正在准备 API 请求' if chat else '核对仿真姿态' if kind=='joint' else '正在观察')
            self.send.setEnabled(False)
            self.entry.setReadOnly(True)
            self.scene.setEnabled(scene=='office')
            self.ai.setEnabled(False)
        available=not self.failed
        def emit(u):self.updateReceived.emit(session,u)
        def job():
            try:
                if chat:run_turn(session,scene,text,emit,available=available)
                elif kind=='field' and scene=='real':self.fieldEvent(session,text,emit)
                elif kind=='board' and scene=='real':self.boardEvent(session,text,emit)
                elif kind=='commit' and scene=='real':self.commitEvent(session,text,emit)
                elif kind=='joint' and scene=='office':self.jointEvent(session,text,emit)
                elif kind=='system' and text=='@joint-state' and scene=='real':
                    session.run('@state',lambda u:emit(u) if u.failed or self.retry_state else None)
                else:session.run(text,emit)
            except Exception:
                if not session.closed.is_set():
                    if kind in ('chat','field','joint','board','commit'):
                        session.report('unknown','本轮中断','执行结果未知，已停止后续操作。')
                        emit(Update(None,None,'',answer='本轮未完成，已停止后续操作。请检查连接。'))

                    else:emit(Update(None,None,'已暂停',answer='本次观察失败，请重新连接或重置模拟。',failed=True))
            finally:
                if self.session is session:self.finished.emit(session)
        threading.Thread(target=job,daemon=True).start()
    def fieldEvent(self,session,text,emit):
        if session.simulated or session.closed.is_set():return
        from field_check import FieldCheck
        if not hasattr(session,'field_check'):session.field_check=FieldCheck(session)
        check=session.field_check
        from arm_site import inspect_arm
        actions={'采集状态样本':check.collect,'运控与权限预检':check.preflight,'原厂预置动作核验':check.request_preset,
                 '检查单肩执行通道':lambda:inspect_arm(session)}
        session.report('selected',text,'本机核验 · 不发给模型',step=1)
        if session.cancel.is_set() or session.closed.is_set():return
        result=actions[text]()
        if session.closed.is_set():return
        if text=='检查单肩执行通道':
            self.jointReceived.emit(session,None,'本次预检 · '+result['message'])
        facts=list(result.get('evidence',[]))
        facts.extend('缺少 '+x for x in result.get('missing',[]))
        session.report('feedback' if result['ok'] else 'denied',text,result['message'],'\n'.join(facts),step=1)
        lost=result['code'] in ('OFFLINE','TIMEOUT','STALE','INVALID')
        emit(Update(None,None,'请重新连接' if lost else '',answer=result['message'],failed=lost,evidence=tuple(facts)))
    def display(self,session,u):
        if self.session is not session:return
        self.progress.setText(u.progress)
        if u.answer and (self.kind!='system' or self.task!='@refresh' or self.reply.text()!=u.answer):
            self.note(u.answer,u.evidence or ('本轮未生成测量或动作。',))
        if u.failed:
            if (self.target=='real' and self.kind=='system' and self.task in ('@joint-state','@open')
                    and getattr(session.device.reader,'keep_state',False)
                    and getattr(session.device.reader.issue,'stage',None)==2 and not session.device.reader.closed.is_set()):
                session.device.reader.request_arm=False
                self.jointPane.drop()
                self.retry_state=True
                self.backoff=min(10,self.backoff+2)
                self.next_joint_poll=time.monotonic()+self.backoff
                self.mode.setText('真机   ·   自动重连中')
                self.setState('等待读数')
                return
            if self.target=='real':self.mode.setText('真机   ·   结果未知' if self.kind=='commit' else '真机   ·   连接失败')
            self.failed=True
            self.map.cloud=None
            self.map.cloud_status='连接已停止'
            self.clearView('无可用画面')
            self.setState(u.status)
            return
        if self.retry_state and self.task=='@joint-state' and u.answer:
            self.retry_state=False
            self.backoff=0
            session.problem=''
            session.stage_results[2]=('已恢复',True)
            session.stage_results[3]=('已跳过',True)
            self.setState('仅关节状态')
        if u.f is not None:
            # Keep the action receipt above, but never paint an obsolete camera
            # frame over a newer click, even at the end of an action.
            if self.target=='office' and u.f.view!=session.view:return
            self.failed=False
            if not u.f.fresh():
                self.clearView('画面已过期')
                self.note('画面已过期，等待下一帧。')
                return
            self.data=u
            if self.target=='office':
                self.photo.office_view=getattr(u.f,'view','head')
                self.photo.viewButtons.get(self.photo.office_view,self.photo.viewButtons['overview']).setChecked(True)
            for panel in (self.photo,self.map):panel.setData(u)
            self.age.setText('相机已关闭' if not u.f.camera_ok else f'第 {u.f.seq} 帧' if u.f.demo else '刚刚更新')
        if u.status and (u.f is not None or (self.kind=='system' and self.task in ('@state','@open')) or not u.status.startswith('模拟暂停')):
            self.setState(u.status)
    def done(self,session):
        if self.session is not session:return
        self.pause.hide()
        self.pause.setText('停止本轮')
        if self.kind=='commit' and getattr(self,'step_panel',False) and self.target=='real':
            session.device.reader.request_arm=False
        if self.target=='real' and not self.failed and not self.retry_state:
            self.mode.setText('真机   ·   人工申请' if getattr(session.device.reader,'request_arm',False) else '真机   ·   只读连接')
            if getattr(self,'step_panel',False):self.mode.setText('真机   ·   手动发送' if getattr(session.device.reader,'step_bound',False) else '真机   ·   只读连接')
        if self.kind=='chat' and self.reply.text()=='…' and session.closed.is_set():
            self.note('连接已中断，未确认结果。请重置模拟。')
            self.failed=True
            self.clearView('连接已中断')
        self.busy=False
        if self.joints.isChecked():self.jointPane.refresh()
        if self.skills.isChecked():self.skillsPane.refresh()
        self.send.setEnabled(True)
        self.entry.setReadOnly(False)
        self.scene.setEnabled(True)
        self.ai.setEnabled(True)
        self.settings.setEnabled(True)
        self.progress.clear()
        if self.task!='@joint-state':
            self.next_read=time.monotonic()+(1.5 if self.target=='office' else 3 if session.simulated else 6)
        if self.pending:
            t=self.pending
            self.pending=None
            self.dispatch(*t)
        elif self.target=='office' and not self.failed and (not self.data or self.data.f.view!=session.view):
            self.systemEvent('@refresh')
    def displayCloud(self,session,cloud,msg):
        if session is not self.session or session.closed.is_set():return
        self.cloud_busy=False
        if self.failed:return
        self.map.cloud=cloud
        self.map.cloud_status=msg
        self.map.update()
    def readCloud(self,now):
        session=self.session
        profile=getattr(session.device.reader,'profile',None)
        if not profile or not profile.cloud_path or self.failed or len(session.checks)<3:return
        if self.map.cloud is not None and not self.map.cloud.fresh(2.):
            self.map.cloud=None
            self.map.cloud_status='点云已过期，等待更新'
            self.map.update()
        if self.cloud_busy or now<self.cloud_due:return
        self.cloud_busy=True
        self.cloud_due=now+.4
        def read():
            cloud=None
            msg='点云已过期，等待更新'
            try:
                from cloud_input import read_cloud
                cloud=read_cloud(profile.cloud_path,max_age_s=2.)
            except Exception:
                msg='无有效点云，请检查文件、坐标系和时间戳'
            if not session.closed.is_set():self.cloudReceived.emit(session,cloud,msg)
        threading.Thread(target=read,daemon=True).start()
    def tick(self):
        if self.session is None:return
        now=time.monotonic()
        if self.joints.isChecked():
            self.jointPane.refresh()
            if self.target=='real' and not self.busy and not self.failed and now>=self.next_joint_poll:
                self.next_joint_poll=now+2.5
                self.systemEvent('@joint-state')
        if self.target=='real' and self.retry_state:
            if not self.busy and now>=self.next_joint_poll:
                self.next_joint_poll=now+2.5
                self.systemEvent('@joint-state')
            return
        if self.target=='real':self.readCloud(now)
        if self.target=='office' and self.data and self.data.f.view==self.session.view:return
        if self.data and not self.data.f.demo:
            if not self.data.f.fresh():
                self.clearView('画面已过期，等待更新')
                if '米' in self.reply.text():self.note('上次测量已过期。')
            else:self.age.setText('取景于 '+str(int(now-self.data.f.stamp))+' 秒前')
        if not self.session.simulated and not getattr(self.session.device.reader,'camera',True):return
        if not self.busy and not self.failed and now>=self.next_read:self.systemEvent('@refresh')
    def closeEvent(self,event):
        self.timer.stop()
        if self.session:self.session.close()
        event.accept()

def app():
    QApplication.setAttribute(Qt.AA_EnableHighDpiScaling, True)
    qt=QApplication(sys.argv)
    default=QFont('Microsoft YaHei UI')
    default.setStyleStrategy(QFont.PreferAntialias|QFont.NoSubpixelAntialias)
    qt.setFont(default)
    return qt

if __name__=='__main__':
    qt=app()
    view=Desk()
    view.show()
    view.entry.setFocus()
    sys.exit(qt.exec_())
