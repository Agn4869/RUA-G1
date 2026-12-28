from pathlib import Path
import os,sys,time,threading
HERE=Path(__file__).resolve().parent
BASE=HERE/'desk'
os.chdir(BASE)
sys.path[:0]=[str(HERE),str(BASE/'unified'),str(BASE)]
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import secure_ai
import joint_panel,board_preview
import skill_panel,desk
from link import virtual_turn
desk.run_turn=virtual_turn
from desk import Desk,app
from backend import connect
from link import Reader,PROFILE,connect_virtual,np
from PyQt5.QtWidgets import *
from PyQt5.QtCore import QTimer,QSignalBlocker
from unified_settings import Settings
from orbit33 import View,geometry

class Panel(joint_panel.JointPanel):
    def refresh(self):
        super().refresh()
        if self.host.local and self.host.session:
            self.mode.setText('虚拟 G1  ·  双臂调试')
            self.emergency.hide()
            if not self.host.busy:self.step.setText(('发送左臂试调' if self.axis<22 else '发送右臂试调') if not self.session.device.reader.step_used else '等待回执')
            if self.host.failed:self.status.setText('虚拟设备已断开')
joint_panel.JointPanel=Panel

class Main(Desk):
    step_panel=True
    keep_state=True
    arm_menu=False
    initializing=True
    switching=False
    orbit=None
    local=False
    lastpoll=0
    reading=False
    def __init__(self):
        super().__init__(lambda sim,p:connect_virtual(PROFILE))
        self.initializing=False
        self.state_only=False
        self.setWindowTitle('RUA   /   G1 工作台   ·   3.7')
        self.stack=QStackedWidget()
        self.normal=self.split.replaceWidget(0,self.stack)
        self.stack.addWidget(self.normal);self.stack.setMinimumHeight(245);self.stack.show();self.normal.show()
        self.stage=QWidget();self.stack.addWidget(self.stage)
        self.col=QVBoxLayout(self.stage);self.col.setContentsMargins(0,0,0,0)
        self.bar=QHBoxLayout();self.col.addLayout(self.bar)
        self.msg=QLabel();self.bar.addWidget(self.msg,1)
        for i,n in enumerate(['右臂','全身','右腕','左臂','左腕']):
            b=QPushButton(n);b.clicked.connect(lambda _,i=i:self.orbit.preset(i));self.bar.addWidget(b)
        self.clock=QTimer(self);self.clock.timeout.connect(self.animate);self.clock.start(50)
        self.split.setSizes([480,256])
        self.settings.setText('连接与设置')
        self.settings.clicked.disconnect()
        menu=QMenu(self.settings);self.settings.setMenu(menu)
        menu.addAction('本机 · 虚拟 G1',lambda:self.open(False,PROFILE))
        menu.addAction('切换到真机',lambda:self.window().select(1))
        menu.addSeparator();menu.addAction('AI 设置',lambda:self.configure(1))
        menu.addAction('断开连接',lambda:self.open(None))
        self.joints.setEnabled(False)
        self.joints.setToolTip('查看设备姿态与关节调试')
        self.clearView('请从「连接与设置」选择设备')
    def layoutRecords(self,*args):
        super().layoutRecords(*args)
        if self.compact and self.joints.isChecked():self.bodyLayout.addWidget(self.jointPane)
    def blocked(self):
        return (self.busy and self.kind!='system') or bool(self.pending) or (self.session and getattr(self.session.device.reader,'step_used',False) and self.busy)
    def configure(self,page=0):
        if self.blocked():return
        dlg=Settings(self);dlg.sim.hide();dlg.page(1);dlg.exec_()
    def selectTarget(self,key):
        if key=='off':self.open(None)
        elif key=='real':self.window().select(1)
    def open(self,sim,profile=None,office=False):
        if self.initializing:return super().open(None)
        if self.blocked() or sim is True:return
        if sim is False and profile is not PROFILE:return self.window().select(1)
        self.change(profile,False)
    def change(self,profile,on):
        old=self.session
        self.switching=True
        self.state_only=on
        try:
            super().open(False if profile else None,profile)
            if profile and self.session is old:
                self.note('无法连接。请确认对应设备已启动。')
                with QSignalBlocker(self.joints):self.joints.setChecked(self.stack.currentIndex()==1)
                return
            self.local=profile is PROFILE;self.profile=profile
            self.joints.setEnabled(bool(profile))
            with QSignalBlocker(self.joints):self.joints.setChecked(on)
            p=self.jointPane;p.trial=None
            for spin,_ in p.offsets:
                with QSignalBlocker(spin):spin.setValue(0)
            p.choice.setChecked(True);p.step.hide();p.back.hide();p.adjust.hide()
            self.scene.hide()
            if self.local:
                self.map.real=False;self.history.source='虚拟 G1'
                self.mode.setText('虚拟 G1  ·  正在连接')
                self.entry.setPlaceholderText('开启 AI 后可发送技能例句，关节试调由面板手动发送')
                self.ai.setToolTip('开启后向配置的模型发送对话、虚拟关节与头部观测摘要，可执行虚拟设备技能。')
            if on and not self.orbit:
                self.orbit=View(geometry());self.orbit.preset(1);self.col.insertWidget(0,self.orbit,1)
            self.stack.setCurrentIndex(int(on));self.stack.currentWidget().show()
            super().toggleJoints(on)
            self.animate()
        finally:self.switching=False
    def toggleJoints(self,on):
        if self.switching or not self.session:return
        if self.blocked():
            with QSignalBlocker(self.joints):self.joints.setChecked(not on)
            self.note('请等待当前操作结束。');self.layoutRecords();return
        self.change(self.profile,on)
    def walk(self,key):
        if not self.local or not self.session or not isinstance(self.session.device.reader,Reader):return
        from link import query,Update
        s=self.session;r=s.device.reader
        if key=='stop':
            if self.busy and self.kind=='walk':
                threading.Thread(target=query,args=(r.address,b'STOP_WALK\n'),daemon=True).start()
            return
        if self.busy or self.failed:return
        self.busy=True;self.kind='walk';self.task='walk';self.progress.setText('虚拟 G1 · 正在检查步态和路径')
        self.skillsPane.refresh()
        def move():
            try:
                msg=query(r.address,('WALK '+key+'\n').encode()).decode()
                s.catalog();s.ask('state')
                f=None if r.state_only else r.read()
                self.updateReceived.emit(s,Update(f,None,'虚拟 G1',answer=msg))
            except Exception:self.updateReceived.emit(s,Update(None,None,'',answer='设备通信中断，行走结果未知。'))
            finally:self.finished.emit(s)
        threading.Thread(target=move,daemon=True).start()
    def toggleAI(self):
        if not self.local:return super().toggleAI()
        if self.busy or not self.session:return
        self.model_on=not self.model_on;self.showAI()
        self.ai.setToolTip('仅虚拟设备 · 对话及仿真观测摘要会发给配置的模型')
        self.note('AI 已开启，发送对话与仿真观测摘要，可调用虚拟设备技能。' if self.model_on else 'AI 已关闭。')
        self.skillsPane.refresh()
    def note(self,text,evidence=()):
        if text in ("虚拟 G1 · 相机和关节已连接。", "已断开，历史消息仅供回看。"):
            self.reply.setText(text)
            return
        if not self.local:return super().note(text,evidence)
        self.reply.setText(text);self.history.answer(text,evidence or ('设备回执',),'虚拟 G1')
    def done(self,s):
        super().done(s)
        if self.session is s and self.local:
            self.mode.setText('虚拟 G1  ·  '+('连接异常' if self.failed else '关节调试' if self.joints.isChecked() else '已连接'))
    def readCloud(self,now):
        if not self.local and not self.joints.isChecked():super().readCloud(now)
    def animate(self):
        if not self.orbit or not self.session or self.stack.currentIndex()!=1:return
        s=self.session;dev=s.device
        if self.local and not self.reading and time.monotonic()-self.lastpoll>.075 and not self.failed:
            self.lastpoll=time.monotonic();self.reading=True
            def poll():
                try:s.ask('state')
                except Exception:pass
                finally:self.reading=False
            threading.Thread(target=poll,daemon=True).start()
            self.next_joint_poll=time.monotonic()+2
        a=dev.current
        if self.failed or not a.link or len(a.q)<29 or not np.isfinite(a.q[:29]).all() or time.monotonic()-dev.state_time>5 or dev.state_delay>5:
            self.msg.setText('等待有效关节回读');self.orbit.clear();self.orbit.dirty=True;return
        self.msg.setText(('虚拟 G1' if self.local else '物理 G1')+f'  ·  回读 {time.monotonic()-dev.state_time:.1f} 秒前    左键旋转 / 右键平移 / 滚轮缩放')
        self.orbit.draw(np.array(a.q[:29]))
    def closeEvent(self,e):
        if self.busy and self.kind in ('walk','commit'):
            self.note('请先停止行走或等待试调结束。');e.ignore();return
        self.clock.stop()
        if self.orbit:self.orbit.r.close()
        super().closeEvent(e)

if __name__=='__main__':
    from lab_shell import launch
    launch(Main,app,PROFILE)
