"""Isolated simulation dialog. No transport or hardware access."""
import time

from PyQt5.QtCore import Qt,QEvent,QTimer,pyqtSignal
from PyQt5.QtGui import QImage,QPixmap
from PyQt5.QtWidgets import (QApplication,QDialog,QLabel,QVBoxLayout,QHBoxLayout,
                             QPushButton,QDoubleSpinBox,QCheckBox)

from sim.walk import Gait,mj
from sim.continuous_walk import WalkTrial


class TrialDialog(QDialog):
    receipt=pyqtSignal(dict)

    def __init__(self,parent=None,*,embedded=False):
        super().__init__(parent)
        self.embedded=embedded
        if embedded:
            self.setWindowFlags(Qt.Widget)
        self.setWindowTitle("G1 连续行走 · MuJoCo 平地仿真")
        self.setStyleSheet("QDialog{background:#f5f8fc} QLabel,QCheckBox{color:#193752;font:14px 'Microsoft YaHei'}"
                           "QPushButton{padding:9px;border:1px solid #b6cde4;background:white;border-radius:6px}"
                           "QPushButton:pressed{background:#b8deff} QPushButton:disabled{color:#95a1b0}")
        layout=QVBoxLayout(self)
        layout.addWidget(QLabel("仅仿真   /   独立平地场景，使用模拟位姿与障碍信号，不连接机器人"))
        self.view=QLabel()
        self.view.setAlignment(Qt.AlignCenter)
        layout.addWidget(self.view)
        self.status=QLabel()
        layout.addWidget(self.status)
        row=QHBoxLayout()
        layout.addLayout(row)
        self.buttons={}
        self.active=None
        for key,text in (("left","按住左转"),("forward","按住前进"),("back","按住后退"),("right","按住右转")):
            b=QPushButton(text)
            b.setAutoRepeat(False)
            self.buttons[key]=b
            b.pressed.connect(lambda k=key:self.manual(k))
            b.released.connect(lambda k=key:self.release(k))
            row.addWidget(b)
        stop=QPushButton("停止  Esc")
        stop.setStyleSheet("background:#bb3838;color:white")
        stop.clicked.connect(self.cancel)
        row.addWidget(stop)
        row=QHBoxLayout()
        layout.addLayout(row)
        row.addWidget(QLabel("模拟 Agent 目标"))
        self.distance=QDoubleSpinBox()
        self.distance.setRange(.3,3.)
        self.distance.setSingleStep(.1)
        self.distance.setValue(2.)
        self.distance.setSuffix(" 米")
        row.addWidget(self.distance)
        self.go=QPushButton("下达一次前进目标")
        self.go.clicked.connect(self.advance)
        row.addWidget(self.go)
        self.block=QCheckBox("模拟障碍")
        self.block.toggled.connect(lambda on:self.halt("blocked") if on else None)
        row.addWidget(self.block)
        self.reset=QPushButton("复位")
        self.reset.clicked.connect(self.initialize)
        row.addWidget(self.reset)
        if embedded:
            for b in (*self.buttons.values(),self.distance,self.go,self.reset):
                b.hide()
            row.itemAt(0).widget().setText("文字控制   ·   改成 1 米 / 再走 0.5 米 / 进度 / 停")
            stop.setText("停止行走")
        self.gait=Gait()
        self.model=self.gait.m
        if embedded:
            self.model.vis.quality.offsamples=0
            self.model.vis.quality.shadowsize=256
        self.data=mj.MjData(self.model)
        self.camera=mj.MjvCamera()
        self.camera.azimuth=128
        self.camera.elevation=-17
        self.camera.distance=2.35
        self.timer=QTimer(self)
        self.timer.setTimerType(Qt.PreciseTimer)
        self.timer.timeout.connect(self.update_sim)
        self.renderer=None
        self.initialize()
        self.timer.start(20)

    def initialize(self):
        self.active=None
        self.trial=WalkTrial(self.gait)
        self.last=time.monotonic()
        self.draw()

    def draw(self):
        t=self.trial
        self.data.qpos[:7]=t.q
        self.data.qpos[self.gait.qa]=t.joints
        mj.mj_forward(self.model,self.data)
        self.camera.lookat[:]=[*t.q[:2],.69]
        if self.renderer is None:
            h,w=(216,360) if self.embedded else (360,600)
            self.renderer=mj.Renderer(self.model,h,w)
        self.renderer.update_scene(self.data,camera=self.camera)
        if self.embedded:
            for flag in (mj.mjtRndFlag.mjRND_SHADOW,mj.mjtRndFlag.mjRND_REFLECTION):
                self.renderer.scene.flags[flag]=0
        image=self.renderer.render()
        pix=QPixmap.fromImage(QImage(image.data,image.shape[1],image.shape[0],image.strides[0],QImage.Format_RGB888))
        if self.embedded:
            pix=pix.scaledToWidth(600,Qt.SmoothTransformation)
        self.view.setPixmap(pix)
        labels=dict(passed="新目标已越过，原地停步",idle="就绪",moving="连续行走中",stopping="正在停步",cancelled="已取消",
                    stale="输入中断",blocked="障碍停步",released="松手停步",drift="偏离目标",
                    missed="未达到目标精度",arrived="已到达",timeout="已超时",
                    simulation="仿真异常",unsettled="未确认稳定",focus="窗口失焦")
        text=labels.get(t.reason if t.state in ("stopped","fault") else t.state,t.state)
        goal=f"目标 {t.goal:.2f} m  ·  " if t.goal is not None else ""
        self.status.setText(f"{goal}{text}    ·    前向 {t.forward:+.2f} m    左向 {t.lateral:+.2f} m    仿真时间 {t.steps*.02:.2f} s")
        ready=t.state in ("idle","stopped")
        self.go.setEnabled(ready)
        self.distance.setEnabled(ready)
        self.reset.setEnabled(ready or t.state=="fault")
        for key,b in self.buttons.items():
            b.setEnabled(ready or self.active==key)

    def manual(self,key):
        if self.block.isChecked() or self.trial.state not in ("idle","stopped"):
            return
        self.trial.begin(key,self.trial.request_id+1)
        self.active=key
        self.last=time.monotonic()

    def release(self,key):
        if self.active==key:
            self.halt("released")

    def halt(self,reason):
        self.active=None
        self.trial.stop(reason)

    def cancel(self):
        self.active=None
        self.trial.request(dict(op="cancel",id=self.trial.request_id))

    def advance(self):
        if self.block.isChecked() or self.trial.state not in ("idle","stopped"):
            return
        self.advance_to(self.trial.request_id+1,self.distance.value())

    def advance_to(self,rid,meters):
        self.trial.request(dict(op="advance",id=rid,meters=meters))
        self.last=time.monotonic()

    def event(self,event):
        if event.type()==QEvent.WindowDeactivate and hasattr(self,"trial"):
            self.halt("focus")
        return super().event(event)

    def keyPressEvent(self,event):
        if event.key()==Qt.Key_Escape:
            self.cancel()
            return
        super().keyPressEvent(event)

    def update_sim(self):
        t=self.trial
        if t.state not in ("moving","stopping"):
            return
        now=time.monotonic()
        if self.embedded and (not self.isVisible() or not self.window().isActiveWindow()):
            self.halt("focus")
        fresh=now-self.last<.3 and self.window().isActiveWindow()
        self.last=now
        try:
            t.tick(fresh=fresh,clear=not self.block.isChecked(),
                   held=bool(self.active and self.buttons[self.active].isDown()))
            if t.state!="moving":
                self.active=None
            if t.steps%3==0 or t.state not in ("moving","stopping"):
                self.draw()
        except Exception as exc:
            self.halt("simulation")
            t.state="fault"
            self.reset.setEnabled(True)
            self.status.setText("仿真中止，请复位 · "+str(exc)[:65])

        if t.state in ("stopped","fault"):
            self.receipt.emit(t.status())

    def done(self,result):
        self.halt("cancelled")
        self.timer.stop()
        if self.renderer is not None:
            self.renderer.close()
            self.renderer=None
        super().done(result)


if __name__=="__main__":
    app=QApplication([])
    TrialDialog().exec_()
