"""Non-modal playback of simulated images only."""
from PyQt5.QtWidgets import QDialog,QLabel,QSlider,QVBoxLayout,QPushButton
from PyQt5.QtCore import Qt,QTimer,pyqtSignal
from PyQt5.QtGui import QPixmap


class Replay(QDialog):
    def __init__(self,parent,frames,result):
        super().__init__(parent)
        self.setWindowTitle("MuJoCo  ·  最后一轮预演")
        box = QVBoxLayout(self)
        self.frames = frames
        self.image = QLabel()
        self.image.setFixedSize(520,360)
        self.label = QLabel("仅仿真   /   "+result["reason"]+"   ·   未下发动作")
        box.addWidget(self.label)
        box.addWidget(self.image)
        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(0,len(frames)-1)
        self.slider.valueChanged.connect(self.draw)
        box.addWidget(self.slider)
        self.play = QPushButton("暂停")
        box.addWidget(self.play)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.step)
        self.play.clicked.connect(self.toggle)
        self.draw(0)
        self.timer.start(95)

    def draw(self,i):
        p = QPixmap()
        p.loadFromData(self.frames[i])
        self.image.setPixmap(p)

    def step(self):
        if self.slider.value() == self.slider.maximum():
            self.timer.stop()
            self.play.setText("重播")
        else:
            self.slider.setValue(self.slider.value()+1)

    def toggle(self):
        if self.timer.isActive():
            self.timer.stop()
            self.play.setText("继续")
        else:
            if self.slider.value() == self.slider.maximum():
                self.slider.setValue(0)
            self.play.setText("暂停")
            self.timer.start()

    def closeEvent(self,event):
        self.timer.stop()
        super().closeEvent(event)


class StageReplay(Replay):
    received = pyqtSignal(object)

    def __init__(self,parent,frames,result,session):
        super().__init__(parent,frames,result)
        self.setWindowTitle("MuJoCo  ·  分步预演  /  同一次观测")
        self.session = session
        self.closed = False
        self.detail = QLabel()
        self.layout().addWidget(self.detail)
        self.advance = QPushButton()
        self.layout().addWidget(self.advance)
        self.advance.clicked.connect(self.next_stage)
        self.received.connect(self.update_stage)
        self.update_stage((result,frames))

    def update_stage(self,item):
        if self.closed:
            return
        from agent.grasp_tools import STAGES
        if isinstance(item,str):
            self.advance.setText(item)
            return
        result,self.frames = item
        i = result["step"]
        self.label.setText(f"仅仿真    {i} / {len(STAGES)}    {result['reason']}")
        gap = result.get("clearance_mm")
        wrist = result.get("wrist_gap_mm")
        self.detail.setText(f"最大抬升 {result['lift_mm']:.1f} mm    累计最小间隙  " +
                            (f"桌面 {gap:.1f} mm    " if gap is not None else "") +
                            (f"双腕 {wrist:.1f} mm" if wrist is not None else ""))
        self.slider.setRange(0,len(self.frames)-1)
        self.slider.setValue(0)
        self.draw(0)
        self.play.setText("暂停")
        self.timer.start()
        more = result["step_ok"] and i<len(STAGES)
        self.advance.setEnabled(more)
        self.advance.setText("下一步 · "+STAGES[i] if more else
                             ("预演完成" if result["passed"] else "未通过 · 停在当前步骤"))

    def next_stage(self):
        import threading
        self.timer.stop()
        self.play.setText("继续")
        self.advance.setEnabled(False)
        self.advance.setText("正在仿真…")
        def compute():
            try:
                value = next(self.session)
            except Exception:
                value = "仿真中止，请重新采集"
            if not self.closed:
                try:
                    self.received.emit(value)
                except RuntimeError:
                    pass
        threading.Thread(target=compute,daemon=True).start()

    def closeEvent(self,event):
        self.closed = True
        super().closeEvent(event)
