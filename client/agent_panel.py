"""RGB-D simulation page of the shared G1 workbench."""

import secrets
import sys
import time
from pathlib import Path
import threading
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import (
    QLabel,
    QWidget,
    QVBoxLayout,
    QHBoxLayout,
    QPushButton,
    QComboBox,
    QFrame,
)

ROOT = Path(__file__).resolve().parents[1]


class AgentPanel(QWidget):
    decision = pyqtSignal(object,object,object,str)
    progress = pyqtSignal(object,object,str,str)
    plan_changed = pyqtSignal(object,object,object)
    def __init__(self,real,activity):
        super().__init__()
        self.renderer = self.agent = None
        from PyQt5.QtCore import QSettings
        self.with_table=QSettings("RUA","G1").value("sim/scene","table")!="empty"
        self.model_config = self.loop = self.request_id = None
        self.decision.connect(self.receive_decision)
        self.progress.connect(self.report_plan)
        self.plan_changed.connect(self.show_plan)
        self.manual=False
        self.last_stage=None
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.tick)
        from desktop_theme import LAB, decorate
        from g1_visual import card

        self.setObjectName("lab")
        self.setAttribute(Qt.WA_StyledBackground)
        self.setStyleSheet(LAB)
        outer = QVBoxLayout(self)
        outer.setContentsMargins(16, 14, 16, 14)
        outer.setSpacing(12)

        def label(layout, txt, name=""):
            w = QLabel(txt)
            w.setObjectName(name)
            layout.addWidget(w)
            return w

        def btn(layout, title, fn):
            w = QPushButton(title)
            w.clicked.connect(fn)
            layout.addWidget(w)
            return w

        self.speed = QComboBox()
        self.speed.addItems(["0.5×", "1×", "2×", "4×"])
        self.speed.setCurrentIndex(1)
        self.speed.setMinimumWidth(82)
        self.speed.setToolTip("仿真播放速度")
        row = QHBoxLayout()
        outer.addLayout(row, 1)
        self.real=real
        self.canvas=real.twin
        for key in ("visual_tabs","twin_mode","twin_hint","view","photo","caminfo","pip","radius"):
            setattr(self,key,getattr(real,key))
        row.setSpacing(12)
        left, right = QVBoxLayout(), QVBoxLayout()
        row.addLayout(left, 67)
        self.left,self.right=left,right
        self.visual_tabs.currentChanged.connect(self.change_tab)
        self.last_scan=None
        status = card(right, "仿真状态")
        status.parentWidget().setMinimumHeight(148)
        self.status_bar = QHBoxLayout()
        self.status_bar.addWidget(status.takeAt(0).widget(), 1)
        status.addLayout(self.status_bar)
        self.stage = label(self.status_bar, "等待任务", "muted")
        btn(self.status_bar,"手机视角",lambda:self.real.tiles.open(3))
        decorate(btn(self.status_bar,"重置仿真",lambda:self.reset(self.agent.seed) if self.agent else None),"reset")
        controls=QHBoxLayout()
        status.addLayout(controls)
        label(controls,"播放速度","muted")
        controls.addWidget(self.speed)
        controls.addStretch()
        self.shuffle=btn(controls,"随机摆放",lambda:self.reset(secrets.randbelow(1000000)))
        decorate(self.shuffle,"shuffle")
        self.scene_info=label(status,"正在加载 MuJoCo 场景","muted")
        self.scene_info.setWordWrap(True)

        from shared_skills import OPTIONS
        joints=QFrame()
        joints.setObjectName("quickSkill")
        layout=QVBoxLayout(joints)
        layout.setContentsMargins(0,0,0,0)
        choice=QHBoxLayout()
        layout.addLayout(choice)
        self.side=QComboBox()
        self.side.addItems(["左臂","右臂"])
        self.axis=QComboBox()
        self.axis.addItems([name for name,_ in OPTIONS])
        choice.addWidget(self.side,2)
        choice.addWidget(self.axis,3)
        adjust=QHBoxLayout()
        layout.addLayout(adjust)
        self.nudges=[btn(adjust,f"仿真 {v:+d}°",lambda _,v=v:self.manual_step(v)) for v in (-1,1)]
        self.joint_value=label(layout,"等待仿真反馈","muted")
        self.side.currentIndexChanged.connect(self.update_joint)
        self.axis.currentIndexChanged.connect(self.update_joint)
        details=QWidget()
        col=QVBoxLayout(details)
        col.setContentsMargins(0,0,0,0)
        grips=QHBoxLayout()
        col.addLayout(grips)
        self.grips=[]
        for name in ("左掌","右掌"):
            w=label(grips,name)
            w.setAlignment(Qt.AlignCenter)
            w.setFixedHeight(28)
            self.grips.append(w)
        self.values=[]
        for text in ("视觉 · 可乐 XY","视觉 · 果篮 XY","提升高度峰值","篮内稳定时长"):
            line=QHBoxLayout()
            col.addLayout(line)
            label(line,text,"muted")
            line.addStretch()
            self.values.append(label(line,"—","number"))
        self.tools=QHBoxLayout()
        col.addLayout(self.tools)
        btn(self.tools,"正面",lambda:self.pose_view(180,-17))
        btn(self.tools,"斜上方",lambda:self.pose_view(151,-43))
        self.jog,self.details=joints,details
        self.activity=activity
        self.go=activity.pause
        self.record=activity.record
        self.auto_return=False
        from sim_joints import SimJoints
        self.editor=SimJoints(self,row)

    def mount(self,live):
        r=self.real
        if live == (self.canvas.simulator is None):
            return
        if self.timer.isActive():
            self.toggle()
        self.canvas.simulator=None if live else self
        self.activity.switch(None if live else self)
        (r.view_layout if live else self.left).insertWidget(0,r.visual_card,1)
        (r.side_layout if live else self.right).addWidget(self.activity,1)
        r.visual_card.show()
        self.activity.show()
        self.photo.clear_cloud()
        self.photo.simulated=not live
        if not live and self.photo.mode.count()>2:
            self.photo.mode.removeItem(2)
        elif live and self.photo.mode.count()==2:
            self.photo.mode.addItem("原始俯视")
        self.view.setItemText(2,"激光雷达   ·   MID-360" if live else "激光雷达   ·   仿真")
        self.twin_mode.setItemText(1,"预演叠加" if live else "手部碰撞体")
        self.twin_mode.setCurrentIndex(1 if live else 0)
        self.canvas.clear()
        self.pip.clear()
        self.pip.hide()
        self.pip.setToolTip("点击查看相机与雷达")
        r.clear_frame()
        if live:
            self.canvas.last_pose=None
            r.update_twin()
        else:
            self.draw()

    def change_tab(self,*_):
        if self.canvas.simulator is self:
            self.change_feed()

    def change_feed(self, *_):
        self.last_scan = None
        lidar = self.view.currentIndex() == 2
        self.radius.setVisible(lidar)
        self.photo.tools.setVisible(lidar)
        self.photo.clear_cloud()
        self.photo.clear()
        self.draw()

    def preset(self, index):
        if not self.renderer:
            return
        if index>=3:
            side='left' if index==3 else 'right'
            self.cam.lookat[:]=self.agent.d.body(side+'_rubber_hand').xpos
            self.cam.distance=.48
            return self.orbit(-108 if index==3 else 108,-12)
        look, distance, az, el = [
            ((.235, 0, .17), 1.75, 162, -27),
            ((.21, .18, .18), 1.25, 58, -20),
            ((.21, -.18, .18), 1.25, 122, -20),
        ][index]
        self.cam.lookat[:] = look
        self.cam.distance = distance
        self.orbit(az, el)

    def render_sensors(self, a):
        mode = self.view.currentIndex()
        on_camera = self.visual_tabs.currentIndex() == 1
        if not on_camera:return
        target = self.photo
        if mode == 2:
            if self.last_scan is None or a.now < self.last_scan or a.now-self.last_scan >= .24:
                self.photo.raw, self.photo.mount_height = a.camera.scan(a.m, a.d)
                self.photo.refresh(keep_pick=True)
                self.last_scan = a.now
        else:
            frame = sensor_view(a, mode == 1)
            target.setPixmap(pixmap(frame).scaled(target.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation))
            self.caminfo.setText(f"仿真头部 RGB-D   ·   636 × 360   ·   {a.frame_time:.2f} s   ·   红圈 可乐 / 青圈 果篮")


    def resizeEvent(self, event):
        super().resizeEvent(event)
        if self.renderer and self.visual_tabs.currentIndex() == 1:
            QTimer.singleShot(0, self.draw)

    def showEvent(self, event):
        import idle_pose
        if self.renderer and self.measured_start!=idle_pose.load():self.shutdown()
        if not self.renderer:
            QTimer.singleShot(0, self.load)

    def change_scene(self,with_table):
        if self.with_table==with_table:
            return True
        if self.timer.isActive():
            return False
        if self.agent and (self.agent.now or self.loop):
            from PyQt5.QtWidgets import QMessageBox
            if QMessageBox.question(self,"切换仿真场景","切换会重置当前仿真姿态和任务，是否继续？",
                    QMessageBox.Yes|QMessageBox.No,QMessageBox.No)!=QMessageBox.Yes:
                return False
        from PyQt5.QtCore import QSettings
        self.shutdown()
        self.with_table=with_table
        QSettings("RUA","G1").setValue("sim/scene","table" if with_table else "empty")
        self.last_scan=self.last_stage=None
        self.manual=False
        self.editor.plan=None
        self.editor.zero_arm()
        self.editor.values.clear()
        self.editor.openings[:]=[100,100]
        self.editor.sync_hand()
        self.real.tiles.sim_key=None
        if self.canvas.simulator is self:
            self.photo.clear_cloud()
            self.canvas.last_pose=None
        return True

    def load(self,background=False):
        if self.renderer or (not background and not self.isVisible()):
            return
        try:
            robot = str(ROOT / "sim")
            sys.path.insert(0, robot)
            try:
                from agent_sim import Agent, mj, STAGES
            finally:
                sys.path.remove(robot)
            self.names = STAGES
            import idle_pose
            self.measured_start=idle_pose.load()
            self.agent = Agent(seed=secrets.randbelow(1000000),initial=self.measured_start,with_table=self.with_table)
            self.cam = mj.MjvCamera()
            self.cam.lookat[:] = [0.235, 0, 0.17]
            self.cam.distance = 1.75
            self.options = mj.MjvOption()
            self.options.geomgroup[3] = 0
            self.ghost=mj.MjData(self.agent.m)
            from revo_visual import TableView
            self.table_view=TableView(self.agent)
            self.renderer=self.table_view.renderer
            self.orbit(162, -27)
        except Exception as exc:
            self.stage.setText("加载失败")
            self.record("加载失败",str(exc),"error")

    def pose_view(self, az, el):
        self.visual_tabs.setCurrentIndex(0)
        self.orbit(az, el)

    def orbit(self, az, el):
        if self.renderer:
            self.cam.azimuth = az
            self.cam.elevation = el
            self.draw()

    def rotate(self, e):
        if not self.renderer or not hasattr(self, "anchor"):
            return
        delta = e.pos() - self.anchor
        self.anchor = e.pos()
        self.orbit(
            self.cam.azimuth - delta.x() * 0.4,
            max(-89, min(10, self.cam.elevation - delta.y() * 0.35)),
        )

    def zoom(self, e):
        if self.renderer:
            self.cam.distance = max(
                0.38, min(3, self.cam.distance * 0.89 ** (e.angleDelta().y() / 120))
            )
            self.draw()

    def reset(self, seed):
        if not self.renderer:
            return
        self.timer.stop()
        self.loop = self.request_id = None
        self.last_scan = None
        self.photo.clear_cloud()
        self.manual=False
        self.last_stage=None
        self.auto_return=False
        self.agent.reset(seed)
        self.editor.zero_arm()
        self.record("等待任务","仿真已重置","start")
        self.draw()

    def set_model(self,cfg):
        self.timer.stop()
        self.request_id=None
        self.model_config=cfg
        if self.loop and cfg is None:
            self.reset(self.agent.seed)
        elif self.renderer:
            self.draw()

    def start_ai(self,text):
        if not self.renderer or self.model_config is None or self.timer.isActive():
            return
        from sim.tool_loop import SimLoop
        import ai_settings
        cfg=self.model_config
        if self.loop is None and self.agent.now:
            self.reset(self.agent.seed)
        from shared_skills import reporting_model
        def factory(image):
            identifier=self.request_id
            def report(status,detail=""):
                self.progress.emit(loop,identifier,status,detail)
            return reporting_model(ai_settings.get_transport(image=image,expected=cfg),report,loop.count)
        self.manual=False
        self.auto_return=False
        self.editor.zero_arm()
        self.loop=loop=SimLoop(self.agent,text,factory)
        self.record("正在准备任务","任务已确认\n"+text,"start")
        self.last=time.perf_counter()
        self.timer.start(30)
        self.draw()

    def show_plan(self,loop,identifier,plan):
        if self.loop is loop and self.request_id is identifier and self.timer.isActive():
            self.activity.set_plan(plan)

    def report_plan(self,loop,identifier,status,text):
        if self.loop is loop and self.request_id is identifier and self.timer.isActive():
            self.record(status,text,"plan")

    def receive_decision(self,loop,identifier,decision,error):
        if loop is not self.loop or self.request_id is not identifier or not self.timer.isActive():
            return
        self.request_id=None
        if error:
            loop.phase="end"
            loop.note=error
            self.record("已暂停",error,"error")
        else:
            from shared_skills import log_check
            log_check(decision,self.record)
            loop.accept(decision)
            if loop.phase=="moving":
                self.moving()
            elif loop.phase=="end":
                if decision["tool"]=="done":
                    self.record("决策结束 · 原地保持中" if loop.held else "决策结束","模型结束决策，请核实现场。","ok")
                else:
                    self.record("已暂停",loop.note,"warn")
        self.last=time.perf_counter()
        if loop.phase=="end":
            self.timer.stop()
        self.draw()

    def moving(self):
        if self.loop.releasing:
            self.record("正在回位并释放","release · 回位路径检查通过","ok")
        else:
            n=self.loop.count
            self.record(f"第 {n} 轮 · 下发中","下发中 · 最终核对起点和目标","send")
            self.record(f"第 {n} 轮 · 正在移动","已下发 · 等待到位回执","plan")

    def update_joint(self,*_):
        if self.agent:
            index=7*self.side.currentIndex()+self.axis.currentIndex()
            self.joint_value.setText(f"当前角度  {self.agent.d.qpos[index]*57.29578:+.2f}°")

    def release_hold(self):
        self.manual_step(None)

    def manual_step(self,deg):
        if not self.renderer or self.agent.collisions or (deg is not None and self.timer.isActive()):
            return
        from sim.tool_loop import SimLoop
        self.timer.stop()
        self.request_id=None
        self.manual=True
        self.auto_return=False
        self.editor.zero_arm()
        self.loop=SimLoop(self.agent,"",None)
        try:
            decision=self.loop.manual_step(self.side.currentIndex(),self.axis.currentIndex(),deg)
        except ValueError as exc:
            self.loop.phase="end"
            self.record("已暂停","未执行 · "+str(exc),"warn")
            self.draw()
            return
        self.start_manual(decision)

    def start_manual(self,decision):
        if hasattr(self,"move_log"):self.move_log.begin_move(self.loop)
        from shared_skills import log_check
        if decision["tool"]!="release":
            self.record("正在复核姿态","手动微调 · move_joints_delta","plan")
            log_check(decision,self.record)
        self.moving()
        self.last=time.perf_counter()
        self.timer.start(30)
        self.draw()

    def tick_ai(self,steps):
        loop=self.loop
        if loop.phase=="thinking":
            return
        if loop.phase=="moving":
            for _ in range(steps):
                loop.tick()
                if self.manual and hasattr(self,"move_log"):
                    self.move_log.move_sample(loop)
                if loop.phase!="moving":
                    break
            if self.agent.now-self.agent.frame_time>.15:
                self.agent.observe()
            if loop.phase=="observe":
                if loop.releasing:
                    loop.phase="end"
                    loop.held=False
                    self.record("已回位并释放","已回位并释放 · 请核对实测姿态","ok")
                    self.editor.result.setText("仿真已回位并释放。")
                else:
                    self.record("原地保持中 · Hold 100%","已到位保持 · 指令权重 100%","ok")
                    if self.manual and self.auto_return:
                        self.release_hold()
                        return
                    if self.manual:
                        loop.phase="end"
                        self.editor.result.setText("已到位 · 保持中，可继续微调。")
                self.last=time.perf_counter()
                if loop.phase=="end":
                    self.timer.stop()
                self.draw()
                return
            if loop.phase=="end":
                self.record("碰撞" if self.agent.collisions else "已暂停",loop.note,"error")
                self.editor.result.setText(loop.note)
        if loop.phase=="observe":
            self.record(f"第 {loop.count+1} 轮 · 正在看图",f"第 {loop.count+1} 轮 · observe","read")
            try:
                identifier=self.request_id=object()
                infer=loop.request(on_plan=lambda p:self.plan_changed.emit(loop,identifier,p))
            except Exception as exc:
                loop.phase="end"
                loop.note=str(exc)
                infer=None
            if infer:
                def work():
                    try:
                        decision,error=infer(),""
                    except Exception as exc:
                        decision,error=None,str(exc)[:950] if isinstance(exc,ValueError) else "模型请求失败，请检查 AI 设置"
                    try:
                        self.decision.emit(loop,identifier,decision,error)
                    except RuntimeError:
                        pass
                threading.Thread(target=work,daemon=True).start()
            else:
                self.record("已暂停",loop.note,"warn")
        if loop.phase=="end":
            self.timer.stop()
        self.draw()

    def toggle(self):
        if not self.renderer:
            return
        if self.timer.isActive():
            self.timer.stop()
            self.request_id=None
            if self.manual and self.loop and self.loop.phase=="moving" and hasattr(self,"move_log"):
                self.move_log.move_sample(self.loop,paused=True)
            if self.loop and self.loop.phase=="thinking":
                self.loop.phase="observe"
            if self.loop and self.loop.trace:
                self.loop.trace.event("execution",status="paused")
            self.record("已暂停","已暂停 · 保留当前仿真姿态","warn")
            self.draw()
            return
        if not self.with_table and not (self.loop and self.loop.phase!="end"):
            self.record("无桌模式","请在连接与设置中切换至有桌模式后再抓取。","warn")
            return
        if self.agent.collisions:
            self.record("碰撞","请先重置仿真","error")
            return
        if self.loop and self.loop.phase!="end":
            self.record("继续执行","已继续当前任务","plan")
        elif self.model_config is not None:
            self.start_ai("把可乐罐放进果篮")
            return
        else:
            if self.loop or self.agent.phase>=9:
                self.reset(self.agent.seed)
            if not self.agent.now:
                self.record("正在准备任务","本地策略 · 双手夹取可乐入篮","start")
        self.last=time.perf_counter()
        self.timer.start(30)
        self.draw()

    def tick(self):
        now = time.perf_counter()
        scale = (0.5, 1, 2, 4)[self.speed.currentIndex()]
        steps = min(30, max(1, round((now - self.last) * scale * 100)))
        self.last = now
        if self.loop:
            self.tick_ai(steps)
            return
        for _ in range(steps):
            if self.agent.phase >= 9:
                break
            self.agent.step()
            if hasattr(self, "on_sample"):
                self.on_sample(self.agent)
        if self.agent.phase >= 9:
            self.timer.stop()
        self.draw()

    def draw(self):
        a = self.agent
        if not self.renderer or self.canvas.simulator is not self:
            return
        self.render_sensors(a)
        if self.visual_tabs.currentIndex() == 0:
            self.render_pose(a)
        self.shuffle.setEnabled(a.with_table)
        self.scene_info.setText(f"MuJoCo · 有桌 · 场景 {a.seed:06d} · {a.now:.2f} s" if a.with_table else
                                f"MuJoCo · 无桌 · 自由调试 · {a.now:.2f} s")
        self.twin_hint.setText(("纯仿真 · 有桌 / " if a.with_table else "纯仿真 · 无桌 / ")+("实测起姿" if self.measured_start is not None else "仿真参考起姿") +
                               " / 拖动旋转，滚轮缩放 · X 向前，Y 向左")
        self.draw_progress(a)
        loop=self.loop
        running=self.timer.isActive()
        paused=(loop is not None and loop.phase!="end") or (not loop and a.now>0 and a.phase<9)
        held=bool(loop and loop.held and loop.phase!="moving")
        state=("碰撞" if a.collisions else "正在回位" if running and loop and loop.releasing
               else "已暂停" if not running and paused else "保持中" if held
               else "运行中" if running else "已完成" if a.phase==9 else "已停止" if a.phase==10 else "就绪")
        self.stage.setText(state)
        self.update_joint()
        self.go.setText("继续" if paused and not running else "暂停 AI" if self.model_config else "暂停" if running else "开始抓取")
        self.go.setEnabled(not a.collisions and (running or paused or self.model_config is None))
        self.activity.release.setEnabled(bool(a.now and not a.collisions and
            not (loop and loop.releasing and (running or loop.phase=="end" and not loop.held))))
        if self.editor.active:
            self.editor.refresh(a)
        if not a.with_table and not running and not paused:
            self.go.setText("无桌模式")
            self.go.setEnabled(False)
        for button in self.nudges:
            button.setEnabled(not running and not a.collisions)
        if a.with_table and not loop and a.now and self.last_stage!=a.phase:
            self.last_stage=a.phase
            self.record(state,"本地策略 · "+self.names[a.phase]+("\n"+a.reason if a.reason else ""),
                        "error" if a.phase==10 else "ok" if a.phase==9 else "plan")

    def render_pose(self, a):
        if self.editor.active:
            import numpy as np
            q=np.r_[a.initial_q[:15],a.d.qpos[:14]]
            delta=self.editor.delta()
            target=None
            if self.twin_mode.currentIndex()==1 and np.any(delta) and not self.timer.isActive():
                target=q.copy()
                target[15:]=a.ref+delta
            self.canvas.set_hands(self.editor.values)
            self.canvas.render_pose(q,target=target)
            return
        self.canvas.display(self.table_view.frame(a,self.cam,self.canvas.revo,
            self.editor.values,self.twin_mode.currentIndex()==1))
        self.canvas.update()

    def draw_progress(self, a):
        for w, name, palm, touch in zip(self.grips, ("左掌", "右掌"), a.palm, a.touch):
            state = "已接触" if palm else "仅指部" if touch else "分离"
            bg, fg = (
                ("#e3f7ed", "#087446")
                if palm
                else ("#fff2df", "#9c5204") if touch else ("#f4f4f6", "#64646e")
            )
            w.setText(f"{name}  ·  {state}")
            w.setStyleSheet(
                f"background:{bg};color:{fg};border-radius:10px;font-size:13px;font-weight:600"
            )
        for w, value in zip(
            self.values,
            (
                "暂未识别" if not a.seen_can else f"{a.can[0]*100:.1f},  {a.can[1]*100:.1f} cm",
                "暂时遮挡" if not a.seen_basket else f"{a.basket[0]*100:.1f},  {a.basket[1]*100:.1f} cm",
                f"{a.max_lift*100:.1f} cm",
                f"{a.stable:.2f} s",
            ),
        ):
            w.setText(value if a.with_table else "—")
    def hideEvent(self, event):
        if self.timer.isActive():
            self.toggle()

    def shutdown(self):
        self.loop=self.request_id=None
        self.timer.stop()
        if self.agent:
            self.agent.close()
            self.agent = None
        if self.renderer:
            self.renderer.close()
            self.renderer = None
            self.table_view=None


def pixmap(rgb):
    return QPixmap.fromImage(QImage(rgb.data, rgb.shape[1], rgb.shape[0],
                                    rgb.strides[0], QImage.Format_RGB888))


def sensor_view(a, depth):
    import cv2
    if depth:
        from g1_visual import depth_colors
        image = depth_colors(a.depth)
    else:
        image = a.rgb.copy()
    h, w = image.shape[:2]
    for pos, visible, color, size in (
        (a.can, a.seen_can, (255, 54, 84), .041),
        (a.basket + [0, 0, .13], a.seen_basket, (0, 222, 239), .031),
    ):
        if visible:
            x, y, z = (pos - a.camera.origin) @ a.camera.rotation
            if z >= 0:
                continue
            scale = -a.camera.focal/z
            uv = round(w/2-.5+x*scale), round(h/2-.5-y*scale)
            cv2.circle(image, uv, round(size*scale), color, 2, cv2.LINE_AA)
            cv2.drawMarker(image, uv, color, cv2.MARKER_CROSS, 12, 2)
    return image
