"""Joint editor for the current MuJoCo world. No bridge or hardware credentials."""
import numpy as np
from joint_controls import build_joint_tables, build_joint_controls, set_arm_draft


class SimJoints:
    def __init__(self,panel,row):
        self.panel=panel
        self.row=row
        self.active=False
        self.plan=None
        hand,mid=build_joint_tables(self,panel.left,row,simulated=True)
        row.addLayout(panel.right,33)
        control=build_joint_controls(self,panel.right,simulated=True)
        self.mode_note.setText("纯仿真 · 单步回位 · 不下发真机")
        from PyQt5.QtWidgets import QTabBar,QSlider,QPushButton,QLabel
        from PyQt5.QtCore import Qt
        self.values={}
        self.openings=[100,100]
        self.tabs=QTabBar()
        for label in ('手臂','灵巧手','行走'):self.tabs.addTab(label)
        self.tabs.setExpanding(True)
        self.tabs.setDrawBase(False)
        self.tabs.setStyleSheet("QTabBar::tab{background:#edf1f6;color:#455468;padding:7px 12px;border-radius:6px;margin:1px} QTabBar::tab:selected{background:#1766c1;color:white;font-weight:600}")
        control.insertWidget(1,self.tabs)
        self.opening=QSlider(Qt.Horizontal)
        self.opening.setRange(0,100)
        self.hand_label=QLabel()
        self.walk_link=QPushButton("打开行走仿真")
        self.walk_link.clicked.connect(lambda:panel.window().route(0,True))
        for widget in (self.opening,self.hand_label,self.walk_link):
            control.insertWidget(control.indexOf(self.tip),widget)
        self.tabs.currentChanged.connect(self.mode)
        self.device.currentIndexChanged.connect(self.sync_hand)
        self.opening.valueChanged.connect(self.adjust)
        self.sync_model()
        self.cards=(hand.parentWidget(),mid.parentWidget(),control.parentWidget())
        self.set_visible(False)

    def sync_model(self):
        self.tabs.setTabEnabled(1,self.panel.canvas.revo)
        if not self.panel.canvas.revo and self.tabs.currentIndex()==1:self.tabs.setCurrentIndex(0)
        self.mode(self.tabs.currentIndex())

    def mode(self,i):
        self.plan=None
        self.device.setVisible(i!=2)
        for k in range(5):self.device.view().setRowHidden(k,(k>=3)!=(i==1))
        if (self.device.currentIndex()>=3)!=(i==1):self.device.setCurrentIndex(3 if i==1 else 0)
        for w in (self.arm_panel,self.arm_mode,self.release_btn,self.zero_btn,self.preview,self.execute,*self.quick_btns[:2]):
            w.setVisible(i==0)
        for w in (self.opening,self.hand_label,*self.quick_btns[2:]):w.setVisible(i==1)
        self.walk_link.setVisible(i==2)
        self.tip.setVisible(i==0)
        self.result.setText(("调整增量后请先预演。","仅预演手指姿态，不改变抓取碰撞。","在独立的行走场景中操作虚拟 G1。")[i])
        self.sync_hand()
        if self.active:self.panel.draw()

    def sync_hand(self):
        if self.device.currentIndex()<3:return
        pct=self.openings[self.device.currentIndex()-3]
        self.opening.blockSignals(True)
        self.opening.setValue(pct)
        self.opening.blockSignals(False)
        self.hand_label.setText(f"开度 {pct}%")

    def quick_hand(self,pct):
        self.opening.setValue(pct)

    def adjust(self,pct):
        side=self.device.currentIndex()-3
        if side>=0:
            self.set_opening(side,pct)
            self.sync_hand()
            if self.active:self.panel.draw()

    def set_opening(self,side,pct):
        from revo_visual import OPEN,SIDES
        self.openings[side]=pct
        self.values[SIDES[side]]=[round(x+(y-x)*(100-pct)/100) for x,y in zip(OPEN,(663,491,1000,1000,1000,1000))]

    def set_visible(self,visible):
        if self.active and not visible:
            self.plan=None
        if visible!=self.active:self.panel.canvas.last_pose=None
        self.active=visible
        for widget in self.cards:
            widget.setVisible(visible)
        self.row.setStretch(0,46 if visible else 67)
        self.row.setStretch(2,30 if visible else 33)
        if visible:
            self.panel.visual_tabs.setCurrentIndex(0)
            self.panel.twin_mode.setItemText(1,"预演叠加")
            self.panel.twin_mode.setCurrentIndex(1)
            self.panel.draw()
        elif self.panel.canvas.simulator is self.panel:
            self.panel.twin_mode.setCurrentIndex(0)
            self.panel.twin_mode.setItemText(1,"手部碰撞体")

    def delta(self):
        if self.tabs.currentIndex()!=0:return np.zeros(14)
        side=self.device.currentIndex()
        angles=np.radians([box.value() for box in self.arm_spins])
        delta=np.zeros(14)
        if side in (0,2):
            delta[:7]=angles
        if side in (1,2):
            delta[7:]=angles
        return delta

    def changed(self,*_):
        self.plan=None
        self.result.setText("仅预演手指姿态，不改变抓取碰撞。" if self.tabs.currentIndex()==1 else "仅操作当前仿真。调整增量后请先预演。")
        if self.active:
            self.panel.draw()

    def zero_arm(self):
        set_arm_draft(self, [0.] * 7)

    def quick_arm(self,deg):
        set_arm_draft(self, [deg] + [0.] * 6)
        self.preview_action()

    def refresh(self,a):
        p=self.panel
        running=p.timer.isActive()
        editable=not running and not a.collisions
        q=np.r_[a.initial_q[:15],a.d.qpos[:14]]
        for i,value in enumerate(q):
            self.joints.item(i,1).setText(f"{np.degrees(value):.2f}")
            self.joints.item(i,2).setText(f"{a.d.qvel[i-15]:.3f}" if i>=15 else "—")
        self.imu.setText("0–14 轴固定   ·   双臂 14 轴仿真反馈")
        for col,pct in enumerate(self.openings,1):
            from revo_visual import OPEN,SIDES
            values=self.values.get(SIDES[col-1],OPEN)
            for row,axis in enumerate((1,0,2,3,4,5)):
                self.hands.item(row,col).setText(f"{100-values[axis]/10:.1f}" if p.canvas.revo else "—")
        delta=self.delta()
        first=7 if self.device.currentIndex()==1 else 0
        for i,label in enumerate(self.arm_targets,first):
            label.setText(f"{np.degrees(a.d.qpos[i]):.1f}° → {np.degrees(a.ref[i]+delta[i]):.1f}°")
        for widget in (self.device,self.arm_mode,self.zero_btn,*self.arm_spins,*self.arm_sliders,*self.quick_btns[:2]):
            widget.setEnabled(editable)
        self.mode_note.setText("纯仿真 · "+self.arm_mode.currentText()+" · 不下发真机")
        if self.tabs.currentIndex():self.mode_note.setText("纯仿真 · "+self.tabs.tabText(self.tabs.currentIndex()))
        self.tip.setText("到位后保持，可继续微调或缓慢释放。" if self.arm_mode.currentIndex() else "到位后自动缓慢回到仿真起姿。")
        self.release_btn.setEnabled(p.activity.release.isEnabled())
        self.preview.setEnabled(bool(editable and np.any(delta)))
        self.execute.setEnabled(bool(self.preview.isEnabled() and self.plan is not None))
        if running:
            self.plan=None
            self.result.setText("正在缓慢回位…" if p.loop and p.loop.releasing else "仿真运动中…")
        elif a.collisions:
            self.result.setText("检测到碰撞，已停止。请重置仿真。")

    def preview_action(self):
        if not self.preview.isEnabled():
            return
        from sim.tool_loop import SimLoop
        p=self.panel
        p.twin_mode.setCurrentIndex(1)
        loop=SimLoop(p.agent,"",None)
        try:
            decision=loop.prepare_delta(self.delta())
        except ValueError as exc:
            self.plan=None
            self.result.setText("仿真预演未通过 · "+str(exc))
        else:
            self.plan=(loop,decision,p.agent.now)
            self.result.setText("限位、自碰撞与桌面检查通过。尚未执行。" if loop.table_checked else
                                "无桌模式 · 限位和自碰撞检查通过。尚未执行。" if not p.agent.with_table else
                                "限位和自碰撞检查通过。未识别桌面，未检查桌面碰撞。尚未执行。")
        p.draw()

    def execute_action(self):
        p=self.panel
        if not self.active or self.plan is None or p.timer.isActive() or not self.execute.isEnabled():
            return
        loop,decision,stamp=self.plan
        if loop.a is not p.agent or stamp!=p.agent.now or not np.allclose(loop.goal,p.agent.ref+self.delta()):
            self.changed()
            return
        p.loop=loop
        p.manual=True
        p.request_id=None
        p.auto_return=not self.arm_mode.currentIndex()
        self.zero_arm()
        p.start_manual(decision)

    def release_hold(self):
        self.plan=None
        self.panel.release_hold()
