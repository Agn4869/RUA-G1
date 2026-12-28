"""Shared skill picker. Drafts only, with separate simulator and live editors."""

from html import escape
import math
import time
from PyQt5.QtWidgets import (
    QTextBrowser,
    QFrame,
    QHBoxLayout,
    QVBoxLayout,
    QLabel,
    QComboBox,
    QPushButton,
    QWidget,
)
from PyQt5.QtCore import Qt

# Each skill maps to a single joint delta; never expand to a multi-step job here.
OPTIONS = (
    ("肩俯仰", 0),
    ("肩横滚", 1),
    ("肩偏航", 2),
    ("肘", 3),
    ("腕横滚", 4),
    ("腕俯仰", 5),
    ("腕偏航", 6),
)


class SkillPicker(QFrame):
    def __init__(self, window, live):
        super().__init__()
        self.w = window
        self.live = live
        self.setObjectName("quickSkill")
        self.setStyleSheet(
            """
        QFrame#quickSkill{background:#f5f5f7;border:1px solid #e5e5ea;border-radius:12px}
        QFrame#quickSkill QLabel{font-size:13px;color:#3c3c43}
        QFrame#quickSkill QComboBox{font-size:13px;background:white;color:#1d1d1f;padding:5px 8px;border-radius:8px;border:1px solid #dadadf;}
        QFrame#quickSkill QPushButton{border:none;border-radius:8px;background:#e4f0ff;color:#0066d5;font-size:13px;font-weight:600;padding:6px}
        QFrame#quickSkill QPushButton:hover{background:#d1e5ff}
        QFrame#quickSkill QPushButton:disabled{background:#efeff3;color:#8e8e93}
        """
        )
        col = QVBoxLayout(self)
        col.setContentsMargins(10, 9, 10, 9)
        col.setSpacing(6)
        row = QHBoxLayout()
        col.addLayout(row)
        self.side = QComboBox()
        self.side.addItems(["左臂", "右臂"])
        self.axis = QComboBox()
        self.axis.addItems([name for name, _ in OPTIONS])
        row.addWidget(self.side, 2)
        row.addWidget(self.axis, 3)
        row = QHBoxLayout()
        col.addLayout(row)
        self.buttons = []
        for d in (-1, 1):
            b = QPushButton(f"填入 {d:+d}°")
            b.clicked.connect(lambda _, d=d: self.apply(d))
            b.setToolTip("仅填入关节调试页，等待手动确认")
            row.addWidget(b)
            self.buttons.append(b)
        self.note = QLabel()
        self.note.setWordWrap(True)
        col.addWidget(self.note)

    def refresh(self):
        w = self.w
        if self.live:
            r = w.real
            ok = not (
                r.live_task or r.running
                or r.st.get("busy")
                or r.st.get("latched")
                or r.pending.intersection({"stop", "preview", "reset", "execute"})
            )
            hint = (
                "请先处理锁停或等待动作结束"
                if not ok
                else (
                    "本地预览 · 未连接真机"
                    if not r.online
                    else (
                        "需预演并手动确认"
                        if r.st.get("arm_enabled")
                        else "仅可预演 · 手臂未授权"
                    )
                )
            )
        else:
            ok = bool(
                w.sim.session
                and w.sim.local
                and not w.sim.failed
                and not w.sim.blocked()
            )
            hint = "仿真单步 · 不需要开启 AI" if ok else "等待仿真就绪"
        for b in self.buttons:
            b.setEnabled(ok)
        self.note.setText(hint)

    def apply(self, delta):
        w = self.w
        if (w.pages.currentIndex() == 1) != self.live or w.section != 0 or (not self.live and not w.skills):
            return
        self.refresh()
        if not self.buttons[0].isEnabled():
            return
        side = self.side.currentIndex()
        name, j = OPTIONS[self.axis.currentIndex()]
        if self.live:
            r = w.real
            msg = w.fill_draft(
                "预演 " + ("右" if side else "左") + name + f" {delta:+d}°"
            )
            if w.section == 0:
                w.status.setText("请先清零已有增量")
                self.note.setText(msg)
                w.route(1)
            r.result.setText(msg)
        else:
            w.route(1)
            if w.section!=1:
                return
            editor=w.agent.editor
            if w.agent.timer.isActive():
                return
            editor.zero_arm()
            editor.device.setCurrentIndex(side)
            editor.arm_spins[j].setValue(delta)
            editor.preview_action()


class ActivityLog(QTextBrowser):
    def resizeEvent(self,event):
        bar=self.verticalScrollBar()
        follow=bar.maximum()-bar.value()<12
        super().resizeEvent(event)
        if follow:
            bar.setValue(bar.maximum())


def reporting_model(transport,report,n):
    def decide(prompt,packet,schema):
        if packet.get("measurements"):
            coords = []
            for p in packet["measurements"][-1]:
                value = str(p["xyz_mm"])+" mm" if "xyz_mm" in p else p["error"]
                coords.append(f"{p['uv']} → {value}")
            report(f"第 {n} 轮 · 点测完成","measure · 躯干前 / 左 / 上\n"+"\n".join(coords))
        report(f"第 {n} 轮 · 模型思考中" if packet.get("plan_steps") else f"第 {n} 轮 · 正在制定计划")
        started=time.monotonic()
        try:
            reply=transport(prompt+"请在 reason 中用中文简述本步目标和判断依据。",packet,schema)
        except Exception as exc:
            report(f"第 {n} 轮 · 模型请求失败",f"模型请求 · {time.monotonic()-started:.2f} 秒\n{exc}")
            raise
        tool=str(reply.get("tool","未知工具"))
        lines=[f"第 {n} 轮 · {tool} · {time.monotonic()-started:.2f} 秒",str(reply.get("reason") or "模型未提供理由")]
        if tool in ("move_palms_to","move_palms"):
            lines.append("掌心目标 · 躯干前 / 左 / 上（mm）")
            for side,label in (("left","左掌"),("right","右掌")):
                if packet.get("active_arm") not in (None,side):
                    lines.append(label+" · 保持原目标")
                    continue
                lines.append(label+"  "+str(reply.get(side+"_xyz_mm")))
        elif tool in ("move_joints_delta","move_delta"):
            for side,label in (("left","左臂"),("right","右臂")):
                if packet.get("active_arm") not in (None,side):
                    lines.append(label+"臂 · 保持原目标")
                    continue
                values=reply.get(side+"_deg")
                if isinstance(values,list) and any(values):
                    lines.append(label+"建议增量（°）  "+str(values))
        report(f"第 {n} 轮 · 正在核对计划","\n".join(lines))
        return reply
    return decide


def log_check(decision,emit):
    tool=decision["tool"]
    axes=[name for name,_ in OPTIONS]
    if tool=="replan":
        emit("正在重新规划","单步未通过 · 未下发\n"+decision["reason"],"warn")
    elif tool=="observe":
        emit("继续观察","等待下一帧 · 未移动","read")
    elif "action" in decision:
        lines=[]
        for side,label in (("left","左"),("right","右")):
            changes=[f"{joint} {math.degrees(value):+.2f}°"
                     for joint,value in zip(axes,decision["action"]["delta"][side]) if value]
            if changes:
                lines.append(label+"臂  "+"，".join(changes))
        emit("正在复核姿态","自碰撞及双腕间距检查通过\n"+"\n".join(lines),"ok")


class PlanCard(QFrame):
    """Pinned above the timeline. All model-provided labels are plain text."""
    def __init__(self):
        super().__init__()
        self.setObjectName("planCard")
        self.setStyleSheet("#planCard{background:#f5f8fd;border:1px solid #e2eaf5;border-radius:12px}")
        col=QVBoxLayout(self)
        col.setContentsMargins(9,5,9,6)
        col.setSpacing(2)
        self.toggle=QPushButton()
        self.toggle.setCheckable(True)
        self.toggle.setChecked(True)
        self.toggle.setCursor(Qt.PointingHandCursor)
        self.toggle.setStyleSheet("QPushButton{border:0;text-align:left;background:transparent;color:#1d1d1f;"
                                 "font:600 13px 'Microsoft YaHei UI';padding:4px}")
        col.addWidget(self.toggle)
        self.rows=[]
        for _ in range(6):
            row=QLabel()
            row.setTextFormat(Qt.PlainText)
            row.setWordWrap(True)
            col.addWidget(row)
            self.rows.append(row)
        self.toggle.toggled.connect(self.render)
        self.update_plan({})

    def update_plan(self,plan):
        self.plan=plan
        self.render()

    def render(self):
        steps=self.plan.get("plan_steps",[])
        current=self.plan.get("current_step",1)
        expanded=self.toggle.isChecked()
        label=(f"第 {current} / {len(steps)} 步" if current<=len(steps) else "模型已标记完成")
        self.toggle.setText(("▾" if expanded else "▸")+"  当前计划清单     "+label)
        self.setVisible(bool(steps))
        for i,row in enumerate(self.rows,1):
            row.setVisible(expanded and i<=len(steps))
            if i>len(steps):
                row.clear()
                continue
            if i<current:
                mark,color="✅","#167054"
            elif i==current:
                mark,color="●","#0069d9"
            else:
                mark,color="○","#606d80"
            row.setText(f"{mark}   {steps[i-1]}")
            bg="#e4efff" if i==current else "transparent"
            weight=600 if i==current else 400
            row.setStyleSheet(f"color:{color};background:{bg};border:0;border-radius:6px;"
                              f"padding:3px 7px;font:{weight} 13px 'Microsoft YaHei UI'")


class ActivityPanel(QFrame):
    def __init__(self,pause,release,picker,details,details_title):
        super().__init__()
        self.setObjectName("sheet")
        col = QVBoxLayout(self)
        col.setContentsMargins(16, 14, 16, 14)
        col.setSpacing(9)
        from workbench import button
        head = QLabel("AI 计划与执行日志")
        head.setObjectName("head")
        col.addWidget(head)
        self.status = QLabel()
        self.status.setTextFormat(Qt.PlainText)
        self.status.setWordWrap(True)
        col.addWidget(self.status)
        actions = QHBoxLayout()
        col.addLayout(actions)
        self.pause = button(actions, "暂停 AI", pause)
        self.pause.setToolTip("暂停下一步。要立即中断当前动作，请按顶部急停。")
        self.release = button(actions, "缓慢回位并释放", release)
        self.plan_card=PlanCard()
        col.addWidget(self.plan_card)
        self.log = ActivityLog()
        self.log.setOpenLinks(False)
        self.log.setMinimumHeight(100)
        self.log.setStyleSheet("QTextBrowser{background:#f7f8fa;border:0;border-radius:12px;padding:6px;color:#272932;font:13px 'Microsoft YaHei UI'}")
        self.log.setPlaceholderText("在下方输入任务，确认后将在这里显示每轮计划和执行结果。")
        col.addWidget(self.log,1)
        self.picker=picker
        self.details=details
        def fold(title, widget):
            toggle = QPushButton("▸  "+title)
            toggle.setCheckable(True)
            toggle.setCursor(Qt.PointingHandCursor)
            toggle.setStyleSheet("QPushButton{text-align:left;padding:5px 8px;font-size:13px}")
            toggle.detail=widget
            toggle.title=title
            toggle.toggled.connect(lambda on:toggle.detail.setVisible(on))
            toggle.toggled.connect(lambda on:toggle.setText(("▾  " if on else "▸  ")+toggle.title))
            widget.hide()
            col.addWidget(toggle)
            col.addWidget(widget)
            return toggle
        self.joints = fold("关节调试", picker)
        self.vision = fold(details_title, details)
        self.joints.toggled.connect(lambda on:on and self.vision.setChecked(False))
        self.vision.toggled.connect(lambda on:on and self.joints.setChecked(False))
        self.record("等待任务","","idle")

    def set_plan(self,plan):
        self.plan_card.update_plan(plan)

    def record(self, status, text, tone):
        if tone=="start":
            self.set_plan({})
            self.plan_card.toggle.setChecked(True)
            self.log.clear()
            self.joints.setChecked(False)
            self.vision.setChecked(False)
        color, bg = {"ok":("#087453","#e4f6ed"), "warn":("#995000","#fff1dc"),
                     "error":("#bd2526","#ffecea"), "idle":("#515966","#eff1f5")
                     }.get(tone,("#0461c9","#e8f2ff"))
        if status:
            self.status.setText(status)
            self.status.setStyleSheet(f"background:{bg};color:{color};border-radius:10px;padding:9px 11px;font:bold 14px 'Microsoft YaHei UI'")
        if not text:
            return
        bar=self.log.verticalScrollBar()
        follow=bar.maximum()-bar.value()<12
        old=bar.value()
        stamp=time.strftime("%H:%M:%S")
        title,_,detail=text.partition("\n")
        detail=escape(detail).replace("\n","<br>")
        self.log.append(f'<p style="margin:7px 3px 4px 0px"><span style="color:{color}">● &nbsp;<b>{escape(title)}</b></span>'
                        f' &nbsp;<span style="color:#747986;font-size:11px">{stamp}</span>'
                        + "</p>" + (f'<p style="margin:0px 3px 8px 16px;color:#414652">{detail}</p>' if detail else ""))
        bar.setValue(bar.maximum() if follow else old)



class LiveSkills(ActivityPanel):
    def __init__(self,window):
        from workbench import button
        r=window.real
        sensors = QWidget()
        group = QVBoxLayout(sensors)
        group.setContentsMargins(0,0,0,0)
        def scan():
            window.entry.setText("识别桌面")
            window.ask()
        button(group,"识别桌面 · 只读",scan)
        group.addWidget(r.inspect_rgb)
        group.addWidget(r.sight)
        r.sight.setVisible(r.inspect_rgb.isChecked())
        r.inspect_rgb.toggled.connect(r.sight.setVisible)
        self.sim=None
        self.saved={}
        super().__init__(self.pause_active,self.release_active,SkillPicker(window,True),sensors,"视觉观察")
        self.r=r
        self.interrupted_state = None
        r.activity.connect(self.live_event)
        r.plan_changed.connect(self.live_plan)
        r.controls_changed.connect(self.sync)
        self.sync()

    def pause_active(self):
        if self.sim is None:
            self.r.finish_task("已暂停下一步，已下发的动作到位后保持。")
        else:
            self.sim.toggle()

    def release_active(self):
        if self.sim is None:
            self.r.release_hold()
        else:
            self.sim.release_hold()

    def live_plan(self,plan):
        if self.sim is None:
            self.set_plan(plan)
        elif True in self.saved:
            self.saved[True]=(*self.saved[True][:3],plan,self.saved[True][4])

    def live_event(self,status,text,tone):
        if status == "动作中断":
            self.interrupted_state = self.r.st
        elif status and self.sim is None:
            self.interrupted_state = None
        if self.sim is None:
            self.record(status,text,tone)
            self.sync()

    def switch(self,sim):
        if sim is self.sim:
            return
        self.saved[self.sim is None]=(self.status.text(),self.status.styleSheet(),self.log.toHtml(),
                                      self.plan_card.plan,self.plan_card.toggle.isChecked())
        self.sim=sim
        for toggle,widget,title in (
            (self.joints,sim.jog if sim else self.picker,"关节调试"),
            (self.vision,sim.details if sim else self.details,"仿真反馈记录" if sim else "视觉观察")):
            toggle.setChecked(False)
            toggle.detail.hide()
            self.layout().removeWidget(toggle.detail)
            toggle.detail=widget
            toggle.title=title
            toggle.setText("▸  "+title)
            widget.hide()
            self.layout().insertWidget(self.layout().indexOf(toggle)+1,widget)
        self.log.clear()
        self.set_plan({})
        self.record("等待任务","","idle")
        if (sim is None) in self.saved:
            status,style,html,plan,expanded=self.saved[sim is None]
            self.plan_card.toggle.setChecked(expanded)
            self.set_plan(plan)
            self.status.setText(status)
            self.status.setStyleSheet(style)
            self.log.setHtml(html)
            bar=self.log.verticalScrollBar()
            bar.setValue(bar.maximum())
        self.pause.setText("暂停 AI")
        self.pause.setEnabled(False)
        self.release.setText("缓慢回位并释放")
        self.release.setEnabled(False)
        self.pause.setToolTip("暂停或继续当前仿真" if sim else "暂停下一步。要立即中断当前动作，请按顶部急停。")
        self.sync()

    def sync(self):
        if self.sim is not None:
            return
        r = self.r
        state = r.st
        # A cached snapshot from before the interruption cannot confirm recovery.
        if (self.interrupted_state is not None and state is not self.interrupted_state
                and self.status.text() == "动作中断" and r.online and state.get("body")
                and not r.live_task and not r.running and not r.releasing
                and not r.pending.intersection({"run","adjust","stop","release","reset"})
                and all(state.get(k) is False for k in ("latched","busy","holding"))
                and not state.get("last_error") and not state.get("return_status")):
            self.interrupted_state = None
            self.record("等待任务","真机已空闲 · 未恢复中断的任务","idle")
        self.pause.setEnabled(bool(self.r.live_task))
        self.release.setEnabled(self.r.release_btn.isEnabled())
        self.release.setText("释放保持" if self.r.online and not self.r.st.get("smooth_return") else "缓慢回位并释放")

