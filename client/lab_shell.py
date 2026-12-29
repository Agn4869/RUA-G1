"""RUA G1 window: one independent local simulator, one opt-in lab connection."""

from pathlib import Path
import os, sys, time, secrets, traceback
from PyQt5.QtCore import Qt, QTimer, QProcess, QIODevice
from PyQt5.QtGui import QIcon
from PyQt5 import QtCore
from PyQt5.QtWidgets import (
    QWidget,
    QLabel,
    QVBoxLayout,
    QHBoxLayout,
    QFrame,
    QStackedWidget,
    QMessageBox,
)
from PyQt5.QtNetwork import QLocalServer, QLocalSocket
import re
from joint_controls import ARM
from lab_panel import LabPanel


JOINT_DRAFT = re.compile(
    r"(?:预演|微调)?\s*([左右])(" + "|".join(ARM) + r")\s*([+-]\d{1,2}(?:\.\d)?)\s*[°度]?"
)


def is_grasp_preview(text):
    if text in ("plan_grasp", "simulate_grasp", "evaluate_grasp"):
        return True
    return ("预演" in text or "仿真" in text) and any(
        word in text for word in ("分步预演", "抓取", "抓可乐", "试提", "双掌夹", "放进", "放入",
                                  "plan_grasp", "simulate_grasp", "evaluate_grasp")
    )

ROOT = Path(__file__).resolve().parents[1]


class ConnectionStatus(QLabel):
    """Keep the full connection message available when the window is narrow."""
    def paintEvent(self,event):
        from PyQt5.QtGui import QPainter,QColor
        from PyQt5.QtCore import QRectF
        p=QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        color=self.palette().windowText().color()
        p.setPen(Qt.NoPen)
        halo=QColor(color)
        halo.setAlpha(28)
        y=self.height()/2
        p.setBrush(halo)
        p.drawEllipse(QRectF(3,y-7,14,14))
        p.setBrush(color)
        p.drawEllipse(QRectF(6,y-4,8,8))
        p.setPen(color)
        text=self.fontMetrics().elidedText(self.text(),Qt.ElideRight,max(0,self.width()-23))
        p.drawText(self.rect().adjusted(23,0,0,0),Qt.AlignLeft|Qt.AlignVCenter,text)
        p.end()


class Shell(QWidget):
    def __init__(self, Main, profile):
        super().__init__()
        self.setWindowTitle("RUA G1 工作台")
        self.setWindowIcon(QIcon(str(ROOT / "assets/console.ico")))
        self.profile = profile
        self.ready = False
        self.closing = False
        self.auto = True
        self.setMinimumSize(1000, 710)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(0)
        from workbench import Records, Settings, button
        from agent_panel import AgentPanel
        from PyQt5.QtWidgets import QLineEdit, QScrollArea, QSizePolicy

        self.setObjectName("work")
        from desktop_theme import STYLE, decorate, logo, depth, symbol

        self.setStyleSheet(STYLE)
        self.setMinimumSize(1100, 760)
        banner = QFrame()
        banner.setObjectName("bar")
        top = QHBoxLayout(banner)
        self.toolbar=banner
        banner.setFixedHeight(62)
        banner.setStyleSheet("""
            QFrame#bar {background:white;border-bottom:1px solid #dce2ec}
            QFrame#segments {background:#eef2f7;border:0;border-radius:10px}
            QPushButton#segment {font: bold 13px 'Microsoft YaHei UI';padding:0;border:0;border-radius:7px}
            QPushButton#segment:hover {background:#e0e7f1}
            QPushButton#nav {font:14px 'Microsoft YaHei UI';color:#42516a;background:transparent;
                              border:none;border-top:3px solid transparent;border-bottom:3px solid transparent;
                              border-radius:0;padding:0 13px}
            QPushButton#nav:hover {background:#f5f8fc;color:#065dc2}
            QPushButton#nav:checked {color:#0966d5;background:#f0f6ff;border-bottom:3px solid #1474e8;font-weight:bold}
            QPushButton#quiet {padding:0;border:0;border-radius:8px}
            QPushButton#stop {padding:0 13px;border-radius:9px;font:bold 14px 'Microsoft YaHei UI'}
            QLabel#status {font:bold 13px 'Microsoft YaHei UI';background:transparent;border:0;padding:0;color:#68758a}
        """)
        top.setContentsMargins(16,0,8,1)
        top.setSpacing(4)
        def divider():
            line=QFrame()
            line.setFixedSize(1,23)
            line.setStyleSheet("background:#dfe5ee;border:none")
            top.addSpacing(4)
            top.addWidget(line)
            top.addSpacing(4)
        top.addWidget(logo())
        brand = QLabel("RUA G1")
        brand.setObjectName("brand")
        self.brand=brand
        top.addWidget(brand)
        divider()
        group = QFrame()
        group.setObjectName("segments")
        segments = QHBoxLayout(group)
        segments.setSpacing(1)
        segments.setContentsMargins(3, 3, 3, 3)
        top.addWidget(group)
        self.tabs = []
        for i, text in enumerate(["纯仿真", "真机 G1"]):
            b = button(segments, text, lambda _, i=i: self.select(i), "segment")
            b.setCheckable(True)
            b.setFixedSize(76,30)
            color=("#0669d7","#bd500a")[i]
            b.setStyleSheet("QPushButton#segment:checked{color:white;background:"+color+";font-weight:600}")
            self.tabs.append(b)
        self.tabs[0].setChecked(True)
        group.setFixedSize(159,36)
        self.status = ConnectionStatus("加载本机仿真")
        self.status.setSizePolicy(QSizePolicy.Fixed, QSizePolicy.Fixed)
        self.status.setFixedHeight(34)
        self.status.setObjectName("status")
        self.status.setAlignment(Qt.AlignCenter)
        self.status.setFixedWidth(135)
        top.addStretch(1)
        self.retry = button(top, "重连仿真", self.start)
        self.retry.hide()
        self.nav = []
        for i, text in enumerate(["Robot Agent", "关节调试", "连接与设置", "执行记录", "Skydive", "地图与导航"]):
            b = button(top, text, lambda _, i=i: self.route(i), "nav")
            b.setCheckable(True)
            decorate(b, ("cube", "joint", "link", "history", "skydive", "map")[i])
            self.nav.append(b)
            b.setFixedHeight(61)
        top.addStretch(1)
        top.addWidget(self.status)
        from pin import add_pin

        add_pin(self, top)
        self.pin.setStyleSheet("QPushButton#quiet:focus {border:0} QPushButton#quiet:checked {background:#e4efff}")
        self.pin.setFixedSize(34,34)
        self.pin.setObjectName("quiet")
        self.pin.setToolTip("窗口置顶")
        self.pin.setAccessibleName("窗口置顶")
        self.pin.setText("")
        self.pin.toggled.connect(lambda _: self.pin.setText(""))
        decorate(self.pin, "pin")
        self.stopbtn = decorate(
            button(top, "急停", self.emergency, "stop"), "stop", "white"
        )
        self.stopbtn.setFixedSize(83,36)
        divider()
        from window_chrome import WindowChrome

        self.chrome = WindowChrome(self, banner, top)
        lay.addWidget(banner)
        self.pages = QStackedWidget()
        self.sim = Main()
        self.real = LabPanel()
        import ai_settings
        try:
            cfg=ai_settings.load_config()
        except (OSError,ai_settings.SettingsError):
            cfg=None
        self.real.policy_config=cfg
        self.real.model_policy=cfg is not None
        self.pages.addWidget(self.sim)
        self.pages.addWidget(self.real)
        self.real.connection_allowed = lambda: self.pages.currentIndex() == 1
        from shared_skills import LiveSkills
        self.live_skills=LiveSkills(self)
        self.real.side_layout.addWidget(self.live_skills,1)
        self.agent = AgentPanel(self.real,self.live_skills)
        self.agent.set_model(cfg)
        self.skillTab = button(self.agent.tools, "技能与行走", lambda: self.route(0, True))
        decorate(self.skillTab, "skills")
        self.content = QStackedWidget()
        self.content.setObjectName("content")
        self.content.addWidget(self.pages)
        self.content.addWidget(self.agent)
        self.config = Settings(self)
        self.content.addWidget(self.config)
        self.logs = Records()
        if os.environ.get("RUA_P0_REVIEW") == "1":
            try:
                from client.p0_review import attach
                attach(self)
            except Exception:
                traceback.print_exc()
        self.content.addWidget(self.logs)
        from skydive_panel import SkydivePanel
        self.skydive = SkydivePanel(self)
        self.content.addWidget(self.skydive)
        self.agent.on_sample = self.logs.sample
        self.agent.move_log = self.logs
        self.work = QScrollArea()
        self.work.setStyleSheet("QScrollArea{border:0;background:transparent}")
        self.work.setWidgetResizable(True)
        self.work.setWidget(self.content)
        self.pages.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.config.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Ignored)
        lay.addWidget(self.work, 1)
        self.sim.settings.parentWidget().hide()
        self.sim.entry.parentWidget().hide()
        self.sim.findChild(QFrame, "top").setFixedHeight(0)
        self.sim.skillsPane.dismiss.clicked.connect(lambda: self.route(0))
        r = self.real
        from shared_skills import SkillPicker

        self.sim_picker = SkillPicker(self, False)
        self.sim.skillsPane.layout().insertWidget(2, self.sim_picker)
        self.pip = r.pip
        self.chat = QFrame()
        self.chat.setObjectName("chat")
        composer = QHBoxLayout(self.chat)
        composer.setContentsMargins(15, 7, 9, 7)
        composer.setSpacing(8)
        mark = QLabel()
        mark.setPixmap(symbol("spark", "#0071e3", 21))
        composer.addWidget(mark)
        self.back = button(composer, "返回抓取", lambda: self.route(0))
        self.entry = QLineEdit()
        self.sim.entry.textChanged.connect(
            lambda t: self.entry.setText(t) if self.pages.currentIndex() == 0 else None
        )
        self.entry.textChanged.connect(
            lambda t: (
                self.sim.entry.setText(t) if self.pages.currentIndex() == 0 else None
            )
        )
        self.entry.setMaxLength(800)
        self.entry.setToolTip("输入「手部工具」查看灵巧手指令，输入「停止双手」取消手部任务。")
        self.entry.returnPressed.connect(self.ask)
        composer.addWidget(self.entry, 1)
        self.ai = button(composer, "AI · 关", self.aiToggle)
        self.historyButton = button(composer, "历史与依据", self.showHistory)
        decorate(self.historyButton, "chat")
        self.historyButton.setObjectName("quiet")
        decorate(button(composer, "发送", self.ask, "blue"), "send", "white")
        self.drawer = QFrame()
        self.drawer.setObjectName("drawer")
        self.drawer.setStyleSheet("QFrame#drawer{margin:0 22px 6px 22px;}")
        self.drawer.setFixedHeight(196)
        QVBoxLayout(self.drawer).setContentsMargins(16, 10, 16, 10)
        from history import Conversation
        self.real_history = Conversation()
        self.real_history.source = "真机 G1"
        self.drawer.layout().addWidget(self.real_history)
        self.real_history.hide()
        self.real.scene_ready.connect(self.scene_answer)
        self.drawer.hide()
        depth(self.drawer)
        lay.addWidget(self.drawer)
        foot = QHBoxLayout()
        foot.setContentsMargins(22, 1, 22, 16)
        foot.addWidget(self.chat)
        depth(self.chat)
        lay.addLayout(foot)
        from hand_agent import HandAgent
        self.hand_agent=HandAgent(self)
        from client.agent_walk import AgentWalk
        self.agent_walk=AgentWalk(self)
        self.section = 0
        self.skills = False
        self.route(0)
        self.proc = QProcess(self)
        self.proc.setWorkingDirectory(str(ROOT / "sim"))
        self.proc.setStandardErrorFile(
            str(ROOT / "sim" / "lab-service.log"), QIODevice.Append
        )
        self.proc.finished.connect(self.serverExit)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(260)
        self.start()

    def start(self):
        if self.proc.state() == QProcess.NotRunning:
            self.endpoint = Path(os.environ["LOCALAPPDATA"]) / (
                "RUA-G1-" + secrets.token_hex(8) + ".json"
            )
            os.environ["RUA_LAB_ENDPOINT"] = self.endpoint.name
            from PyQt5.QtCore import QProcessEnvironment

            env = QProcessEnvironment.systemEnvironment()
            for name in ("RUA_READ_TOKEN", "RUA_STEP_TOKEN"):
                env.remove(name)
            self.proc.setProcessEnvironment(env)
            self.proc.start(sys.executable, ["-B", str(ROOT / "sim" / "server.py")])
        self.auto = True
        self.retry.hide()
        self.started = time.monotonic()
        self.status.setText("正在连接本机仿真…")

    def serverExit(self, *_):
        self.ready = False
        if not self.closing and self.pages.currentIndex() == 0:
            self.status.setText("仿真服务已退出，请查看 sim/lab-service.log")
            self.retry.show()

    def poll(self):
        self.refreshHeader()
        if self.pages.currentIndex() == 1:
            self.status.setText(self.permission_label())
            return
        if not self.auto:
            return
        if time.monotonic() - self.started > 35:
            self.auto = False
            self.status.setText("仿真服务连接超时，请重试")
            self.retry.show()
            return
        if not self.endpoint.exists() or self.sim.blocked():
            return
        self.auto = False
        self.sim.open(False, self.profile)
        self.ready = bool(self.sim.session and self.sim.local)
        self.status.setText("本机仿真已连接" if self.ready else "仿真未连接")
        self.retry.setVisible(not self.ready)
        if self.ready and (self.skills or self.section == 1):
            self.route(self.section, self.skills)

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if not hasattr(self, "nav"):
            return
        compact = self.width() < 1450
        self.brand.setVisible(self.width()>=1340)
        for b in self.nav:
            b.setIconSize(QtCore.QSize(0, 0) if compact else QtCore.QSize(17, 17))
            b.setStyleSheet("QPushButton#nav{padding:7px 4px}" if compact else "")
        self.status.setFixedWidth(122 if compact else 140)

        if hasattr(self,"agent") and hasattr(self,"section"):
            self.fit_joint_page()

    def fit_joint_page(self):
        narrow = self.section==1 and self.width()<1290
        r=self.real
        r.visual_title.setText("G1" if narrow else "G1 数字孪生")
        for b in r.views+r.angles.buttons():
            b.setStyleSheet("QPushButton#segment{padding:5px 5px}" if narrow else "")
        for table in (r.joints,self.agent.editor.joints):
            item=table.horizontalHeaderItem(2)
            item.setText("rad/s" if narrow else "速度 rad/s")
            item.setToolTip("关节速度 rad/s")

    def route(self, n, skills=False):
        live = self.pages.currentIndex() == 1
        if (self.real.running and not (self.real.stable_hold() and n in (0,1)) and n != (0 if self.real.live_task else 1)) or (
            self.sim.blocked() and (skills != self.skills or n != self.section)
        ):
            self.status.setText("请等待操作完成")
            for i, b in enumerate(self.nav):
                b.setChecked(i == self.section)
            return
        self.agent_walk.cancel()
        if self.drawer.isVisible():
            self.showHistory()
        if n!=self.section or skills!=self.skills:self.hand_agent.cancel("切换页面")
        self.section = n
        self.fit_joint_page()
        self.skillTab.setVisible(not live)
        self.skills = bool(skills and n == 0 and not live)
        self.historyButton.setText("真机历史与依据" if live else "仿真历史与依据")
        for i, b in enumerate(self.nav):
            b.setChecked(i == n)
        self.skillTab.setEnabled(True)
        self.skillTab.setToolTip("仿真技能与短步遥控")
        self.back.setVisible(self.skills)
        self.entry.setPlaceholderText("输入任务，如「左手闭合 30%」「双手状态」「停止左手」" if live else "仿真任务，如「前进 2 米」「左手闭合 30%」「双手状态」")
        self.ai.setEnabled(not live or "scene" not in self.real.pending)
        self.ai.setVisible(True)
        self.ai.setToolTip(
            "AI 每次到位重新看图，按实测姿态规划下一步"
            if live
            else "仿真 Robot Agent 可发送模拟画面和状态，逐步看图纠偏"
        )
        self.entry.clear()
        r = self.real
        self.agent.mount(live)
        self.live_skills.setVisible(n==0 and not self.skills)
        self.agent.editor.set_visible(not live and n==1)
        for widget in r.inspector:
            widget.setVisible(live and n==1)
        r.body_layout.setStretch(0, 46 if n == 1 else 67)
        r.body_layout.setStretch(2, 30 if n == 1 else 33)
        if n == 2:
            self.config.refresh(r, live)
            page = self.config
        elif n == 3:
            self.logs.reload(live=live)
            page = self.logs
        elif n == 4:
            self.skydive.refresh(live)
            page = self.skydive
        elif n == 5:
            if not hasattr(self, "map_page"):
                from client.map_page import MapPage
                self.map_page = MapPage(self)
                self.map_slot = QWidget()
                self.content.addWidget(self.map_slot)
                self.layout().insertWidget(self.layout().indexOf(self.work)+1, self.map_page, 1)
            page = self.map_slot
        elif live:
            if n == 1:
                r.visual_tabs.setCurrentIndex(0)
            page = self.pages
        else:
            page = self.pages if self.skills else self.agent
            if n==1:
                r.visual_tabs.setCurrentIndex(0)
            if self.sim.session and self.sim.joints.isChecked():
                self.sim.joints.setChecked(False)
            self.sim.skills.setChecked(self.skills)
        self.chat.setVisible(n != 5)
        if self.agent_walk.view:
            self.agent_walk.view.hide()
        self.work.setVisible(n != 5)
        if hasattr(self, "map_page"):
            self.map_page.setVisible(n == 5)
        self.content.setCurrentWidget(page)
        self.content.setMinimumHeight(760 if n==1 else 690 if n==2 else 550 if n==3 else 610)
        self.work.verticalScrollBar().setValue(0)
        self.refreshHeader()

    def refreshHeader(self):
        live = self.pages.currentIndex() == 1
        r = self.real
        enabled = r.model_policy if live else (self.agent.model_config is not None
                  if self.agent_walk.agent_page() else getattr(self.sim,"model_on",False))
        self.ai.setText(
            "AI · 开" if enabled else "AI · 关"
        )
        self.stopbtn.setEnabled(not live or r.halt.isEnabled() or r.sdk_live.busy)
        self.stopbtn.setToolTip(
            "请求 Orin 停止并锁定，不能替代硬件急停"
            if live
            else "暂停抓取，停止仿真行走"
        )
        self.status.setToolTip(self.status.text()+("\n"+r.banner() if live else ""))
        self.ai.setStyleSheet(
            "color:#0066cf;background:#e4f0ff;border:1px solid #c5dfff;border-radius:12px;font-weight:600;"
            if enabled
            else "border-radius:12px;"
        )
        color=("#bf2429" if live and r.st.get("latched") else
               "#067751" if (r.online if live else self.ready) else
               "#ac5206" if live and r.active else "#68758a")
        if getattr(self,"status_color",None)!=color:
            self.status_color=color
            self.status.setStyleSheet("QLabel#status{color:"+color+"}")
        self.sim.settings.parentWidget().hide()
        if live and self.section == 0:
            self.live_skills.picker.refresh()
        elif self.skills:
            self.sim_picker.refresh()
        if self.section == 2:
            self.config.refresh(r, live)
        elif self.section == 4:
            self.skydive.refresh(live)
        preview = self.section == 0 and not self.skills
        self.pip.hide()
        r.tiles.activate(preview)

    def emergency(self):
        if hasattr(self, "map_page"):
            self.map_page.close_trial()
        self.agent_walk.cancel()
        self.hand_agent.cancel("急停")
        if self.pages.currentIndex() == 1:
            if self.real.sdk_live.busy:self.real.sdk_live.halt()
            if self.real.halt.isEnabled():
                self.real.stop()
        else:
            if self.agent.timer.isActive():
                self.agent.toggle()
            self.sim.walk("stop")
            self.status.setText("抓取暂停 · 仿真短步停止请求")

    def aiToggle(self):
        self.agent_walk.invalidate()
        self.hand_agent.cancel("AI 模式切换")
        if self.pages.currentIndex() == 1:
            import ai_settings
            r = self.real
            if r.model_policy:
                r.finish_task("AI 已关闭")
                r.model_policy = False
                if r.ai_step is not None:
                    r.zero_arm()
            else:
                cfg = ai_settings.load_config()
                if cfg is None:
                    self.sim.configure(1)
                    return
                prompt = (f"模型 {cfg.model}\n{cfg.base_url}\n"
                          "每轮发送 RGB、伪彩深度图、在线手机第三视角、指令、双臂状态、点测坐标和近期决策。含点测最多 4 次模型请求，按次计费。不会发送设备凭据。任务启动前确认一次。是否启用？")
                r.model_policy = QMessageBox.question(self,"模型决策",prompt,
                    QMessageBox.Yes|QMessageBox.No,QMessageBox.No)==QMessageBox.Yes
                r.policy_config = cfg
            self.refreshHeader()
            return
        if self.pages.currentIndex() == 0 and self.agent_walk.agent_page():
            import ai_settings
            if self.agent.model_config is not None:
                self.agent.set_model(None)
            else:
                cfg=ai_settings.load_config()
                if cfg is None:
                    self.sim.configure(1)
                    return
                prompt=(f"{cfg.model} · {cfg.base_url}\n每轮发送仿真彩色图、伪彩深度图、任务、点测坐标、双臂状态和近期决策。"
                        "每次任务最多 32 轮，每轮含点测最多 4 次请求，可能产生费用。仅控制 MuJoCo。启用后在底部输入任务。")
                if QMessageBox.question(self,"仿真 AI 视觉闭环",prompt,QMessageBox.Yes|QMessageBox.No,
                                        QMessageBox.No)==QMessageBox.Yes:
                    self.agent.set_model(cfg)
            self.refreshHeader()
            return
        if self.pages.currentIndex() == 0:
            self.sim.toggleAI()
            self.refreshHeader()

    def showHistory(self):
        live = self.pages.currentIndex() == 1
        history = self.real_history if live else self.sim.history
        if self.drawer.isVisible():
            self.drawer.hide()
            if live:
                history.hide()
            else:
                self.original_chat.insertWidget(self.history_index, history, 1)
                history.show()
            self.historyButton.setText("真机历史与依据" if live else "仿真历史与依据")
            return
        if not live:
            self.original_chat = history.parentWidget().layout()
            self.history_index = self.original_chat.indexOf(history)
            self.drawer.layout().addWidget(history)
        history.show()
        self.drawer.show()
        self.historyButton.setText("收起真机对话" if live else "收起仿真对话")
        history.follow()

    def permission_label(self):
        r = self.real
        if not r.online:
            return "连接中" if r.active else "真机未连接"
        if r.st.get("latched"):
            return "已锁停"
        if r.running:
            return "保持中" if r.at_hold else "执行中"
        if not r.st.get("body"):
            return "等待本体"
        flags = [
            n
            for k, n in (("arm_enabled", "手臂"), ("hand_enabled", "手部"), ("loco_enabled","短步"))
            if r.st.get(k) and (k!="loco_enabled" or r.walk_allowed)
        ]
        if flags:
            return "、".join(flags) + "已启用"
        if r.sdk_live.frames:
            status="锁停" if r.sdk_live.locks else "只读" if r.sdk_live.ros_mode!="control" else "在线"
            return "整机只读 · ROS 2 手"+status
        return "整机只读"

    def fill_draft(self, text):
        r = self.real
        hit = JOINT_DRAFT.fullmatch(text)
        if not hit:
            return "请按「预演 右肩俯仰 +2°」格式填写单轴增量。"
        side, name, value = hit.groups()
        deg = float(value)
        if not 0 < abs(deg) <= 6.8:
            return "单次微调请填 ±6.8° 以内的非零值。"
        if (
            ((r.running or r.st.get("busy")) and not r.stable_hold())
            or r.st.get("latched")
            or r.pending.intersection({"preview", "execute", "stop", "reset"})
        ):
            return "当前状态不允许修改草稿。"
        if any(sp.value() for sp in r.arm_spins):
            return "已有手臂增量，请先核对并清零。"
        self.route(1)
        r.device.setCurrentIndex(int(side == "右"))
        r.arm_spins[ARM.index(name)].setValue(deg)
        r.twin_mode.setCurrentIndex(1)
        r.preview_action()
        return f"已填入{side}{name} {deg:+.1f}°。请核对预演，确认前不会下发。"

    def scene_answer(self, scene, error):
        import json
        h = self.real_history
        if self.pages.currentIndex() == 1:
            self.status.setText(self.real.banner() if self.real.online else "真机未连接")
        if error or scene is None:
            h.answer(error or "暂未取得画面", ["未发送动作"], "真机视觉")
            return
        if "_tool_note" in scene:
            h.answer(scene["_tool_note"],["单步检查 · 到位后重新观察"],"Robot Agent")
            return
        from agent.scene_tool import summary
        answer = summary(scene)
        frames = scene.pop("_frames", [])
        if "_stages" in scene:
            from grasp_replay import StageReplay
            if getattr(self,"grasp_replay",None):
                self.grasp_replay.close()
            self.grasp_replay = StageReplay(self,frames,scene["first_stage"],scene.pop("_stages"))
            self.grasp_replay.show()
            answer += "\n分步仿真 · " + scene["first_stage"]["reason"] + "。本轮不生成真机指令。"
        if "simulation" in scene:
            report = scene["simulation"]
            answer += "\n\nMuJoCo 双掌抓放 · " + report["policy"]
            for i,reason in enumerate(report["decisions"],1):
                answer += f"\n决策 {i}  {reason}"
            for i, row in enumerate(report["trials"],1):
                gap = row["clearance_mm"]
                suffix = f" · 最小桌面间隙 {gap:.1f} mm" if gap is not None else ""
                if row.get("wrist_gap_mm") is not None:
                    suffix += f" · 双腕最小间隙 {row['wrist_gap_mm']:.2f} mm（{row['wrist_phase']}）"
                shift = row["params"]["shift"]*1000
                answer += f"\n第 {i} 次  {row['phase']} · {row['reason']}{suffix} · 横移 {shift:+.0f} mm"
            answer += "\n" + report["assumptions"] + "。未下发动作。"
            answer += "\n仅供离线回看。真机任务会重新观察，逐步检查。"
            if frames and report["trials"]:
                from grasp_replay import Replay
                if getattr(self,"grasp_replay",None):
                    self.grasp_replay.close()
                selected = report.get("chosen_trial")
                row = report["trials"][selected-1 if selected else -1]
                if selected:
                    row = dict(row,reason=report["execute_grasp"])
                self.grasp_replay = Replay(self,frames,row)
                self.grasp_replay.setWindowTitle("MuJoCo · 已通过的阶段" if selected else "MuJoCo · 本轮预演")
                self.grasp_replay.show()
        h.answer(answer, [
            f"独立深度帧 {scene['depth_frames']}，有效桌面 {scene['valid_frames']} 帧",
            "坐标单位为米，稳定性按各轴最大跨度 2 cm 筛选",
            json.dumps(scene, ensure_ascii=False, indent=2)
        ], "真机视觉")

    def ask(self):
        text = self.entry.text().strip()
        if not text:
            return
        live = self.pages.currentIndex() == 1
        h = self.real_history if live else self.sim.history
        self.entry.clear()
        if ("前" in text and not re.search("SLAM|地图|点云|栅格",text,re.I)
                and self.agent_walk.ask_front(text)):
            return
        if not live and self.agent_walk.submit(text):return
        if self.hand_agent.submit(text):return
        self.ask_general(text)

    def ask_general(self,text,*,coordinated=False):
        live = self.pages.currentIndex() == 1
        h = self.real_history if live else self.sim.history
        angle = JOINT_DRAFT.fullmatch(text)
        if live:
            r = self.real
            b = r.st.get("body") or {}
            self.config.refresh(r, True)
            answer = self.permission_label() + "   ·   " + r.permission.text()
            preview = is_grasp_preview(text)
            if text.strip() in ("急停","stop"):
                r.stop()
                answer = "已请求急停"
            elif text.strip() in ("释放","释放保持","release"):
                if r.release_btn.isEnabled():
                    r.release_hold()
                    answer = "已请求缓慢回位"
                else:
                    answer = "当前没有可释放的保持任务"
            elif r.live_task:
                if text.strip() in ("暂停","暂停任务","停止任务","暂停AI"):
                    r.finish_task("已暂停下一步，已下发的单步仍会执行到位并保持。")
                    return
                answer = "AI 正在按新画面调整。输入「暂停」可暂停下一步。"
            elif preview or text.strip() in ("observe_scene","识别桌面","识别","看桌面","看看桌","看到什么"):
                if r.running and not r.stable_hold():
                    answer = "正在运动或回位，等到位后再规划。"
                elif "scene" in r.pending:
                    answer = "正在识别，请稍候。"
                else:
                    self.route(0)
                    if "彩色" in text:
                        r.view.setCurrentIndex(0)
                    elif "深度" in text:
                        r.view.setCurrentIndex(1)
                    r.visual_tabs.setCurrentIndex(1)
                    if r.observe_scene(preview):
                        h.source = "真机 G1"
                        h.question(text)
                        if not self.drawer.isVisible():
                            self.showHistory()
                        self.status.setText("正在仿真抓放…" if preview else "正在读取桌面画面…")
                        return
                    answer = "请先连接真机，再输入「识别桌面」。"
            elif not angle and not text.startswith("预演") and not ("关节" in text or "轴" in text):
                if any(sp.value() for sp in r.arm_spins):
                    answer = "有未处理的手动草稿，请先清零。"
                elif r.begin_task(text,coordinated=coordinated):
                    self.route(0)
                    h.source = "真机 G1"
                    h.question(text)
                    h.answer("臂手协同 · 每步单独确认，闭合后暂停核验。" if coordinated else "任务已授权。正在看图规划，到位后自动复核。输入「暂停」可暂停下一步。",["尚未下发"],"Robot Agent")
                    return
                else:
                    answer = r.result.text() if coordinated else "未启动任务。请检查连接、模型配置或控制状态。"
            elif angle or text.startswith("预演"):
                answer = self.fill_draft(text)
            elif r.online:
                answer += "\n" + self.config.sensors.text().replace("\n\n", "   ")
                if "关节" in text or "轴" in text:
                    answer += "\n" + "   ".join(
                        f"{i} 轴 {v*57.29578:.1f}°"
                        for i, v in enumerate(b.get("q", []))
                    )
            evidence = [
                "本地控制请求" if text.strip() in ("急停","stop","释放","释放保持","release") else "本地处理 · 未发送动作",
                f"tick {b.get('tick','—')}",
                r.caminfo.text(),
                r.permission.text(),
            ]
        elif self.content.currentWidget() is self.agent and (
                angle or text.startswith("预演") or
                re.fullmatch(r"(?:微调)?[左右](?:"+"|".join(ARM)+r")\s*[+-][0-9.]+\s*[°度]?", text)):
            match = angle
            editor=self.agent.editor
            if not match or not 0<abs(float(match[3]))<=28.6:
                answer="请按「预演 右肩俯仰 +2°」填写，增量不超过 28.6°。"
            elif self.agent.timer.isActive() or not self.agent.renderer or self.agent.agent.collisions:
                answer="请先等待仿真就绪或结束当前动作。"
            else:
                self.route(1)
                editor.zero_arm()
                editor.device.setCurrentIndex(int(match[1]=="右"))
                editor.arm_spins[ARM.index(match[2])].setValue(float(match[3]))
                editor.preview_action()
                answer=editor.result.text()
            evidence=["仅仿真预演 · 未执行"]
        elif self.content.currentWidget() is self.agent and text in ("释放","释放保持","release","缓慢回位并释放"):
            if self.agent.activity.release.isEnabled():
                self.agent.release_hold()
                answer=self.agent.activity.status.text()
            else:
                answer="当前没有可释放的仿真动作"
            evidence=["仅 MuJoCo · 不连接真机"]
        elif not self.agent.with_table and text in ("随机摆放","开始抓取","把可乐罐放进篮子","把可乐放进篮子","双手抓取可乐","把可乐罐放进果篮"):
            answer="当前为无桌模式，请在连接与设置中选择「有桌子 · 桌面抓取」。"
            evidence=["未执行抓取"]
        elif (self.agent.model_config is not None and self.content.currentWidget() is self.agent
              and text not in ("随机摆放","暂停","继续","急停","停止")):
            p=self.agent
            if not p.renderer:
                self.status.setText("请等待仿真相机就绪")
                return
            if p.timer.isActive():
                answer="本轮正在运行，暂停后可更换任务。"
            else:
                p.start_ai("把可乐罐放进果篮" if text=="开始抓取" else text)
                answer="已开始仿真视觉闭环。每步到位后重新看图，右侧显示模型决策。"
            evidence=["仅 MuJoCo · 不连接真机"]
        elif text in (
            "急停","停止",
            "随机摆放",
            "开始抓取",
            "暂停",
            "继续",
            "把可乐罐放进篮子",
            "把可乐放进篮子",
            "双手抓取可乐",
            "把可乐罐放进果篮",
        ):
            self.route(0)
            p = self.agent
            if self.content.currentWidget() != p or not p.renderer:
                self.status.setText("等待仿真就绪后重试")
                return
            if text == "随机摆放":
                p.reset(secrets.randbelow(1000000))
            elif (text in ("暂停","停止","急停")) == p.timer.isActive():
                p.toggle()
            a = p.agent
            answer = (
                ("AI 视觉闭环" if p.model_config is not None else p.names[a.phase])
                + "   ·   "
                + ("正在运行" if p.timer.isActive() else "已暂停或待启动")
            )
            evidence = [
                f"MuJoCo 场景 {a.seed}，仿真 {a.d.time:.2f} 秒",
                f"RGB-D 可乐 {a.can.round(3)} m，果篮 {a.basket.round(3)} m" if a.seen_can and a.seen_basket else "RGB-D 目标被遮挡或未识别",
                f"双掌接触 {a.palm}",
            ]
        elif (
            self.sim.session
            and getattr(self.sim, "model_on", False)
            and not self.sim.blocked()
            and not self.agent.timer.isActive()
        ):
            self.route(0, True)
            h.source = "仿真技能"
            self.sim.submit(text)
            return
        else:
            answer = "可输入「随机摆放」「开始抓取」「暂停」「继续」。其他技能请等待仿真就绪并开启 AI。"
            evidence = ["未调用模型，未执行动作"]
        h.source = "真机 G1" if live else "仿真抓取"
        h.question(text)
        h.answer(answer, evidence, h.source)
        if not self.drawer.isVisible():
            self.showHistory()

    def select(self, n):
        current = self.pages.currentIndex()
        for i, b in enumerate(self.tabs):
            b.setChecked(i == current)
        if n == current:
            return
        self.agent_walk.invalidate()
        if self.agent_walk.active:
            self.agent_walk.cancel()
            self.status.setText("等待仿真停步后再切换")
            return
        self.hand_agent.cancel("切换工作模式")
        if self.real.running or self.sim.blocked():
            self.status.setText("请先停止当前操作，等待回执")
            return
        if self.drawer.isVisible():
            self.showHistory()
        if n == 1:
            self.auto = False
            if self.agent.timer.isActive():
                self.agent.toggle()
            if self.sim.session:
                self.sim.open(None)
            self.retry.hide()
        else:
            self.real.disconnect_lab()
        self.entry.clear()
        self.pages.setCurrentIndex(n)
        for i, b in enumerate(self.tabs):
            b.setChecked(i == n)
        if not n:
            self.start()
        else:
            self.status.setText(
                self.real.banner()
                if self.real.online
                else ("连接中" if self.real.active else "真机未连接")
            )
        self.route(0)

    def closeEvent(self, event):
        if hasattr(self, "map_page"):
            self.map_page.close_trial()
        self.hand_agent.cancel("窗口关闭")
        if self.real.running:
            self.real.stop()
            self.status.setText("正在请求停止，请等回执后关闭")
            event.ignore()
            return
        if not self.sim.close():
            event.ignore()
            return
        self.agent_walk.close()
        self.agent.shutdown()
        self.closing = True
        self.timer.stop()
        self.real.disconnect_lab()
        if self.real.twin.r:
            self.real.twin.r.close()
            self.real.twin.m = None
        if self.skydive.twin.r:
            self.skydive.twin.r.close()
            self.skydive.twin.m = None
        if self.proc.state() != QProcess.NotRunning:
            self.proc.kill()
            self.proc.waitForFinished(2500)
        self.endpoint.unlink(missing_ok=True)
        event.accept()


def launch(Main, app, profile):
    qt = app()
    name = "RUA.G1.Workbench"
    probe = QLocalSocket()
    probe.connectToServer(name)
    if probe.waitForConnected(400):
        return
    guard = QLocalServer()
    if not guard.listen(name):
        QMessageBox.warning(None, "RUA G1 工作台", "工作台已运行或无法建立本地会话。")
        return

    def report(*exc):
        with (ROOT / "client" / "error.log").open("a", encoding="utf8") as f:
            traceback.print_exception(*exc, file=f)

    sys.excepthook = report
    window = Shell(Main, profile)

    def activate():
        peer = guard.nextPendingConnection()
        if peer:
            peer.close()
        if window.isMinimized():
            window.showMaximized()
        window.raise_()
        window.activateWindow()

    guard.newConnection.connect(activate)
    window.showMaximized()
    if "--lab-test" in sys.argv:
        from lab_test import exercise

        exercise(qt, window)
    sys.exit(qt.exec_())
