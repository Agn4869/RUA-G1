"""Qt client for the RUA G1 lab HTTP API. No ROS, DDS or direct motor access."""

import base64, http.client, json, math, os, re, socket, subprocess, threading, time
from pathlib import Path
import numpy as np
from g1_visual import build_visual, button, card, depth_colors
import idle_pose
from lab_feedback import Feedback
from execution_log import Run
from PyQt5.QtWidgets import QTabBar,QSizePolicy
from g1_twin import TwinView
from joint_controls import NAMES, build_joint_tables, build_joint_controls, set_arm_draft
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QGridLayout, QHBoxLayout, QInputDialog, QLabel,
    QLineEdit, QMessageBox, QPushButton, QVBoxLayout, QWidget,
)
from PyQt5.QtGui import QPixmap, QImage, QColor
from PyQt5.QtCore import Qt, QTimer, pyqtSignal

from agent.run_audit import RunAudit
from agent.heartbeat import beats, BEAT_PERIOD, HEARTBEAT_TIMEOUT
AI_POSE_TOLERANCE = .015


def lidar_summary(lidar):
    ranges = (lidar or {}).get("ranges_mm") or {}
    parts = []
    for key,label in (("front","前"),("back","后"),("left","左"),("right","右")):
        value = ranges.get(key)
        parts.append(label + (f" {value/1000:.2f} m" if value is not None else " —"))
    return "雷达参考  ·  " + "    ".join(parts)


WALK_LABELS = {"forward":"↑ 前进","backward":"↓ 后退","left":"↶ 左转","right":"↷ 右转"}
ERRORS = {
    "WALK_FSM":"短步要求实测 FSM 501，未确认常规运控",
    "WALK_DISABLED":"短步未授权，请检查 --enable-loco 和控制令牌",
    "WALK_BUSY":"行走或站稳期间禁止手臂操作",
    "ARM_NOT_RELEASED":"请先确认手臂控制权已释放",
    "WALK_STOP_FAILED":"未确认停步，请立即核对物理急停",
    "WALK_STOPPED":"短步已中断",
    "WALK_DISCONNECTED":"短步连接已中断",
    "AUTH": "读取令牌错误",
    "START_LOCKED": "服务重启后的启动保护",
    "RELEASE_UNCONFIRMED_CHECK_PHYSICAL_STOP": "未确认控制权释放，请检查物理急停",
    "HEARTBEAT_TIMEOUT": "控制心跳超时",
    "CLIENT_DISCONNECTED": "上位机断开",
    "CLIENT_BEAT_ERROR": "上位机控制请求失败",
    "CLIENT_STATE_TIMEOUT": "上位机未及时收到本体状态",
    "CLIENT_CANCELLED": "上位机取消或断连",
    "OPERATOR_STOP": "收到停止指令",
    "STOP_REQUESTED": "控制服务收到停止信号",
    "STALE:body": "本体关节数据过期",
    "BODY_AGE": "本体数据到达过晚",
    "TEMPERATURE": "关节温度超限",
    "LOOP_TIMEOUT": "运动控制循环超时",
    "STAGE_CHANGED": "阶段已变化，请核对当前进度",
    "BODY_TIMEOUT": "本体数据超时",
    "HAND_TIMEOUT": "灵巧手反馈超时",
    "NO_BODY": "未收到本体数据",
    "HAND_URDF_REQUIRED": "请在 Orin 配置灵巧手 URDF",
    "TRACKING": "跟踪误差超限",
    "STOP_OR_TIMEOUT": "旧版记录：停止或心跳超时，未区分原因",
    "BODY_FAULT": "本体状态不允许动作",
    "TILT": "倾角超限",
    "TORSO_TILT": "躯干倾角超限",
    "CAMERA_STALE": "等待头部相机",
    "BODY_SPEED": "本体速度超限",
    "LOCK_CHANGED": "锁停状态已改变，请重新核对",
    "HAND_RECEIVER": "检查手部控制器订阅数量",
    "NOT_ARMED_OR_BUSY": "未授权、锁停或设备忙",
    "EXPIRED_PREVIEW": "预演与当前动作不匹配或已使用，请重新预演",
    "DEVICE_DISABLED": "服务端未开放该设备",
    "HAND_NOT_CONFIGURED": "该侧手部控制器未配置",
    "HAND_POSITION": "手指角度超限",
}


def speed_text(sample):
    if not sample:
        return ""
    i = sample["axis"]
    phase = {"takeover": "接管", "motion": "运动", "settle": "到位检查", "holding": "保持", "return": "回位", "handoff": "交还控制", "preflight": "预检", "reset": "解锁检查"}.get(sample["phase"], "")
    others = [f"{j:02} {NAMES[j]}" for j in sample.get("axes", []) if j != i]
    return (f"{phase}  ·  {i:02} {NAMES[i]}  ·  峰值 {sample['peak']:.4f} rad/s"
            + (f"  超过 {sample['limit']:g}" if sample.get("axes") else "")
            + (f"  ·  tick {sample['tick']}" if sample.get("tick") is not None else "")
            + ("  ·  同帧超速 " + "、".join(others) if others else ""))


def post(port, token, path, params=None, key="", timeout=1.2, connection=None):
    headers = {"Authorization": "Bearer " + token, "Content-Type": "application/json"}
    if key:
        headers["X-Step"] = key
    c = connection or http.client.HTTPConnection("127.0.0.1", port, timeout=timeout)
    c.timeout = timeout
    if c.sock is not None:
        c.sock.settimeout(timeout)
    try:
        c.request("POST", "/" + path, json.dumps(params or {}, allow_nan=False), headers)
        r = c.getresponse()
        raw = r.read(16000001)
        if len(raw) > 16000000:
            raise ValueError("响应过大")
        data = json.loads(raw)
        if r.status != 200:
            if data.get("speed_peak"):
                raise ValueError(speed_text(data["speed_peak"]))
            raise ValueError(data.get("error", "请检查 RUA G1 后端版本"))
        return data
    finally:
        if connection is None:
            c.close()


def control_worker(port, fn):
    # One socket per worker, never shared with images, approval or stop.
    # No retry: a failed read may follow a successful write.
    from contextlib import closing
    with closing(http.client.HTTPConnection("127.0.0.1", port)) as channel:
        return fn(channel)


def decode_frame(d, depth):
    if not depth:
        img = QImage.fromData(base64.b64decode(d["rgb_jpeg"]), "JPEG")
        if img.isNull():
            raise ValueError("无效图像")
        return img
    a = np.frombuffer(base64.b64decode(d["depth_f32le_m"]), "<f4").reshape(d["shape"])
    out = depth_colors(a)
    return QImage(out.data, out.shape[1], out.shape[0], out.strides[0], QImage.Format_RGB888).copy()


def bridge_token(host, env_name="RUA_READ_TOKEN"):
    """Read a credential over authenticated SSH; never log stdout."""
    ssh = Path(os.environ["SystemRoot"]) / "System32/OpenSSH/ssh.exe"
    try:
        result = subprocess.run(
            [str(ssh), "-T", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
             "-o", "ForwardAgent=no", "-o", "ClearAllForwardings=yes", "-o", "ConnectTimeout=5",
             host, f"docker exec rua-g1-lab printenv {env_name}"],
            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
            creationflags=subprocess.CREATE_NO_WINDOW, timeout=9,
        )
    except (OSError, subprocess.TimeoutExpired):
        raise ValueError("SSH 连接失败，请确认 G1 主机地址和免密登录。") from None
    if result.returncode == 255:
        raise ValueError("SSH 未连接，请核对 G1 地址、主机指纹和密钥。")
    if result.returncode or not re.fullmatch(rb"[A-Za-z0-9]{32,}", result.stdout.strip()):
        raise ValueError("未能自动读取令牌。请确认容器已启动、SSH 账号有 Docker 权限，或手动填写。")
    return result.stdout.strip().decode("ascii")


class LabPanel(QWidget):
    received = pyqtSignal(int, str, object, str)
    scene_ready = pyqtSignal(object, str)
    activity = pyqtSignal(str,str,str)
    plan_changed = pyqtSignal(object)
    controls_changed = pyqtSignal()
    camera_sample = pyqtSignal(object)

    def __init__(self):
        super().__init__()
        self.setObjectName("lab")
        from desktop_theme import LAB
        self.setStyleSheet(LAB)
        self.port = 18839
        self.generation = 0
        self.hold_home = None
        self.ai_step = None
        self.model_policy = False
        self.live_task = None
        self.arm_audit = self.walk_audit = None
        self.online = False
        self.inspect_rgb = QCheckBox("彩色识别 / 深度定位 · 只读")
        self.sight = QLabel("等待彩色画面")
        self.sight.setWordWrap(True)
        self.sight.setObjectName("muted")
        self.inspect_rgb.toggled.connect(self.inspect_changed)
        self.runs = {}
        self.running = False
        self.active = False
        self.process = None
        self.token = ""
        self.owner = None
        self.at_hold = self.releasing = False
        self.step_token = os.environ.get("RUA_STEP_TOKEN", "")
        self.pending = set()
        self.cancel = threading.Event()
        self.last = 0
        self.lastframe = 0
        self.multi_view = False
        self.last_multiview = 0.
        self.scene_sampling = threading.Event()
        self.laststatus = 0
        self.last_fsm = None
        self.st = {}
        self.previewed = None
        self.approved_plan = None
        self.feedback = Feedback()
        base = QVBoxLayout(self)
        base.setContentsMargins(16, 14, 16, 14)
        base.setSpacing(12)
        bar = QHBoxLayout()
        self.connection_bar = bar
        base.addLayout(bar)
        self.host = QLineEdit("G1")
        self.host.setPlaceholderText("已有隧道留空，或填写 user@Orin-IP")
        self.host.setToolTip("可填 SSH 别名或 user@IP。仅使用已知主机和本机密钥。留空连接本地 18839。")
        self.secret = QLineEdit()
        self.host.textChanged.connect(self.secret.clear)
        self.secret.setEchoMode(QLineEdit.Password)
        self.secret.setPlaceholderText("留空自动从 Orin 读取")
        self.secret.setToolTip("连接时通过 SSH 读取运行中容器的读取令牌。可手动填写覆盖，仅本次使用。")
        self.secret.returnPressed.connect(self.connect_lab)
        self.connectbtn = button("连接真机", self.connect_lab, "blue")
        self.disconnectbtn = button("断开", self.disconnect_lab)
        self.halt = button("停止动作并锁定", self.stop, "red")
        self.unlockbtn = button("解除锁停", self.unlock_lab, "orange")
        bar.addWidget(QLabel("SSH 主机"))
        bar.addWidget(self.host, 3)
        bar.addWidget(QLabel("读取令牌"))
        bar.addWidget(self.secret, 2)
        for b in (self.connectbtn, self.disconnectbtn, self.halt, self.unlockbtn):
            bar.addWidget(b)
        body = QHBoxLayout()
        base.addLayout(body, 1)
        body.setSpacing(12)
        left = QVBoxLayout()
        body.addLayout(left, 44)
        twin = TwinView()
        build_visual(self, left, twin, twin.preset, self.update_twin, self.clear_frame)
        hand,mid=build_joint_tables(self,left,body)
        right = QVBoxLayout()
        body.addLayout(right, 27)
        status = card(right, "连接状态")
        status.parentWidget().setMinimumHeight(125)
        header = QHBoxLayout()
        header.addWidget(status.takeAt(0).widget(), 1)
        self.status_unlock = button("解除锁停", self.unlock_lab, "orange")
        self.status_unlock.setEnabled(False)
        from phone_view import PhoneView
        self.phone = PhoneView(self)
        from view_tiles import ViewTiles
        self.tiles = ViewTiles(self)
        self.video_badge = QLabel("● 录像")
        self.video_badge.setStyleSheet("color:#c63232;font-weight:bold")
        self.video_badge.hide()
        header.addWidget(self.video_badge)
        header.addWidget(self.phone.button)
        header.addWidget(self.status_unlock)
        self.activity.connect(self.video_status)
        QApplication.instance().aboutToQuit.connect(self.stop_video)
        status.addLayout(header)
        self.unlock_note = QLabel()
        self.unlock_note.setTextFormat(Qt.PlainText)
        self.unlock_note.setWordWrap(True)
        self.unlock_note.hide()
        status.addWidget(self.unlock_note)
        self.info = QLabel("未连接")
        self.info.setWordWrap(True)
        status.addWidget(self.info)
        self.permission = QLabel("等待连接后读取控制权限")
        self.permission.setWordWrap(True)
        status.addWidget(self.permission)
        self.speed_info = QLabel()
        self.speed_info.setWordWrap(True)
        self.speed_info.setTextFormat(Qt.PlainText)
        status.addWidget(self.speed_info)
        self.lidar_hint = QLabel(lidar_summary(None))
        self.lidar_hint.setWordWrap(True)
        self.lidar_hint.setToolTip("MID-360 四向最近水平回波。忽略半径 35 cm 内和估计地面点。— 表示未知，不保证净空。")
        status.addWidget(self.lidar_hint)
        control=build_joint_controls(self,right)
        self.build_walk_controls(control)
        self.received.connect(self.consume)
        self.inspector = (hand.parentWidget(),mid.parentWidget(),control.parentWidget())
        self.side_layout=right
        self.view_layout=left
        self.body_layout=body
        self.recorder=idle_pose.Recorder()
        self.capture_btn=button("采集静止姿势",self.capture_idle)
        self.capture_btn.hide()
        self.capture_note=QLabel("已有实测参考" if self.twin.has_measurement else "尚未采集常规运动静止姿势")
        self.capture_note.setWordWrap(True)
        self.capture_note.setObjectName("muted")
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.poll)
        self.timer.start(100)
        self.changed()
        self.update_twin()

    def banner(self):
        if self.running and self.st.get("return_status"):
            return "真机  ·  " + self.permission.text()
        if self.releasing:
            return "等待回位确认"
        if self.at_hold:
            return "真机持续保持中   ·   可微调或释放"
        if self.running:
            return "真机动作执行中   ·   可随时请求停止"
        if self.online:
            return "真机在线   ·   " + self.permission.text()
        return "真机   ·   等待连接   /   本机端口 18839 或 SSH 转发"

    def _hand_slide(self, v):
        self.opening.blockSignals(True)
        self.opening.setValue(v)
        self.opening.blockSignals(False)
        self.changed()

    def _hand_spin(self, v):
        self.hand_slider.blockSignals(True)
        self.hand_slider.setValue(v)
        self.hand_slider.blockSignals(False)
        self.changed()

    def changed(self, *_):
        self.ai_step = None
        if hasattr(self,'debug_tabs'):
            i=self.device.currentIndex()
            if self.sender()==self.device:
                self.debug_tabs.blockSignals(True)
                self.debug_tabs.setCurrentIndex(int(i>=3))
                self.debug_tabs.blockSignals(False)
            self.filter_devices()
        hand = self.device.currentIndex() >= 3
        self.arm_mode.setVisible(not hand)
        self.release_btn.setVisible(not hand)
        self.arm_panel.setVisible(not hand)
        self.hand_panel.setVisible(hand)
        self.zero_btn.setVisible(not hand)
        self.previewed = None
        self.update_twin()
        self.buttons()

    def capture_idle(self):
        if self.recorder.active:
            self.recorder.active=False
            self.capture_note.setText("已取消。本机记录没有改变。")
            return
        if not self.capture_btn.isEnabled():return
        if QMessageBox.question(self,"采集常规运动静止姿势",
            "请确认 G1 已处于常规运动模式、双脚静止、没有执行动作。\n当前桥接可能不提供 FSM，模式需现场确认。\n只读取 29 轴角度，在本机保存为仿真起姿，不下发动作。",
            QMessageBox.Yes|QMessageBox.No,QMessageBox.No)!=QMessageBox.Yes:return
        if not self.online or self.running:return
        self.recorder.start()
        self.capture_note.setText("正在采集，请保持静止约 2 秒…")
        self.buttons()

    def observe_idle(self,state):
        if not self.recorder.active:return
        try:
            if self.running:raise ValueError("动作进行中，采集取消")
            record=self.recorder.feed(state)
            if not record:return
            idle_pose.save(record)
            self.twin.idle=record["q"]
            self.twin.has_measurement=True
            self.capture_note.setText("已保存 29 轴静止姿势，切回抓取仿真后生效。")
        except (ValueError,OSError) as exc:
            self.recorder.active=False
            self.capture_note.setText(str(exc))

    def stable_hold(self):
        return bool(self.online and self.owner and self.running and self.at_hold
                    and self.st.get("holding") and not self.st.get("latched")
                    and not self.releasing and not self.cancel.is_set()
                    and not self.pending.intersection({"adjust","join","release","stop"}))

    def build_walk_controls(self, control):
        self.walk_permission=QCheckBox("允许真机行走")
        self.walk_permission.toggled.connect(self.change_walk_permission)
        self.walk_allowed=False
        self.walk_buttons = {}
        self.debug_tabs=QTabBar()
        self.debug_tabs.setExpanding(True)
        self.debug_tabs.setDrawBase(False)
        self.debug_tabs.setStyleSheet("QTabBar::tab{background:#edf1f6;color:#455468;padding:7px 12px;border-radius:6px;margin:1px} QTabBar::tab:selected{background:#1766c1;color:white;font-weight:600}")
        for name in ('手臂','灵巧手','行走'):self.debug_tabs.addTab(name)
        self.last_device=[0,3]
        control.insertWidget(1,self.debug_tabs)
        self.filter_devices()
        self.debug_tabs.currentChanged.connect(self.switch_mode)
        box=self.walk_box=QWidget()
        grid = QGridLayout(box)
        grid.setContentsMargins(0,0,0,0)
        self.walk_info = QLabel()
        self.walk_info.setWordWrap(True)
        grid.addWidget(self.walk_info,0,0,1,2)
        for i,(direction,label) in enumerate(WALK_LABELS.items()):
            btn = button(label,lambda checked=False,d=direction:self.start_walk(d))
            btn.setAutoRepeat(False)
            self.walk_buttons[direction]=btn
            grid.addWidget(btn,1+i//2,i%2)
        self.walk_stop = button("立即停步并锁停",self.stop,"orange")
        grid.addWidget(self.walk_stop,3,0,1,2)
        self.ai_walk = QCheckBox("允许下一次 AI 任务使用短步")
        grid.addWidget(self.ai_walk,4,0,1,2)
        control.insertWidget(2,box)
        box.hide()
        grid.setRowStretch(5,1)
        self.mode_note.setSizePolicy(QSizePolicy.Preferred,QSizePolicy.Maximum)
        self.walk_info.setSizePolicy(QSizePolicy.Preferred,QSizePolicy.Maximum)
        control.addStretch(1)

    def filter_devices(self):
        idx=self.device.currentIndex()
        group=int(idx>=3)
        self.last_device[group]=idx
        for row in range(5):
            self.device.view().setRowHidden(row,(row>=3)!=bool(group))

    def switch_mode(self,index):
        self.mode_help.setChecked(False)
        self.previewed=None
        if index!=2:
            self.device.setCurrentIndex(self.last_device[index])
        self.changed()

    def change_walk_permission(self,on):
        self.walk_allowed=on
        if not on:
            self.ai_walk.setChecked(False)
            if self.live_task:
                self.live_task["walk_allowed"]=False
            if "walk" in self.pending and self.active:
                self.stop()
        self.buttons()

    def walk_ready(self):
        return (self.walk_allowed and self.online and self.active and self.st.get("loco_enabled")
                and self.st.get("body") and not self.st.get("latched")
                and not self.st.get("busy") and not self.st.get("holding")
                and not self.owner and not self.running and not self.cancel.is_set()
                and not self.pending.intersection({"walk","stop","reset","preview","scene","release"}))

    def start_walk(self,direction,task=None):
        if direction not in WALK_LABELS or self.live_task is not task:
            return
        if not self.walk_ready() or (task and not task.get("walk_allowed")):
            if task:
                self.finish_task("短步条件已变化，未发送")
            return
        port,token,key = self.port,self.token,self.step_token
        host,cancel = self.host.text().strip(),self.cancel
        if not key and not host:
            key,ok=QInputDialog.getText(self,"短步授权","控制令牌",QLineEdit.Password)
            if not ok or not key.strip() or not self.walk_ready() or cancel is not self.cancel:
                return
            self.step_token=key=key.strip()
        self.running=True
        self.previewed=self.approved_plan=None
        self.walk_audit=task.get("trace") if task else None
        if task:
            self.walk_audit.event("execution",status="walk_requested",direction=direction)
            task["phase"]="walking"
        self.activity.emit("短步 · "+WALK_LABELS[direction],"walk · "+WALK_LABELS[direction],"send")
        def send():
            credential=key or bridge_token(host,"RUA_STEP_TOKEN")
            if not self.walk_allowed or cancel.is_set() or self.live_task is not task or not self.online:
                raise ValueError("短步已取消")
            result=post(port,token,"walk",dict(direction=direction),credential,timeout=18.)
            if not result.get("settled") or not result.get("stopped"):
                raise ValueError("未确认停步，请检查急停")
            return task
        self.runs["walk"]=Run("行走","短步 · "+WALK_LABELS[direction])
        self.runs["walk"].link(task)
        self.async_call("walk",send)
        self.buttons()

    def buttons(self):
        enabled = bool(self.st.get("loco_enabled") and self.online)
        self.walk_stop.setEnabled(bool(self.active and self.token and enabled))
        self.walk_stop.setVisible(enabled)
        enabled=enabled and self.walk_allowed
        self.ai_walk.setVisible(enabled)
        for btn in self.walk_buttons.values():
            btn.setEnabled(bool(self.walk_ready() and not self.live_task))
        self.ai_walk.setEnabled(enabled and not self.live_task)
        if not enabled:
            self.ai_walk.setChecked(False)
        phase=self.st.get("walk_phase")
        self.walk_info.setText(("请在连接与设置中允许真机行走" if not self.walk_allowed else "Orin 未启用行走服务" if self.online else "请先连接真机") if not enabled else
            {"checking":"正在核对 FSM 501","moving":"行走中","stopping":"正在停步","settling":"停步后等待站稳"}.get(phase,
            "请先释放双臂" if self.owner else "点按即走 1 秒 · 直行 0.20 m/s · 转向 0.35 rad/s · 请确认净空"))
        self.capture_btn.setText("取消采集" if self.recorder.active else "采集静止姿势")
        self.capture_btn.setEnabled(bool(self.online and self.st.get("body") and not self.running and not self.st.get("busy") and not self.st.get("latched")))
        hand = self.device.currentIndex() >= 3
        self.connectbtn.setEnabled(not self.active and not self.running and (not hasattr(self,"connection_allowed") or self.connection_allowed()))
        self.host.setEnabled(not self.active)
        self.secret.setEnabled(not self.active)
        self.disconnectbtn.setEnabled(self.active and not self.running)
        self.halt.setEnabled(self.active and bool(self.token))
        self.unlockbtn.setEnabled(
            bool(
                self.online
                and not self.running
                and not self.st.get("busy")
                and self.st.get("latched")
                and self.st.get("body")
                and "stop" not in self.pending
                and (self.st.get("arm_enabled") or self.st.get("hand_enabled") or self.st.get("loco_enabled"))
                and "reset" not in self.pending
            )
        )
        self.status_unlock.setEnabled(self.unlockbtn.isEnabled())
        if not self.online:
            reason = "请先在「连接与设置」中连接真机"
        elif not self.st.get("latched"):
            reason = "当前没有锁停"
        elif self.unlockbtn.isEnabled():
            reason = "确认停止原因已排除后解除锁停，不会恢复上次动作"
        elif "reset" in self.pending or "stop" in self.pending or self.running or self.st.get("busy"):
            reason = "等待当前操作完成"
        else:
            reason = "等待有效本体状态和已启用的控制通道"
        for unlock in (self.unlockbtn,self.status_unlock):
            unlock.setToolTip(reason)
        holding = bool(self.running and self.owner and self.at_hold and self.st.get("holding")
                       and not self.releasing and not self.cancel.is_set() and "adjust" not in self.pending)
        editable = not self.running or self.stable_hold()
        # Selection only edits the draft. Capabilities still gate preview and execution.
        self.arm_mode.setEnabled(not self.running)
        self.inspect_rgb.setEnabled(not self.running)
        wants_hold = not hand and self.arm_mode.currentIndex() == 1
        supports_hold = self.st.get("hold_supported") is True
        if hand:
            tip = "100% 张开，0% 闭合。单步最多推进 ±6.8°。"
        elif self.running:
            tip = "保持中可微调，切换模式前请先释放。" if holding else "动作结束后可切换模式。"
        elif wants_hold and not self.online:
            tip = "已选择持续保持。连接真机后检查服务是否支持。"
        elif wants_hold and not supports_hold:
            tip = "Orin 未报告支持持续保持。请选择单步回位，或检查桥接版本。"
        elif wants_hold:
            tip = "保持后可微调。正常释放会缓慢回到接管姿态。" if self.st.get("smooth_return") else "保持后可微调。当前服务未报告支持缓慢回位。"
        else:
            tip = "拖动滑块调整增量（±28.6°），右侧显示「当前° → 目标°」，3D 视图实时预览。"
        self.tip.setText(tip)
        self.arm_mode.setToolTip(tip)
        fid=(self.st.get("body") or {}).get("fsm_id")
        mode={0:"零力矩",1:"阻尼",501:"常规运控",802:"走跑"}.get(fid,"未映射")
        readback="未连接" if not self.online else "FSM 未回读" if fid is None else f"FSM {fid} · {mode}"
        self.mode_note.setText("真机 G1 · "+readback+" · "+("灵巧手" if hand else self.arm_mode.currentText()))
        self.release_btn.setText("缓慢回位并释放" if self.st.get("smooth_return") else "释放保持")
        self.release_btn.setEnabled(bool(self.owner and self.running and not self.releasing
                                         and not self.cancel.is_set() and "release" not in self.pending))
        self.execute.setText("确认微调…" if holding else
                             "确认并保持…" if not hand and self.arm_mode.currentIndex() else "确认实机单步…")
        self.preview.setText("预演微调" if holding else "预演单步")
        for w in (self.device, self.opening, self.hand_slider, *self.arm_sliders, *self.arm_spins):
            w.setEnabled(editable)
        for i in (3,4):
            self.device.model().item(i).setEnabled(not self.running)
        self.zero_btn.setEnabled(editable)
        ok = (
            self.online
            and editable and self.step_current() and "scene" not in self.pending
            and (holding or not self.st.get("busy"))
            and (not wants_hold or supports_hold)
            and "stop" not in self.pending and "reset" not in self.pending
            and not self.st.get("latched")
            and bool(self.st.get("body"))
        )
        if self.ai_step is not None:
            self.tip.setText("AI 双臂单步 · 清零后恢复手动" if self.step_current() else "草稿失效，请清零并重新生成")
        if hand:
            ok = ok and bool(self.st.get("hands", {}).get(self.action()["side"]))
        self.preview.setEnabled(bool(ok and "preview" not in self.pending))
        for idx,qb in enumerate(self.quick_btns):
            qb.setEnabled(bool(ok and "preview" not in self.pending and (not self.running or idx<2)))
        self.execute.setEnabled(
            bool(
                ok
                and self.previewed == self.action()
                and self.st.get("hand_enabled" if hand else "arm_enabled")
            )
        )

        self.sdk_live.layout_mode()
        self.lidar_hint.setText(lidar_summary(self.st.get("lidar") if self.online else None))
        self.controls_changed.emit()

    def step_current(self):
        if self.ai_step is None:
            return True
        _,q,created,gen,owner = self.ai_step
        body = self.st.get("body") or {}
        measured = np.asarray(body.get("q"),float)
        return (self.model_policy and self.online and self.generation==gen and self.owner==owner
                and time.monotonic()-created < 180 and measured.shape==(29,)
                and np.max(np.abs(measured-q))<=AI_POSE_TOLERANCE)

    def action(self):
        if self.ai_step is not None:
            return self.ai_step[0]
        i = self.device.currentIndex()
        if i >= 3:
            return dict(
                kind="hand", side="left" if i == 3 else "right", opening=self.opening.value() / 100
            )
        q = [round(math.radians(sp.value()), 4) for sp in self.arm_spins]
        return dict(
            kind="arm",
            **({"hold": True} if self.arm_mode.currentIndex() else {}),
            delta={
                side: q
                for side in (("left", "right") if i == 2 else ("left",) if i == 0 else ("right",))
            },
        )

    def connect_lab(self):
        if hasattr(self,"connection_allowed") and not self.connection_allowed():return
        if self.active or self.running:
            return
        host = self.host.text().strip()
        if host and not re.fullmatch(r"[a-zA-Z0-9_][a-zA-Z0-9_@.-]*", host):
            self.info.setText("请填写 SSH 别名或 user@IP")
            return
        token = self.secret.text().strip()
        if not host and not token:
            token = os.environ.get("RUA_READ_TOKEN", "")
        if host and not token:
            self.generation += 1
            self.active = True
            self.info.setText("正在通过 SSH 获取读取令牌…")
            self.buttons()
            self.async_call("credential", lambda: bridge_token(host))
            return
        if not re.fullmatch("[a-zA-Z0-9]{32,}", token):
            self.info.setText("请填写读取令牌，或填写 SSH 主机后留空自动获取。")
            return
        self.open_bridge(host, token)

    def open_bridge(self, host, token):
        self.step_token = "" if host else os.environ.get("RUA_STEP_TOKEN","")
        self.unlock_note.hide()
        self.port = 18839
        if host:
            if not re.fullmatch(r"[a-zA-Z0-9_][a-zA-Z0-9_@.-]*", host):
                self.info.setText("请填写 SSH 别名或 user@IP")
                return
            with socket.socket() as s:
                s.bind(("127.0.0.1", 0))
                self.port = s.getsockname()[1]
            try:
                ssh = Path(os.environ["SystemRoot"]) / "System32/OpenSSH/ssh.exe"
                self.process = subprocess.Popen(
                    [
                        str(ssh),
                        "-NT",
                        "-o",
                        "BatchMode=yes",
                        "-o",
                        "StrictHostKeyChecking=yes",
                        "-o",
                        "ExitOnForwardFailure=yes",
                        "-o",
                        "ConnectTimeout=5",
                        "-o",
                        "ForwardAgent=no",
                        "-L",
                        f"127.0.0.1:{self.port}:127.0.0.1:18839",
                        host,
                    ],
                    creationflags=subprocess.CREATE_NO_WINDOW,
                    stdin=subprocess.DEVNULL,
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
            except OSError:
                self.info.setText("SSH 不可用，请改用已有隧道。")
                return
        self.generation += 1
        self.active = True
        self.cancel = threading.Event()
        self.token = token
        self.info.setText("正在连接 Orin…")
        self.result.setText("正在读取本体状态，尚未发送任何动作。")
        self.began = time.monotonic()
        self.buttons()
        self.poll()

    def inspect_changed(self, enabled):
        if enabled:
            if self.view.currentIndex() != 1:
                self.view.setCurrentIndex(0)
            self.visual_tabs.setCurrentIndex(1)
        self.clear_frame()

    def clear_frame(self, *args):
        if self.twin.simulator is not None:
            return self.twin.simulator.change_feed()
        self.sight.setText(("等待彩色画面", "等待深度定位", "请切换到彩色或深度图")[self.view.currentIndex()])
        lidar = self.view.currentIndex() == 2
        self.radius.setVisible(lidar)
        self.photo.tools.setVisible(lidar)
        self.photo.clear_cloud()
        self.photo.setText("等待 MID-360 点云" if lidar else "画面过期 · 等待新帧" if self.st.get("camera_stale") else "等待相机画面")
        self.caminfo.setText("暂无新帧")
        self.lastframe = 0

    def disconnect_lab(self, *_):
        self.walk_permission.setChecked(False)
        self.finish_task("AI 已暂停")
        if self.ai_step is not None:
            self.zero_arm()
        if self.running:
            return
        if self.recorder.active:self.capture_idle()
        if "scene" in self.pending:
            self.scene_ready.emit(None, "连接已断开，识别已取消")
        self.generation += 1
        self.active = self.online = False
        self.sdk_live.end()
        self.tiles.frames.clear()
        self.cancel.set()
        self.pending.clear()
        self.token = ""
        self.step_token = ""
        self.unlock_note.hide()
        self.secret.clear()
        self.st = {}
        self.last = self.lastframe = self.laststatus = 0
        self.previewed = None
        self.feedback.until = 0
        self.info.setText("未连接")
        self.speed_info.clear()
        self.permission.setText("等待连接后读取控制权限")
        self.result.setText("已断开。连接后需重新预演。")
        self.clear_frame()
        self.paint_data()
        self.buttons()
        if self.process is not None:
            if self.process.poll() is None:
                self.process.terminate()
            self.process = None

    def video_status(self, status, text, tone):
        task = self.live_task
        if task and task.get("video") and status:
            prefix = "" if status.startswith("第") else f"第 {task['rounds']} 轮 · "
            task["video"].label = prefix+status+" · "+task.get("action","观察")

    def stop_video(self):
        if self.live_task and self.live_task.get("video"):
            self.live_task["video"].stop()
        self.video_badge.hide()

    def finish_task(self, text, status="已暂停", tone="warn"):
        self.stop_video()
        task,self.live_task = self.live_task,None
        if task is None:
            return
        if task.get("coord") and task["phase"]=="hand" and self.sdk_live.busy:
            self.sdk_live.halt()
        if task.get("audit"):
            task["audit"].round(task["rounds"]).event("task_end",status=status,detail=text)
        if self.ai_step is not None:
            self.zero_arm()
        self.activity.emit(status,status+"\n"+text,tone)
        self.result.setText(text)
        self.scene_ready.emit({"_tool_note":text},"")

    def probe_fsm_id(self):
        fid=(self.st.get("body") or {}).get("fsm_id")
        if fid is not None:
            self.last_fsm=fid
            return fid
        if self.active and self.token and self.st.get("loco_enabled") and not self.running and not self.st.get("busy"):
            try:
                res=post(self.port,self.token,"fsm",timeout=0.6)
                if res.get("code")==0 and res.get("fsm_id") is not None:
                    self.last_fsm=res["fsm_id"]
                    return self.last_fsm
            except Exception:
                pass
        return self.last_fsm

    def fsm_reminder(self,fid):
        if fid==501:
            return "\n底层状态：已确认 FSM 501（常规运控）。"
        if fid is not None:
            return f"\n提醒：当前底层 FSM {fid}（非 501 常规运控），原地站立不会迈步救平衡，请确认已挂好吊绳或先切至 FSM 501。"
        return "\n提醒：当前未能回读底层 FSM，请确认处于常规平衡模式或已挂好保护吊绳。"

    def begin_task(self,text,*,coordinated=False):
        coord = None
        if coordinated:
            from agent.live_agent import single_arm
            from arm_hand import Coordination
            side = single_arm(text)
            if not side or self.running or self.live_task or self.owner:
                self.result.setText("请明确左手或右手，协同需从整机空闲状态开始")
                return False
            coord = Coordination(self,side,AI_POSE_TOLERANCE)
            try:
                coord.check()
            except ValueError as exc:
                self.result.setText(str(exc))
                return False
            self.result.setText("协同任务未启动或已取消")
        def ready():
            return (not self.live_task and self.online and not self.cancel.is_set()
                    and not self.st.get("latched") and not self.releasing
                    and (self.stable_hold() if self.running else not self.st.get("busy"))
                    and not self.pending.intersection({"scene","preview","stop","reset","adjust","release","task_key"}))
        if not ready():
            return False
        import ai_settings
        cfg=ai_settings.load_config()
        if cfg is None:
            self.result.setText("请先配置图文模型")
            return False
        gen,owner=self.generation,self.owner
        prompt=(f"任务：{text}\n模型：{getattr(cfg,'model','已配置模型')}  {getattr(cfg,'base_url','')}\n"
                "每轮发送彩色与伪彩深度对照图、任务、双臂状态、点测坐标和近期决策。含点测每轮最多 4 次模型请求，按次计费。\n"
                "手机在线时会附上第三视角。任务期间头部彩色及在线手机画面将录入本机复盘视频。\n"
                "确认后双臂将自动移动、保持和纠偏，直到任务结束、释放、暂停或急停。"
                "每步最多 0.25 rad。本地只检查自碰撞和双腕间距，不检测外部障碍。请确认吊装、净空和急停就绪。")
        if coord:
            prompt=prompt.split("确认后双臂")[0]+(
                "\n单侧臂手协同 · 将发送手指位置与机身姿态。每步单独确认，手臂到位后保持。"
                "闭合后暂停，不提起、不行走。桌面为估计值，未验证平衡或提手接触。"
                "请先排查倾斜原因并确认吊装支撑、净空与急停。")
        walk_allowed=bool(not coord and self.walk_allowed and self.ai_walk.isChecked() and self.st.get("loco_enabled"))
        if walk_allowed:
            prompt+="\n本任务可行走。模型可多次决定短步，每次 1 秒，保持时先回位。请确认路径净空。"
        fsm_id=self.probe_fsm_id()
        prompt+=self.fsm_reminder(fsm_id)
        key=self.step_token
        if not key and not self.host.text().strip():
            key,ok=QInputDialog.getText(self,"启动真机任务",prompt+"\n输入控制令牌并确认启动：",QLineEdit.Password)
            if not ok or not key.strip():
                return False
        elif QMessageBox.question(self,"启动真机任务",prompt,
                QMessageBox.Yes|QMessageBox.No,QMessageBox.No)!=QMessageBox.Yes:
            return False
        if not ready() or (gen,owner)!=(self.generation,self.owner) or ai_settings.load_config()!=cfg:
            return False
        self.step_token=key.strip()
        self.model_policy=True
        self.policy_config=cfg
        self.live_task = dict(coord=coord,text=text,audit=RunAudit("live",text),history=[],plan={},phase="read",rounds=0,config=cfg,walk_allowed=walk_allowed)
        self.live_task["audit"].round(0).event("fsm_check",fsm_id=fsm_id)
        from agent.task_video import TaskVideo
        self.live_task["video"] = TaskVideo(self.live_task["audit"], self.phone.latest)
        self.live_task["video_poll"] = 0
        self.video_badge.setText("● 录像")
        self.video_badge.setToolTip(str(self.live_task["audit"].path/"video.mp4"))
        self.video_badge.show()
        self.ai_walk.setChecked(False)
        self.activity.emit("正在准备任务","任务已确认\n"+text,"start")
        if not self.step_token and (self.st.get("arm_enabled") or walk_allowed):
            host,task=self.host.text().strip(),self.live_task
            self.async_call("task_key",lambda:(task,bridge_token(host,"RUA_STEP_TOKEN")))
        else:
            self.next_observation()
        return True

    def next_observation(self):
        task = self.live_task
        if task is None or task["phase"]!="read":
            return
        task["rounds"] += 1
        task["action"]="observe"
        task["trace"]=task["audit"].round(task["rounds"])
        task["trace"].event("observe",plan=task["plan"])
        task["phase"]="thinking"
        note = f"第 {task['rounds']} 次观察 · 正在采集新画面和关节反馈"
        self.activity.emit(f"第 {task['rounds']} 轮 · 正在看图",f"第 {task['rounds']} 轮 · observe","read")
        self.result.setText(note)
        if task.get("coord"):
            try:
                task["snapshot"]=task["coord"].check()
            except ValueError as exc:
                self.finish_task(str(exc))
                return
        if not self.observe_scene(task=task):
            self.finish_task("当前状态无法继续观察，已暂停。")

    def pose_changed(self, step):
        measured = np.asarray((self.st.get("body") or {}).get("q"),float)
        return (measured.shape==(29,) and np.isfinite(measured).all()
                and np.max(np.abs(measured-step[1])) > AI_POSE_TOLERANCE)

    def retry_pose(self, task, step):
        # Only before dispatch. Never retry an ambiguous write or resume a cancelled task.
        if self.live_task is not task:
            return
        if (not self.model_policy or not self.online or self.cancel.is_set() or self.st.get("latched")
                or self.generation!=step[3] or self.owner!=step[4] or self.releasing
                or (self.owner and not self.stable_hold())):
            self.finish_task("控制状态已变化，已暂停。")
            return
        if task.pop("step",None) is step and task["history"]:
            task["history"].pop()  # The discarded proposal never moved the arms.
        self.approved_plan = self.previewed = None
        if self.ai_step is step:
            self.zero_arm()
        task["phase"]="read"
        task["trace"].event("execution",status="pose_changed",sent=False)
        note="姿态已变化，旧动作未下发。正在重新取图规划。"
        self.result.setText(note)
        self.activity.emit("姿态变化 · 正在重算","姿态变化重算\n"+note,"warn")
        self.scene_ready.emit({"_tool_note":note},"")
        QTimer.singleShot(250,lambda: self.next_observation() if self.live_task is task else None)

    def accept_decision(self,task,decision,step):
        if self.live_task is not task or not self.model_policy or self.cancel.is_set():
            return
        tool = decision["tool"]
        task["action"] = tool+" · "+decision["reason"]
        task["trace"].event("selected",decision=decision)
        note = f"第 {task['rounds']} 轮 · {tool} · "+decision["reason"]

        if tool!="stop" and (tool=="pose_changed" or self.pose_changed(step)):
            self.retry_pose(task, step)
            return
        if task.get("coord") and tool in ("hand_open","hand_pre_grasp","hand_close"):
            try:
                task["coord"].hand(task,step,decision)
            except ValueError as exc:
                if self.live_task is task:
                    self.finish_task(str(exc))
            return
        if tool=="done":
            self.finish_task("模型结束决策，请核实现场。","决策结束 · 原地保持中" if self.owner else "决策结束","ok")
            return
        if tool=="stop":
            self.stop()
            return
        if tool=="walk":
            if not self.walk_allowed or not task.get("walk_allowed") or time.monotonic()-step[2]>=45:
                self.finish_task("短步未授权或观察已过期")
                return
            task["history"].append(decision)
            del task["history"][:-4]
            if self.owner:
                if not self.stable_hold() or self.owner!=step[4] or not self.release_btn.isEnabled():
                    self.finish_task("保持状态已变化，未行走")
                    return
                task.update(phase="walk_release",walk_direction=decision["direction"])
                self.release_hold(for_walk=True)
            else:
                self.start_walk(decision["direction"],task)
            return
        if tool=="release":
            authorized = (self.stable_hold() and step[4]==self.owner
                          and self.generation==step[3] and time.monotonic()-step[2]<180)
            if authorized:
                self.arm_audit=task["trace"]
                self.finish_task("回位路径检查通过，正在请求释放。","准备回位","ok")
            else:
                self.finish_task("请手动确认释放保持。")
            if authorized:
                self.release_hold()
            return
        from shared_skills import log_check
        log_check(decision,self.activity.emit)
        task["history"].append(decision)
        self.scene_ready.emit({"_tool_note":note},"")
        del task["history"][:-4]
        if tool=="replan" and sum(item["tool"]=="replan" for item in task["history"][-3:])==3:
            self.finish_task("连续三次未找到可行步，已暂停。"+decision["reason"])
            return
        if tool in ("observe","replan"):
            task["phase"]="read"
            QTimer.singleShot(100,self.next_observation)
            return
        self.zero_arm()
        self.device.setCurrentIndex(2)
        self.arm_mode.setCurrentIndex(1)
        self.ai_step = step
        self.arm_panel.hide()
        self.twin_mode.setCurrentIndex(1)
        self.update_twin()
        self.buttons()
        if not self.preview.isEnabled() or not self.step_current():
            self.finish_task("当前姿态或授权变化，已暂停")
            return
        task["phase"]="preview"
        task["step"]=step
        self.preview_action()

    def observe_scene(self, preview=False, *, task=None):
        instruction = task["text"] if task else None
        owner = self.owner
        def stable():
            return self.owner==owner and self.stable_hold()
        if not self.online or (self.running and not stable()) or "scene" in self.pending:
            return False
        port, token = self.port, self.token
        gen = self.generation
        if instruction:
            if not self.model_policy or self.st.get("latched") or self.pending.intersection({"preview","reset","stop"}):
                return False
            self.zero_arm()
            preview = True
        sampling = self.scene_sampling = threading.Event()
        config = task["config"] if task else self.policy_config if preview and self.model_policy else None
        def cancel():
            return ((task is not None and self.live_task is not task) or self.generation != gen or not self.online or
                    (self.running and not stable()) or self.owner!=owner or
                    (instruction and (not self.model_policy or self.owner!=owner or self.cancel.is_set())))
        def observe():
            from agent.scene_tool import observe_scene
            preview_frame = None
            def read():
                nonlocal preview_frame
                if cancel():
                    raise ValueError("采样已取消")
                try:
                    frame = post(port, token, "frame", {}, timeout=1.4)
                except ValueError as exc:
                    if task and str(exc)=="CAMERA_STALE":
                        return {}
                    raise
                if cancel():
                    raise ValueError("采样已取消")
                if not task and config and frame.get("rgb_jpeg"):
                    preview_frame = frame
                self.received.emit(gen,"scene_frame",frame,"")
                return frame
            def capture(**kw):
                # Reuse the five RGB-D samples for display. Release the stream
                # before model inference, planning, or playback rendering.
                sampling.set()
                try:
                    if task:
                        from agent.rgbd import observe_rgbd
                        return observe_rgbd(read,**kw)
                    return observe_scene(read,**kw)
                finally:
                    sampling.clear()
            if not preview:
                return capture()
            lidar_ranges = None
            body = {}
            held_snapshot = None
            def joints():
                nonlocal lidar_ranges, body, held_snapshot
                state = post(port,token,"state",{},timeout=1.4)
                held_snapshot = state.get("held_target") if owner else None
                lidar_ranges = (state.get("lidar") or {}).get("ranges_mm")
                body = state.get("body") or {}
                q = np.asarray(body.get("q"),float)
                if state.get("latched") or (owner and not state.get("holding")) or state.get("busy") and not (stable() and state.get("holding")) or q.shape != (29,) or not np.isfinite(q).all():
                    raise ValueError("请等待 G1 静止并确认关节反馈")
                if owner and not instruction:
                    target = np.asarray(state.get("held_target"),float)
                    if target.shape!=(17,) or not np.isfinite(target).all() or np.max(np.abs(q[12:]-target))>.06:
                        raise ValueError("实测与保持目标不一致，请等待稳定")
                    q[12:] = target
                return q
            before = joints()
            pictures = []
            scene = capture(on_image=pictures.append if config is not None else None)
            after = joints()
            if task:
                scene["lidar_mm"] = lidar_ranges
                if task.get("trace"):
                    task["trace"].event("observation",image=pictures[-1] if pictures else None,
                        q_rad=after,tick=body.get("tick"),imu_rpy_rad=body.get("rpy"),dq29_rad_s=body.get("dq"),
                        held_target=held_snapshot,lidar_mm=lidar_ranges,rgb_id=scene.get("rgb_id"),depth_id=scene.get("depth_id"))
            if task and (not pictures or not scene.get("rgb_available") or np.max(np.abs(before-after))>.02
                         or (scene.get("rgb_id") is not None and scene["rgb_id"]==task.get("last_rgb"))):
                return {"_retry":task}
            if np.max(np.abs(before-after)) > .02:
                raise ValueError("采样时姿势发生变化，请静止后重试")
            try:
                transport = None
                if config is not None:
                    import ai_settings
                    if ai_settings.load_config()!=config:
                        raise ValueError("模型配置已变更，请重新开启 AI")
                    if not pictures or not scene["rgb_available"]:
                        raise ValueError("本次未取得有效彩色图，未请求模型。请检查相机后重试。")
                    image = pictures[-1]
                    phone = self.phone.latest()
                    if not task and phone and preview_frame and preview_frame.get("depth_f32le_m"):
                        # Legacy grasp preview normally sends RGB only. Reuse its
                        # last sample, without another RPC or changing scene data.
                        from agent.rgbd import observe_rgbd, with_phone
                        try:
                            pairs = []
                            meta = observe_rgbd(lambda:preview_frame, on_image=pairs.append, attempts=1)
                            if pairs:
                                image = with_phone(pairs[-1],self.phone.latest(),meta)
                        except (ValueError, TypeError, KeyError):
                            pass
                    if task:
                        from agent.rgbd import with_phone
                        image = with_phone(image, phone, scene)
                        scene["third_view"] = image is not pictures[-1]
                        if task.get("trace"):
                            task["trace"].event("model_views", third_view=scene["third_view"])
                    transport = ai_settings.get_transport(image=image, expected=config)
                    if transport is None:
                        raise ValueError("模型尚未配置")
                if instruction:
                    if cancel():
                        raise ValueError("请求已取消")
                    created = time.monotonic()
                    held = held_snapshot
                    if owner and not held:
                        raise ValueError("缺少保持姿态")
                    task["last_rgb"]=scene.get("rgb_id")
                    if task.get("coord"):
                        from agent.spatial import locate
                        from agent.rgbd import ORIGIN, OPTICAL
                        scene["revo2"]=task["snapshot"]
                        if task["snapshot"]["phase"] in ("open","prepared","approach"):
                            depth,k,origin,rot=scene["_measure"]
                            if not np.allclose(origin,ORIGIN) or not np.allclose(rot,OPTICAL):
                                raise ValueError("桌面估计与相机外参不一致")
                            scene.update(locate(depth,k))
                    from agent.live_agent import decide_step
                    def report(status,text=""):
                        self.received.emit(gen,"ai_event",(task,status,text),"")
                    from shared_skills import reporting_model
                    def guarded_transport(*args):
                        if cancel():
                            raise ValueError("任务已暂停")
                        return transport(*args)
                    decide=reporting_model(guarded_transport,report,task["rounds"])
                    try:
                        decision = decide_step(instruction,scene,after,decide,held,
                                               self.hold_home if owner else None,task["history"],ignore_table=not task.get("coord"),
                                               allow_walk=task.get("walk_allowed",False),
                                               plan=task.get("plan",{}),audit=task.get("trace"),
                                               on_plan=lambda p:self.received.emit(gen,"ai_plan",(task,p),""))
                    except ValueError as exc:
                        if not str(exc).startswith(("单步","双掌已到","目标超出","关节超出","未生成有效","未测得桌面")):
                            raise
                        decision=dict(tool="replan",reason=str(exc)+"。未移动，请重新决策。")
                    if cancel():
                        raise ValueError("任务已暂停")
                    # Poll directly after inference, even when Qt has not consumed its latest state.
                    if decision["tool"]!="stop" and np.max(np.abs(joints()-after))>AI_POSE_TOLERANCE:
                        decision=dict(tool="pose_changed",reason="姿态已变化")
                    return {"_decision":decision,"_task":task,
                            "_step":(decision.get("action"),after,created,gen,owner)}
                from agent.grasp_tools import run_preview
                scene["simulation"],scene["_frames"]=run_preview(
                    scene,after,cancel,render=True,transport=transport)
            except ValueError:
                raise
            except Exception as exc:
                raise ValueError(f"本地 MuJoCo 预演失败（{type(exc).__name__}）") from exc
            return scene
        self.async_call("scene", observe)
        self.buttons()
        return True

    def async_call(self, kind, fn):
        gen = self.generation
        self.pending.add(kind)

        def work():
            try:
                val = fn()
                err = ""
            except Exception as e:
                val = None
                err = (
                    ERRORS.get(str(e), str(e)[:950])
                    if isinstance(e, ValueError)
                    else "连接失败，请检查 Orin 服务和 SSH 隧道"
                )
            try:
                self.received.emit(gen, kind, val, err)
            except RuntimeError:
                pass

        threading.Thread(target=work, daemon=True).start()

    def poll(self):
        if not self.active or "credential" in self.pending:
            return
        now = time.monotonic()
        if self.process and self.process.poll() is not None and not self.running:
            self.disconnect_lab()
            self.info.setText("SSH 未建立。请检查主机名、SSH 密钥和主机指纹。")
            return
        port, token = self.port, self.token
        if self.online and now - self.last > HEARTBEAT_TIMEOUT:
            self.offline("状态超时，已清空读数")
        if self.lastframe and now - self.lastframe > 1.5:
            self.clear_frame()
        if "state" not in self.pending and now - self.laststatus > (0.2 if self.online else 0.85):
            self.laststatus = now
            self.async_call("state", lambda: post(port, token, "state", timeout=0.55))
        self.tiles.fetch(now)
        # Keep the recording independent of the selected tab and arm motion.
        # Reuse the scene/recording RGB for the regular preview when possible.
        task = self.live_task
        recording = task and task.get("video")
        if recording and not recording.worker.is_alive():
            self.video_badge.setText("录像失败")
            self.live_task["video"] = None
            recording = None
        if (recording and self.online and "video_rgb" not in self.pending
                and not self.scene_sampling.is_set() and now-task["video_poll"] >= .24):
            task["video_poll"] = now
            self.async_call("video_rgb", lambda: (task, post(port,token,"frame",{"view":"rgb"},timeout=.8)))
        if self.multi_view:
            # Skydive uses one RGB-D read, or the live task's own samples.
            if (self.online and self.st.get("camera") and not self.running and not recording
                    and not self.scene_sampling.is_set() and "multiview" not in self.pending
                    and now-self.last_multiview >= .45):
                self.last_multiview = now
                self.async_call("multiview", lambda: post(port,token,"frame",{},timeout=1.2))
            return
        if (
            self.online
            and (not recording or self.view.currentIndex()!=0)
            and (not self.running or self.at_hold)
            and self.st.get("lidar" if self.view.currentIndex() == 2 else "camera")
            and (self.view.currentIndex()==2 or not self.scene_sampling.is_set())
            and "frame" not in self.pending
            and now - self.lastframe > 0.32
        ):
            mode = self.view.currentIndex()
            path = "lidar" if mode == 2 else "frame"
            params = {} if mode == 2 else {"view": "depth" if mode else "rgb"}
            inspect = mode == 0 and self.inspect_rgb.isChecked() and not self.running
            spatial = mode == 1 and self.inspect_rgb.isChecked() and not self.running
            if inspect and self.st.get("camera", {}).get("rectification") in ("native", "opencv_brown"):
                params = {}
            def read_frame():
                frame = post(port, token, path, params, timeout=1.4)
                if inspect:
                    try:
                        from agent.live_vision import inspect_frame
                        frame["_analysis"] = inspect_frame(frame)
                    except Exception:
                        frame["_analysis"] = (None, "暂时无法识别，请检查相机画面")
                if spatial:
                    try:
                        from agent.spatial import locate, describe
                        depth = np.frombuffer(base64.b64decode(frame["depth_f32le_m"]), "<f4").reshape(frame["shape"])
                        result = locate(depth, frame.get("depth_K"))
                        frame["_xyz"] = describe(result)
                        frame["_marks"] = {key: obj["pixel"] for key, obj in result["targets"].items()}
                    except ValueError as exc:
                        frame["_xyz"] = "定位暂停 · " + str(exc)
                    except Exception:
                        frame["_xyz"] = "深度定位不可用，请检查数据及依赖"
                return mode, frame
            self.async_call("frame", read_frame)

    def offline(self, why):
        self.finish_task("AI 已暂停")
        if self.ai_step is not None:
            self.zero_arm()
        if self.recorder.active:self.capture_idle()
        if self.running:
            self.cancel.set()
        if self.online:self.walk_permission.setChecked(False)
        self.online = False
        self.sdk_live.end()
        self.previewed = None
        self.info.setText(why)
        self.speed_info.clear()
        self.permission.setText("状态不可用")
        self.st = {}
        self.clear_frame()
        self.paint_data()
        self.buttons()

    def paint_data(self):
        b = self.st.get("body")
        for i in range(29):
            for j, k in enumerate(("q", "dq")):
                x = b[k][i] if b else None
                self.joints.item(i, j + 1).setText(
                    "—" if x is None else f"{x:.3f}" if j else f"{math.degrees(x):.2f}"
                )
        self.imu.setText(
            "IMU   " + " / ".join(f"{math.degrees(x):.1f}°" for x in b["rpy"]) if b else "IMU   —"
        )
        for j, k in enumerate(() if self.sdk_live.frames else ("left", "right")):
            h = self.st.get("hands", {}).get(k)
            for i in range(6):
                self.hands.item(i, j + 1).setText(f"{math.degrees(h['q'][i]):.1f}" if h else "—")
        self.sdk_live.paint()
        self.update_twin()

    def update_twin(self):
        if self.twin.simulator is not None:
            return self.twin.simulator.draw()
        b = self.st.get("body")
        measured = bool(b and len(b.get("q",()))==29)
        base_q=list(b["q"]) if measured else list(self.twin.idle)
        source="真机回读" if measured else "已保存的实测静止姿势" if self.twin.has_measurement else "离线参考 · 尚未采集真机起姿"
        self.twin_hint.setText(source + ("   ·   预演" if self.twin_mode.currentIndex() else "")+"     /     拖动旋转，滚轮缩放")
        if self.owner and self.at_hold and self.st.get("held_target"):
            base_q[12:29] = self.st["held_target"]
        side_idx = self.device.currentIndex()
        off = 22 if side_idx == 1 else 15
        for i, (lbl, sp) in enumerate(zip(self.arm_targets, self.arm_spins)):
            if b:
                cur = math.degrees(base_q[off + i])
                lbl.setText(f"{cur:.1f}° → {cur + sp.value():.1f}°")
            else:
                lbl.setText(f"增量 {sp.value():+.1f}°")
        pose = list(base_q) if self.twin_mode.currentIndex() == 1 or not b else list(b["q"])
        if self.twin_mode.currentIndex() == 1 and side_idx < 3:
            action = self.action()
            targets = (15, 22) if side_idx == 2 else (15,) if side_idx == 0 else (22,)
            for base_i in targets:
                for i, d in enumerate(action["delta"]["left" if base_i==15 else "right"]):
                    pose[base_i + i] += d
        rpy = b.get("rpy") if b else None
        actual=list(b["q"]) if measured else list(self.twin.idle)
        target=None
        if self.twin_mode.currentIndex()==1 and side_idx<3:
            if self.running and not self.at_hold and not self.releasing and self.approved_plan and self.approved_plan.get("kind")=="arm":
                pose[12:29]=self.approved_plan["target"]
            if not np.allclose(pose,actual):
                target=pose
                self.twin_hint.setText(source+"   ·   蓝色虚影为目标姿态")
        self.twin.set_hands({k:v[0] for k,v in self.sdk_live.frames.items()})
        self.twin.render_pose(actual,rpy=rpy,target=target)

    def consume(self, gen, kind, val, err):
        if gen != self.generation:
            return
        self.pending.discard(kind)
        if kind in self.runs:
            status='未完成' if err or (isinstance(val,dict) and (val.get('_pose_retry') or val.get('paused'))) else '已停止' if self.cancel.is_set() else '已下发' if kind=='adjust' else '已完成'
            self.runs.pop(kind).finish(status,str(err or ''))
        if kind=="video_rgb":
            if err or not val or val[0] is not self.live_task:
                return
            kind, val = "scene_frame", val[1]
        if kind in ("multiview","scene_frame") and self.multi_view and self.online and not err:
            self.camera_sample.emit(val)
        if kind=="multiview":
            return
        if kind=="tile":
            if not err and self.online:
                self.tiles.ingest(val)
            return
        if not err and self.online and kind in ("frame","scene_frame"):
            self.tiles.ingest(val if kind=="scene_frame" else val[1])
        if kind=="scene_frame" and self.live_task and self.live_task.get("video"):
            self.live_task["video"].update(val)
        if kind=="walk":
            if self.walk_audit:
                self.walk_audit.event("execution",status="error" if err else "walk_settled",error=err)
                self.walk_audit=None
            self.running=False
            if err:
                self.finish_task("短步暂停 · "+err)
                self.activity.emit("短步未完成",err,"error")
                self.result.setText(err)
            elif not self.cancel.is_set():
                self.activity.emit("短步结束","已发停步，等待 0.9 秒并复核 FSM 501","ok")
                self.result.setText("短步结束，已复核 FSM 501")
                if val is not None and self.live_task is val:
                    val["phase"]="read"
                    QTimer.singleShot(0,self.next_observation)
            self.buttons()
            return
        if kind=="ai_plan":
            task,progress=val
            if self.live_task is task:
                task["plan"]=progress
                task["trace"].event("plan",**progress)
                self.plan_changed.emit(progress)
            return
        if kind=="ai_event":
            task,status,text=val
            if self.live_task is task:
                self.activity.emit(status,text,"plan")
            return
        if kind in ("run","adjust") and val and "_pose_retry" in val:
            if kind=="run":
                self.running=False
                self.hold_home=None
            elif self.owner and not self.cancel.is_set() and not self.releasing:
                self.at_hold=True
            self.buttons()
            self.retry_pose(*val["_pose_retry"])
            return
        if kind=="task_key":
            if err:
                self.finish_task("未取得控制凭据，请检查 Orin 授权。")
            elif self.live_task is val[0]:
                self.step_token=val[1]
                self.next_observation()
            return
        if kind == "scene":
            self.buttons()
            if val and "_retry" in val:
                task=val["_retry"]
                if self.live_task is task:
                    task["phase"]="read"
                    task["trace"].event("execution",status="retry_observation",sent=False)
                    self.activity.emit("等待新画面和稳定姿态","未取得有效新帧或姿态不稳 · 未下发","warn")
                    self.result.setText("等待新画面和稳定的关节反馈，未发送动作")
                    QTimer.singleShot(500,lambda: self.next_observation() if self.live_task is task else None)
                return
            if val and "_decision" in val:
                self.accept_decision(val["_task"],val["_decision"],val["_step"])
                return
            if self.live_task and err:
                self.finish_task(err)
                return
            if not self.online or (self.running and not self.at_hold) or self.cancel.is_set():
                self.scene_ready.emit(None, "状态已变化，请重新识别")
            else:
                self.scene_ready.emit(val, err)
            return
        if kind == "credential":
            self.active = False
            self.buttons()
            if err:
                self.info.setText(err)
                return
            self.open_bridge(self.host.text().strip(), val)
            return
        if kind == "state":
            if err:
                if self.running and err != ERRORS["AUTH"] and time.monotonic()-self.last < HEARTBEAT_TIMEOUT:
                    self.info.setText("状态更新延迟，正在重试")
                    return
                self.offline(err)
                if not self.running and (time.monotonic() - self.began > 7 or err == ERRORS["AUTH"]):
                    self.disconnect_lab()
                    self.info.setText(err)
                return
            try:
                if self.st.get("latched") and not val.get("latched") and not self.running and "stop" not in self.pending:
                    self.cancel = threading.Event()
                    self.previewed = self.approved_plan = None
                self.st = val
                b = val["body"]
                self.paint_data()
                self.info.setText(
                    f"在线   ·   tick {b['tick']}   ·   PR {b['mode_pr']}"
                    if b
                    else "桥已连接，等待有效本体数据"
                )
                for run in self.runs.values():
                    if run.obj['kind']=='手臂' and b:
                        run.sample([math.degrees(a) for a in b['q'][12:]])
                note = self.feedback.sample(val)
                if note:
                    self.info.setText(self.info.text() + "\n" + note)
                flags = [s for k, s in [("arm_enabled", "双臂"), ("hand_enabled", "灵巧手"), ("grasp_enabled","抓放"), ("loco_enabled","短步")] if val.get(k)]
                reason = val.get("last_error")
                sample = val.get("speed_peak")
                details = speed_text(sample)
                if reason == "BODY_SPEED" and not sample:
                    details = "旧记录未保存超速轴和峰值"
                track = val.get("tracking_peak")
                if reason == "TRACKING" and not track:
                    details = "旧记录未保存触发轴和当时指令"
                if track:
                    idx = track["axis"]
                    stage = {"takeover":"接管", "settle":"到位检查", "holding":"保持", "return":"回位", "handoff":"交还控制"}.get(track["phase"],"运动")
                    if reason == "TRACKING":
                        details = ""
                    details = (f"{stage} · {idx:02} {NAMES[idx]} · 最大偏差 {math.degrees(track['error']):.2f}°"
                               f" · 权重 {track['weight']:.0%}\n当时指令 {math.degrees(track['command']):.2f}°"
                               f" · 实测 {math.degrees(track['actual']):.2f}° · tick {track['tick']}") + (
                                   "\n" + details if details else "")
                limits = (f"规划 {val['arm_plan_speed']:g}  ·  实测保护 {val['body_speed_limit']:g} rad/s"
                          if "arm_plan_speed" in val else "")
                if val.get("fsm_speed_limit") is not None:
                    limits = (f"规划 {val['arm_plan_speed']:g} · 腿部 {val['leg_speed_limit']:g} rad/s"
                              f" · 上身接管 {val['body_speed_limit']:g} / 未接管 {val['fsm_speed_limit']:g} rad/s")
                elif val.get("walk_leg_speed_limit") is not None:
                    limits += f" · 行走腿部 {val['walk_leg_speed_limit']:g} rad/s"
                hb = val.get("heartbeat")
                if hb and (val["latched"] or val.get("busy")):
                    limits += f"\n心跳 {hb['count']} 次 · 最大间隔 {hb['peak_ms']} / {hb['limit_ms']} ms"
                    if hb.get("fault_ms") is not None:
                        limits += f" · 锁停时 {hb['fault_ms']} ms"
                temperatures = (b or {}).get("temperature_c") or []
                alarm = val.get("temperature_fault") or (b or {}).get("thermal_alarm")
                if alarm:
                    axis = alarm["axis"]
                    channel = {"casing_c":"外壳","winding_c":"绕组"}.get(alarm["channel"],"最高")
                    limits += (f"\n温度触发 · {axis:02} {NAMES[axis]} {channel} {alarm['value']:g}°C"
                               f" · 阈值 {alarm['limit']}°C · {alarm['frames']} 帧 · tick {alarm['tick']}")
                elif reason == "TEMPERATURE":
                    limits += "\n旧故障未记录触发轴和温度"
                if len(temperatures)==29:
                    axis = max(range(12,29),key=temperatures.__getitem__)
                    limits += f"\n当前上身最高 · {axis:02} {NAMES[axis]} {temperatures[axis]:g}°C"
                trigger = val.get("fault_sample") or {}
                if reason == "WALK_FSM" and "fsm_id" in trigger:
                    stage = "起步前" if trigger["phase"]=="before_start" else "停步后"
                    fid = trigger["fsm_id"] if trigger["fsm_id"] is not None else "未返回"
                    limits += (f"\n{stage} · FSM {fid} · 返回码 {trigger['code']} · "
                               f"第 {trigger['attempt']} 次 · {trigger['elapsed_ms']} ms")
                if reason in ("TILT","TORSO_TILT") and "value" in trigger:
                    limits += f"\n倾角触发 · {trigger['value']:.3f} rad · 阈值 {trigger['limit']:.2f} rad"
                elif reason == "BODY_FAULT" and "axis" in trigger:
                    limits += f"\n电机故障 · {trigger['axis']:02} 轴 · 故障码 {trigger['value']}"
                elif reason == "TRACKING" and "actual" in trigger:
                    limits += (f"\n跟踪触发 · {trigger['axis']:02} 轴 · 指令 {math.degrees(trigger['command']):.2f}°"
                               f" · 实测 {math.degrees(trigger['actual']):.2f}°")
                self.speed_info.setText(limits + ("\n" + details if details else ""))
                self.speed_info.setStyleSheet("color:#b33b24;" if alarm or reason == "TRACKING" or (sample and sample.get("axes")) else "")
                returning = val.get("return_status")
                status = ""
                if returning and returning["phase"] in ("freeze","fault_handoff"):
                    phase = "目标冻结" if returning["phase"]=="freeze" else "缓慢交还控制权"
                    status = (f"已锁停 · {ERRORS.get(reason,reason)} · {phase} "
                              f"{returning['progress']:.0%} · 权重 {returning['weight']:.0%}")
                elif returning and not val["latched"]:
                    phase = "缓慢回位" if returning["phase"] == "return" else "交还控制权"
                    status = f"{phase}  ·  {returning['progress']:.0%}"
                    if self.running:
                        self.result.setText(status + "  ·  请保持连接，回程路径需畅通。")
                self.permission.setText(
                    status if status else
                    "等待回位确认…" if self.releasing and not val["latched"] else
                    "持续保持中 · 可微调或释放" if val.get("holding") and not val["latched"] else
                    ("已锁停  ·  " + ERRORS.get(reason, reason or "停止请求") + "  ·  可手动解除")
                    if val["latched"]
                    else "服务端允许：" + " / ".join(flags) if flags else (
                        "整机只读 · 灵巧手通过 ROS 2 连接" if self.sdk_live.frames else "整机只读 · 仅可预演"
                    )
                )
                if not self.online and not self.running:
                    self.result.setText("选择关节和增量后，先预演检查目标。")
                self.permission.setStyleSheet("color:#996400;" if val.get("camera_stale") and not val["latched"] else "")
                if val.get("camera_stale"):
                    channels = "、".join("彩色" if x=="rgb" else "深度" for x in val["camera_stale"])
                    self.permission.setText(self.permission.text()+"  ·  "+channels+"画面过期")
                self.online = True
                self.observe_idle(val)
                self.last = time.monotonic()
                from arm_hand import sample
                sample(self,b)
                if self.live_task:
                    if val["latched"] or not b or not self.model_policy:
                        why = ERRORS.get(reason,reason) if val["latched"] else "本体反馈不可用" if not b else "AI 已关闭"
                        self.finish_task("任务暂停 · "+(why or "控制已锁停"))
                    elif self.live_task["phase"]=="walk_ready" and not val.get("busy"):
                        self.start_walk(self.live_task.pop("walk_direction"),self.live_task)
                    elif self.live_task["phase"]=="arrived" and self.stable_hold():
                        task=self.live_task
                        task["phase"]="read"
                        if task.get("coord"):
                            task["coord"].phase="approach"
                            QTimer.singleShot(1600,lambda: self.next_observation() if self.live_task is task else None)
                        else:
                            QTimer.singleShot(0,self.next_observation)
                if not b or val["latched"]:
                    self.previewed = None
                if (not val.get("lidar" if self.view.currentIndex() == 2 else "camera")
                        or ("rgb","depth","lidar")[self.view.currentIndex()] in val.get("camera_stale",())):
                    self.clear_frame()
            except Exception:
                self.offline("返回数据与 RUA G1 协议不匹配")
        elif kind in ("frame","scene_frame"):
            if kind=="scene_frame":
                mode = self.view.currentIndex()
                if mode==2 or not val.get("depth_f32le_m" if mode else "rgb_jpeg"):
                    return
                val = (mode,val)
            elif self.scene_sampling.is_set() and self.view.currentIndex()!=2:
                return
            if (not self.online or err or not self.st.get("lidar" if self.view.currentIndex() == 2 else "camera")
                    or ("rgb","depth","lidar")[self.view.currentIndex()] in self.st.get("camera_stale",())):
                self.clear_frame()
            elif val[0] == self.view.currentIndex():
                try:
                    if val[0] == 2:
                        self.photo.receive(val[1])
                        self.lastframe = time.monotonic()
                        return
                    else:
                        img = decode_frame(val[1], val[0])
                        if kind=="scene_frame" and self.inspect_rgb.isChecked():
                            self.sight.setText("正在采集彩色和深度画面…")
                        if kind=="frame" and val[0] == 1 and self.inspect_rgb.isChecked():
                            self.sight.setText("执行中暂停定位" if self.running else val[1].get("_xyz", "等待深度定位"))
                            if not self.running and val[1].get("_marks"):
                                from PyQt5.QtGui import QPainter, QPen
                                pen = QPainter(img)
                                try:
                                    for key, (x, y) in val[1]["_marks"].items():
                                        pen.setPen(QPen(QColor("#ffffff"), 2))
                                        pen.drawEllipse(x-8, y-8, 16, 16)
                                        pen.drawText(x+12, y, "CAN" if key == "can" else "RIM")
                                finally:
                                    pen.end()
                        if kind=="frame" and val[0] == 0 and self.inspect_rgb.isChecked():
                            rgb, summary = val[1].get("_analysis", (None, "等待识别"))
                            self.sight.setText(summary if not self.running else "执行中暂停识别")
                            if rgb is not None and not self.running:
                                img = QImage(rgb.data, rgb.shape[1], rgb.shape[0],
                                             rgb.strides[0], QImage.Format_RGB888).copy()
                    self.photo.setPixmap(
                        QPixmap.fromImage(img).scaled(
                            self.photo.size(), Qt.KeepAspectRatio, Qt.SmoothTransformation
                        )
                    )
                    self.caminfo.setText(
                        f"帧 {val[1]['raw']}    ·    {img.width()} × {img.height()}    ·    {val[1].get('clock','—')}"
                    )
                    self.lastframe = time.monotonic()
                except Exception:
                    self.clear_frame()
        elif kind == "preview":
            self.previewed = None
            if err:
                self.result.setText(err)
            elif val[0] == self.action() and self.online:
                p = val[1]["plan"]
                # Previews do not create execution records.
                diffs = [
                    f'{i+12 if p["kind"]=="arm" else i+1} 轴  {math.degrees(a):.2f}° → {math.degrees(b):.2f}°'
                    for i, (a, b) in enumerate(zip(p["start"], p["target"]))
                    if abs(a - b) > 1e-7
                ]
                self.result.setText(
                    "预演目标（未下发）\n"
                    + "\n".join(diffs or ["无变化"])
                    + ("" if p["limits_verified"] else "\n未核验 URDF 限位，仅可预演")
                )
                if p["limits_verified"] and diffs:
                    self.approved_plan = p
                    self.previewed = val[0]
        elif kind == "owner":
            if self.running:
                self.owner = val
        elif kind == "arrived":
            if self.running and self.owner == val and not self.releasing and not self.cancel.is_set():
                self.at_hold = True
                if self.arm_audit:
                    self.arm_audit.event("execution",status="holding",
                        q_rad=(self.st.get("body") or {}).get("q"),held_target=self.st.get("held_target"))
                self.activity.emit("原地保持中 · Hold 100%",
                                   "已到位保持 · 指令权重 100%","ok")
                if self.live_task and self.live_task["phase"]=="moving":
                    self.live_task["phase"]="arrived"
                self.zero_arm()
                self.result.setText("保持中。可继续微调，或点击「缓慢回位并释放」。")
        elif kind == "adjust":
            if val and val.get("paused") and self.owner:
                self.at_hold=True
            if err and self.running and not self.releasing:
                self.stop()
                self.activity.emit("微调未确认","微调未确认，已请求停止。\n"+err,"error")
                self.result.setText("微调未确认，已请求停止。" + err)
        elif kind == "release":
            if err and self.running:
                self.stop()
                self.activity.emit("释放未确认","释放未确认，已请求停止。\n"+err,"error")
                self.result.setText("释放未确认，已请求停止。请检查现场。")
        elif kind == "run":
            if self.arm_audit:
                self.arm_audit.event("execution",status="error" if err else
                    "released" if val and val.get("arm_returned") else "ended",error=err,
                    fault_sample=self.st.get("fault_sample"))
                self.arm_audit=None
            task=self.live_task
            after_release = (task and task["phase"]=="walk_release" and not err
                             and val and val.get("arm_returned") and not self.cancel.is_set())
            if not after_release:
                self.finish_task(err or "本轮动作结束")
            self.hold_home = None
            self.owner = None
            self.at_hold = self.releasing = False
            self.running = False
            self.previewed = None
            if after_release:
                task["phase"]="walk_ready"
                self.buttons()
                return
            self.result.setText(
                "异常或停止，请核实硬件状态。" + err if err else "回位指令已完成，控制权已交还。请核对实测姿态。" if val and val.get("arm_returned") else "单步发送完毕，请核对实测反馈。"
            )
            if err:
                self.activity.emit("动作中断", "动作中断\n"+err,"error")
            elif val and val.get("arm_returned"):
                self.activity.emit("已回位并释放","已回位并释放 · 请核对实测姿态","ok")
            elif val:
                self.activity.emit("执行结束","控制任务已结束","idle")
        elif kind == "stop":
            self.activity.emit("急停未确认" if err else "已请求急停", "急停未确认 · "+err if err else "急停请求已送达","error")
            self.result.setText(
                "停止未确认，请立即检查物理急停。" if err else "停止请求已送达。请核实实际停机状态。"
            )
        elif kind == "reset":
            self.unlock_note.hide()
            self.previewed = None
            if err:
                self.step_token = ""
                if err == ERRORS["NOT_ARMED_OR_BUSY"]:
                    err = "请检查控制令牌、设备忙碌状态及是否仍锁停"
                self.unlock_note.setText("解锁失败 · " + err)
                self.unlock_note.show()
                self.result.setText(self.unlock_note.text())
            else:
                if "stop" not in self.pending:
                    self.cancel = threading.Event()
                self.approved_plan = None
                self.activity.emit("等待任务","收到解锁回执 · 未恢复旧任务","idle")
                self.result.setText("已收到解锁回执，等待状态刷新。未执行动作，请重新预演。")
                self.laststatus = 0
        self.buttons()
        task = self.live_task
        if kind=="preview" and task and task["phase"]=="preview":
            if not err and task["step"] is self.ai_step and self.pose_changed(self.ai_step):
                self.retry_pose(task,self.ai_step)
                return
            if err or task["step"] is not self.ai_step or not self.execute.isEnabled():
                self.finish_task(err or "单步未通过复核")
                return
            self.execute_action()
            if self.live_task is task and task["phase"]=="preview":
                self.finish_task("未授权或姿态发生变化，已暂停。")

    def zero_arm(self):
        set_arm_draft(self, [0.] * 7)

    def quick_arm(self, deg):
        if self.device.currentIndex() >= 3:
            self.device.setCurrentIndex(0)
        set_arm_draft(self, [deg] + [0.] * 6)
        self.preview_action()

    def quick_hand(self, pct):
        if self.device.currentIndex() < 3:
            self.device.setCurrentIndex(3)
        self.opening.setValue(pct)
        self.preview_action()

    def preview_action(self):
        if not self.preview.isEnabled():
            return
        if self.device.currentIndex()<3:
            self.twin_mode.setCurrentIndex(1)
            self.update_twin()
        action = self.action()
        port, token = self.port, self.token
        self.previewed = None
        self.result.setText("正在校验…")
        params = dict(action=action, dry_run=True)
        key = ""
        if self.owner:
            params["job"] = self.owner
            key = self.step_token
        self.async_call(
            "preview", lambda: (action, post(port, token, "step", params, key))
        )
        self.buttons()

    def execute_action(self):
        if not self.execute.isEnabled():
            return
        action = self.action()
        task = self.live_task
        if task and (task["phase"]!="preview" or task.get("step") is not self.ai_step or not action.get("hold")):
            return
        key = self.step_token
        if not key:
            host = self.host.text().strip()
            if host:
                try:
                    key = bridge_token(host, "RUA_STEP_TOKEN")
                except ValueError:
                    key = ""
        if task and not key:
            self.finish_task("控制凭据不可用，任务未下发。请检查 Orin 授权。")
            return
        if not key:
            key, ok = QInputDialog.getText(
                self,
                "确认真实动作",
                self.device.currentText()
                + "   ·   将实际驱动机器人\n"
                + self.result.text()
                + "\n确认已吊装、周围无人且硬件急停可用。\n输入单步令牌 RUA_STEP_TOKEN（本会话将记住）：",
                QLineEdit.Password,
            )
            if not ok or not key:
                return
        elif action["kind"]=="arm" and not self.running and not task:
            fsm_id=self.probe_fsm_id()
            if fsm_id is not None and fsm_id!=501:
                ans=QMessageBox.question(
                    self,
                    "底层模式提醒",
                    f"当前底层 FSM {fsm_id}（非 501 常规运控），原地站立不会迈步救平衡。\n确认已挂好吊绳并继续下发手臂动作？",
                    QMessageBox.Yes|QMessageBox.No,
                    QMessageBox.No,
                )
                if ans!=QMessageBox.Yes:
                    return
        label = "持续保持" if action.get("hold") else "单步回位" if action["kind"] == "arm" else "灵巧手"
        if action["kind"] == "arm" and self.st.get("smooth_return"):
            label += "（正常释放会回到首次接管姿态，请确认回程无遮挡）"
        if self.live_task is not task or (task and task["step"] is not self.ai_step):
            return
        if task and task.get("coord"):
            if task.get("confirming"):
                return
            task["confirming"]=True
            try:
                task["coord"].confirm(task,task["step"],"仅移动单侧手臂，手指不动。\n"+self.result.text())
            except ValueError as exc:
                if self.live_task is task:
                    self.finish_task(str(exc))
                return
            finally:
                task["confirming"]=False
        if not task and QMessageBox.question(self, "确认真实动作", self.device.currentText() + " · " + label + "\n"
                + self.result.text().split("\n", 1)[-1] + "\n确认周围无人、吊装和急停就绪后执行？",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
            return
        self.step_token = key.strip()
        if not self.execute.isEnabled() or self.previewed != action or not self.step_current():
            return
        if task:
            if self.live_task is not task or task["step"] is not self.ai_step:
                return
            task["phase"]="moving"
            self.activity.emit(f"第 {task['rounds']} 轮 · 下发中","下发中 · 最终核对起点和目标","send")
        owner = self.owner
        gen = self.generation
        if self.ai_step is not None:
            self.zero_arm()
        self.running = True
        self.at_hold = False
        self.previewed = None
        self.update_twin()
        self.buttons()
        self.result.setText("正在微调…" if owner else "正在执行，等待回执…")
        port, token = self.port, self.token
        cancel = self.cancel
        expected = self.approved_plan
        trace = task.get("trace") if task else None
        if trace or not owner:
            self.arm_audit=trace
        if not owner and action.get("hold"):
            self.hold_home = expected["start"][3:]

        def run(channel):
            def call(path, **kw):
                return post(port, token, path, kw, self.step_token, BEAT_PERIOD if path == "beat" else 1.2, channel)

            extra = dict(job=owner) if owner else {}
            p = call("step", action=action, dry_run=True, **extra)
            if not p.get("ticket"):
                self.step_token = ""
                raise ValueError("请检查单步授权令牌")
            fresh = p["plan"]
            if bool(fresh.get("hold")) != bool(action.get("hold")) or not fresh["limits_verified"]:
                raise ValueError("保持模式或限位校验已变化")
            if any(
                abs(a - b) > 0.005 for k in ("start", "target") for a, b in zip(fresh[k], expected[k])
            ):
                if task:
                    return {"_pose_retry":(task,task["step"])}
                raise ValueError("姿态已变化，请重新预演")
            if cancel.is_set() or (task and self.live_task is not task):
                if owner and not cancel.is_set():
                    return {"paused":True}
                raise ValueError("已取消")
            job = None
            try:
                job = call("step", action=action, dry_run=False, ticket=p["ticket"], **extra)
                if trace:
                    trace.link_trace(job,lambda req:post(port,token,"trace",req,timeout=5))
                    trace.event("execution",status="sent",action=action,
                                start_rad=fresh["start"],target_rad=fresh["target"])
                if task:
                    self.received.emit(gen,"ai_event",(task,f"第 {task['rounds']} 轮 · 正在移动","已下发 · 等待到位回执"),"")
                if owner:
                    return job
                if action.get("hold"):
                    self.received.emit(gen,"owner",job["job"],"")
                revision = 0
                # This worker owns the control socket, independently of Qt and model inference.
                def send_beat():
                    if time.monotonic() - self.last > HEARTBEAT_TIMEOUT:
                        raise ValueError("上位机状态更新超时")
                    try:
                        return call("beat", job=job["job"])
                    except (OSError, http.client.HTTPException):
                        channel.close()
                        raise

                for s in beats(cancel, send_beat):
                    if s.get("latched") or s.get("error"):
                        raise ValueError(s.get("error") or "已锁停")
                    if s.get("holding_revision",0) > revision:
                        revision = s["holding_revision"]
                        self.received.emit(gen,"arrived",job["job"],"")
                    if not s["busy"]:
                        s["arm_returned"] = action["kind"] == "arm" and self.st.get("smooth_return")
                        return s
                raise ValueError("已请求停止")
            except BaseException:
                stale = time.monotonic()-self.last > HEARTBEAT_TIMEOUT
                if job and (stale or not cancel.is_set()):
                    post(port,token,"disconnect",dict(job=job["job"],cause="CLIENT_STATE_TIMEOUT" if stale else "CLIENT_BEAT_ERROR"),self.step_token)
                else:
                    post(port,token,"stop",dict(cause="CLIENT_CANCELLED" if cancel.is_set() else "CLIENT_BEAT_ERROR"))
                raise

        self.runs["adjust" if owner else "run"]=Run.step(expected,action,bool(owner))
        self.runs["adjust" if owner else "run"].link(task)
        self.async_call("adjust" if owner else "run", lambda: control_worker(port,run))

    def release_hold(self, *, for_walk=False):
        if self.sdk_live.busy:
            self.sdk_live.halt()
            self.result.setText("已请求停止手指，请确认静止及手中无物后再回位")
            return
        if not for_walk:
            self.finish_task("AI 已暂停")
        if not self.owner or not self.release_btn.isEnabled():
            return
        self.releasing = True
        self.activity.emit("正在回位并释放" if self.st.get("smooth_return") else "正在释放","已请求释放保持","send")
        self.at_hold = False
        self.previewed = None
        self.buttons()
        self.result.setText("正在请求缓慢回位，请保持连接…")
        port, token, key, owner = self.port, self.token, self.step_token, self.owner
        self.async_call("release", lambda: post(port, token, "release", {"job":owner}, key))

    def unlock_lab(self):
        if not self.unlockbtn.isEnabled():
            return
        generation = self.generation
        host = self.host.text().strip()
        key = self.step_token
        if host:
            try:
                key = bridge_token(host, "RUA_STEP_TOKEN")
            except ValueError as exc:
                self.step_token = ""
                self.unlock_note.setText("获取控制令牌失败 · "+str(exc))
                self.unlock_note.show()
                key = ""
        if not key:
            key, ok = QInputDialog.getText(
                self,
                "解除锁定",
                "输入单步令牌 RUA_STEP_TOKEN 以解除锁停（本会话将记住）：",
                QLineEdit.Password,
            )
            if not ok or not key:
                return
        elif action["kind"]=="arm" and not self.running and not task:
            fsm_id=self.probe_fsm_id()
            if fsm_id is not None and fsm_id!=501:
                ans=QMessageBox.question(
                    self,
                    "底层模式提醒",
                    f"当前底层 FSM {fsm_id}（非 501 常规运控），原地站立不会迈步救平衡。\n确认已挂好吊绳并继续下发手臂动作？",
                    QMessageBox.Yes|QMessageBox.No,
                    QMessageBox.No,
                )
                if ans!=QMessageBox.Yes:
                    return
        self.step_token = key.strip()
        port, token = self.port, self.token
        self.result.setText("正在解除锁定…")
        if not self.unlockbtn.isEnabled() or generation != self.generation:
            self.result.setText("状态已改变，未请求解锁。")
            return
        self.unlock_note.setText("正在请求解除锁停…")
        self.unlock_note.show()
        self.async_call("reset", lambda: post(port, token, "reset", {}, key.strip()))
        self.buttons()

    def stop(self):
        if self.sdk_live.proc.state():self.sdk_live.halt()
        if not self.active:
            self.finish_task("AI 已暂停")
            return
        self.cancel.set()
        self.at_hold = False
        self.previewed = None
        port, token = self.port, self.token
        self.async_call("stop", lambda: post(port, token, "stop"))
        # Dispatch the stop before task cleanup can touch the audit disk.
        self.finish_task("AI 已暂停")
        self.buttons()
