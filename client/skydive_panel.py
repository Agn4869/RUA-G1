"""Skydive operation page: 4-view monitor (phone, head RGB, head depth, robot pose)
with Cartesian end-effector nudges and dexterous hand controls for both real G1 and simulation.
"""

import time
import numpy as np
from PyQt5.QtCore import Qt, QTimer, pyqtSignal
from PyQt5.QtGui import QPixmap
from PyQt5.QtWidgets import (
    QWidget,
    QLabel,
    QFrame,
    QVBoxLayout,
    QHBoxLayout,
    QGridLayout,
    QSlider,
    QSpinBox,
    QButtonGroup,
    QSizePolicy,
    QCheckBox,
)

from desktop_theme import LAB, decorate
from g1_visual import card, button
from g1_twin import TwinView
from joint_controls import set_arm_draft
from lab_panel import decode_frame


class _FeedTile(QLabel):
    """Dark rounded viewport tile with a crisp top-left title badge."""

    clicked = pyqtSignal()

    def __init__(self, title, placeholder):
        super().__init__(placeholder)
        self.setObjectName("image")
        self.setAlignment(Qt.AlignCenter)
        self.setMinimumSize(210, 145)
        self.setSizePolicy(QSizePolicy.Ignored, QSizePolicy.Ignored)
        self.setCursor(Qt.PointingHandCursor)
        self._pix = None
        self.badge = QLabel(title, self)
        self.badge.setStyleSheet(
            "background:rgba(8,22,38,215);color:white;border:none;"
            "border-radius:6px;padding:3px 9px;font-size:12px;font-weight:600;"
        )
        self.badge.adjustSize()
        self.badge.move(10, 10)
        self.badge.raise_()

    def set_frame(self, pix):
        self._pix = pix
        if pix is None or pix.isNull():
            self.setPixmap(QPixmap())
            return
        self.setPixmap(
            pix.scaled(
                max(1, self.width() - 4),
                max(1, self.height() - 4),
                Qt.KeepAspectRatio,
                Qt.SmoothTransformation,
            )
        )
        self.badge.raise_()

    def resizeEvent(self, event):
        super().resizeEvent(event)
        if self._pix is not None and not self._pix.isNull():
            self.set_frame(self._pix)
        self.badge.raise_()

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            self.clicked.emit()
        super().mousePressEvent(event)


class SkydivePanel(QWidget):
    """Unified Skydive teleoperation & 4-view monitoring page."""

    def __init__(self, shell):
        super().__init__()
        self.shell = shell
        self.real = shell.real
        self.agent = shell.agent
        self.live = False
        self._frame_times = {}
        self._ik_model = None

        self.setObjectName("lab")
        self.setAttribute(Qt.WA_StyledBackground)
        self.setStyleSheet(LAB)

        self.real.camera_sample.connect(self._on_frame_fetched)

        outer = QHBoxLayout(self)
        outer.setContentsMargins(16, 14, 16, 14)
        outer.setSpacing(12)

        # Left column: 4-view 2x2 monitoring grid
        left = QVBoxLayout()
        outer.addLayout(left, 60)
        views_col = card(left, "Skydive 四路监控画面", 1)
        head_row = QHBoxLayout()
        head_row.addWidget(views_col.takeAt(0).widget(), 1)

        self.mode_badge = QLabel("纯仿真")
        self.mode_badge.setStyleSheet(
            "background:#e5f0ff;color:#0066d5;border-radius:10px;padding:4px 10px;font-size:12px;font-weight:600;"
        )
        head_row.addWidget(self.mode_badge)

        pose_group = QFrame()
        pose_group.setObjectName("segments")
        pose_seg = QHBoxLayout(pose_group)
        pose_seg.setContentsMargins(3, 3, 3, 3)
        pose_seg.setSpacing(1)
        self.pose_btns = QButtonGroup(self)
        for idx, lbl in enumerate(("全身", "左臂", "右臂")):
            b = button(lbl, lambda _, i=idx: self.twin.preset(i), "segment")
            b.setCheckable(True)
            b.setChecked(idx == 0)
            self.pose_btns.addButton(b, idx)
            pose_seg.addWidget(b)
        head_row.addWidget(pose_group)
        views_col.addLayout(head_row)

        grid = QGridLayout()
        grid.setSpacing(10)
        views_col.addLayout(grid, 1)

        self.phone_tile = _FeedTile("手机视角", "点击连接手机视角")
        self.phone_tile.clicked.connect(self._open_phone)
        self.rgb_tile = _FeedTile("头部视角 · 彩色", "等待头部彩色画面")
        self.depth_tile = _FeedTile("头部深度 · 0–4 m", "等待头部深度画面")

        self.twin = TwinView()
        self.twin.setMinimumSize(210, 145)
        pose_badge = QLabel("机器人姿态", self.twin)
        pose_badge.setStyleSheet(
            "background:rgba(8,22,38,215);color:white;border:none;"
            "border-radius:6px;padding:3px 9px;font-size:12px;font-weight:600;"
        )
        pose_badge.adjustSize()
        pose_badge.move(10, 10)
        pose_badge.raise_()
        self._pose_badge = pose_badge

        grid.addWidget(self.phone_tile, 0, 0)
        grid.addWidget(self.rgb_tile, 0, 1)
        grid.addWidget(self.depth_tile, 1, 0)
        grid.addWidget(self.twin, 1, 1)
        grid.setRowStretch(0, 1)
        grid.setRowStretch(1, 1)
        grid.setColumnStretch(0, 1)
        grid.setColumnStretch(1, 1)

        self.view_hint = QLabel("左键旋转 / 右键平移 / 滚轮缩放姿态视图 · 点击手机视角可配对或放大")
        self.view_hint.setObjectName("muted")
        views_col.addWidget(self.view_hint)

        # Right column: Arm End-Effector + Hand + Status
        right = QVBoxLayout()
        right.setSpacing(12)
        outer.addLayout(right, 40)

        # Card 1: Arm End-Effector Cartesian Controls
        arm_col = card(right, "手臂末端操作")
        arm_col.setSpacing(10)

        self.palm_info = QLabel("左掌 —    |    右掌 —")
        self.palm_info.setObjectName("muted")
        self.palm_info.setWordWrap(True)
        arm_col.addWidget(self.palm_info)

        opt_row = QHBoxLayout()
        opt_row.setSpacing(8)
        arm_col.addLayout(opt_row)

        side_frame = QFrame()
        side_frame.setObjectName("segments")
        side_lay = QHBoxLayout(side_frame)
        side_lay.setContentsMargins(3, 3, 3, 3)
        side_lay.setSpacing(1)
        self.arm_side_group = QButtonGroup(self)
        self.arm_side = 0
        for idx, name in enumerate(("左臂", "右臂", "双臂")):
            b = button(name, lambda _, i=idx: self._set_arm_side(i), "segment")
            b.setCheckable(True)
            b.setChecked(idx == 0)
            self.arm_side_group.addButton(b, idx)
            side_lay.addWidget(b)
        opt_row.addWidget(side_frame)

        step_frame = QFrame()
        step_frame.setObjectName("segments")
        step_lay = QHBoxLayout(step_frame)
        step_lay.setContentsMargins(3, 3, 3, 3)
        step_lay.setSpacing(1)
        self.step_group = QButtonGroup(self)
        self.step_m = 0.02
        for idx, (label, meters) in enumerate((("1 cm", 0.01), ("2 cm", 0.02), ("5 cm", 0.05))):
            b = button(label, lambda _, m=meters: setattr(self, "step_m", m), "segment")
            b.setCheckable(True)
            b.setChecked(idx == 1)
            self.step_group.addButton(b, idx)
            step_lay.addWidget(b)
        opt_row.addWidget(step_frame)
        opt_row.addStretch()

        # 6-DOF Directional Pad: X (前进/后退), Y (左移/右移), Z (上移/下移)
        pad = QGridLayout()
        pad.setSpacing(8)
        arm_col.addLayout(pad)

        self.move_btns = []
        moves = [
            ("▲ 前进 (+X)", (0.0, 0.0, 0.0, 1, 0, 0), 0, 1),
            ("↑ 上移 (+Z)", (0.0, 0.0, 0.0, 0, 0, 1), 0, 2),
            ("← 左移 (+Y)", (0.0, 0.0, 0.0, 0, 1, 0), 1, 0),
            ("▼ 后退 (-X)", (0.0, 0.0, 0.0, -1, 0, 0), 1, 1),
            ("→ 右移 (-Y)", (0.0, 0.0, 0.0, 0, -1, 0), 1, 2),
            ("↓ 下移 (-Z)", (0.0, 0.0, 0.0, 0, 0, -1), 2, 2),
        ]
        for text, vec, r_idx, c_idx in moves:
            dx, dy, dz = vec[3], vec[4], vec[5]
            b = button(text, lambda _, x=dx, y=dy, z=dz: self.nudge_palm(x, y, z))
            b.setMinimumHeight(42)
            b.setStyleSheet(
                "QPushButton{background:#f5f8fd;border:1px solid #d4e2f7;border-radius:10px;"
                "color:#0066d5;font-size:14px;font-weight:600;padding:6px 10px;}"
                "QPushButton:hover{background:#e4f0ff;border-color:#a8cbff;}"
                "QPushButton:pressed{background:#cbe1ff;}"
                "QPushButton:disabled{background:#f0f0f4;color:#93939c;border-color:transparent;}"
            )
            pad.addWidget(b, r_idx, c_idx)
            self.move_btns.append(b)

        self.release_btn = button("↺ 缓慢回位并释放", self.release_hold)
        self.release_btn.setMinimumHeight(40)
        pad.addWidget(self.release_btn, 2, 0)

        self.stop_btn = decorate(button("急停", self.shell.emergency, "stop"), "stop", "white")
        self.stop_btn.setMinimumHeight(40)
        pad.addWidget(self.stop_btn, 2, 1)

        self.confirm_exec = QCheckBox("真机预演后直接弹出确认执行框")
        self.confirm_exec.setChecked(True)
        arm_col.addWidget(self.confirm_exec)

        self.exec_live_btn = button("确认下发当前预演…", self._execute_live_preview, "orange")
        self.exec_live_btn.setVisible(False)
        arm_col.addWidget(self.exec_live_btn)

        # Card 2: Hand Controls (Revo2)
        hand_col = card(right, "手部操作 · Revo2 灵巧手")
        hand_col.setSpacing(10)

        hand_top = QHBoxLayout()
        hand_col.addLayout(hand_top)
        hside_frame = QFrame()
        hside_frame.setObjectName("segments")
        hside_lay = QHBoxLayout(hside_frame)
        hside_lay.setContentsMargins(3, 3, 3, 3)
        hside_lay.setSpacing(1)
        self.hand_side_group = QButtonGroup(self)
        self.hand_side = 0
        for idx, name in enumerate(("左手", "右手")):
            b = button(name, lambda _, i=idx: self.choose_hand(i), "segment")
            b.setCheckable(True)
            b.setChecked(idx == 0)
            self.hand_side_group.addButton(b, idx)
            hside_lay.addWidget(b)
        hand_top.addWidget(hside_frame)
        hand_top.addStretch()

        self.hand_note = QLabel("真机可调 0–100% 开度")
        self.hand_note.setObjectName("muted")
        hand_top.addWidget(self.hand_note)

        preset_grid = QGridLayout()
        preset_grid.setSpacing(8)
        hand_col.addLayout(preset_grid)
        self.hand_presets = []
        for idx, (label, pct) in enumerate((("全张 100%", 100), ("半张 50%", 50), ("轻握 25%", 25), ("闭合 0%", 0))):
            b = button(label, lambda _, p=pct: self.apply_hand(p))
            b.setMinimumHeight(36)
            preset_grid.addWidget(b, idx // 2, idx % 2)
            self.hand_presets.append(b)

        slider_row = QHBoxLayout()
        slider_row.setSpacing(8)
        hand_col.addLayout(slider_row)
        self.hand_slider = QSlider(Qt.Horizontal)
        self.hand_slider.setRange(0, 100)
        self.hand_slider.setValue(100)
        self.hand_spin = QSpinBox()
        self.hand_spin.setRange(0, 100)
        self.hand_spin.setValue(100)
        self.hand_spin.setSuffix(" %")
        self.hand_spin.setFixedWidth(78)
        self.hand_slider.valueChanged.connect(lambda v: self._sync_hand(v, from_slider=True))
        self.hand_spin.valueChanged.connect(lambda v: self._sync_hand(v, from_slider=False))
        slider_row.addWidget(self.hand_slider, 1)
        slider_row.addWidget(self.hand_spin)
        self.hand_apply_btn = button("执行手部开度", lambda: self.apply_hand(self.hand_spin.value()), "blue")
        slider_row.addWidget(self.hand_apply_btn)

        # Card 3: Operation Status & Feedback
        status_col = card(right, "操作反馈与安全校验", 1)
        self.feedback = QLabel("就绪。选择目标臂与步长后，点击方向键进行末端微调。")
        self.feedback.setWordWrap(True)
        self.feedback.setTextFormat(Qt.PlainText)
        self.feedback.setAlignment(Qt.AlignTop)
        self.feedback.setStyleSheet(
            "background:#f5f5f7;color:#1d1d1f;border-radius:10px;padding:10px 12px;font-size:13px;"
        )
        status_col.addWidget(self.feedback, 1)

        self.timer = QTimer(self)
        self.timer.setInterval(120)
        self.timer.timeout.connect(self._tick)

    def _set_arm_side(self, idx):
        self.arm_side = idx

    def choose_hand(self,index):
        self.hand_side=index
        if not self.live:
            pct=self.agent.editor.openings[index]
            self.hand_spin.setValue(pct)
            self.hand_slider.setValue(pct)

    def _sync_hand(self, value, from_slider):
        target = self.hand_spin if from_slider else self.hand_slider
        old = target.blockSignals(True)
        target.setValue(value)
        target.blockSignals(old)

    def _open_phone(self):
        if self.live:
            self.real.tiles.open(3)
            return
        from PyQt5.QtWidgets import QDialog
        dialog=QDialog(self)
        dialog.setWindowTitle("第三视角 · 虚拟手机")
        dialog.resize(1100,670)
        self.large_phone=_FeedTile("纯仿真 · 虚拟手机","正在加载")
        QVBoxLayout(dialog).addWidget(self.large_phone)
        self.large_phone.set_frame(self.phone_tile._pix)
        self.large_phone.clicked.connect(dialog.close)
        dialog.exec_()
        self.large_phone=None
        dialog.deleteLater()

    def showEvent(self, event):
        super().showEvent(event)
        self.timer.start()
        self.refresh(self.shell.pages.currentIndex() == 1)
        self.choose_hand(self.hand_side)
        self._tick()

    def hideEvent(self, event):
        self.timer.stop()
        self.phone_tile.set_frame(None)
        self.real.multi_view = False
        self._clear_views()
        super().hideEvent(event)

    def refresh(self, live):
        changed=self.live!=bool(live)
        if changed:
            self._clear_views()
            self.phone_tile.set_frame(None)
        self.live = bool(live)
        if self.twin.revo!=self.real.twin.revo:self.twin.set_model(self.real.twin.revo)
        self.phone_tile.badge.setText("手机视角" if live else "虚拟手机 · 第三视角")
        self.phone_tile.badge.adjustSize()
        self.view_hint.setText("左键旋转 / 右键平移 / 滚轮缩放姿态视图 · "+("点击手机视角可配对或放大" if live else "点击虚拟手机画面放大"))
        if not live and self.isVisible() and not self.agent.renderer:self.agent.load(background=True)
        if changed and self.live:
            self.hand_spin.setValue(100)
            self.hand_slider.setValue(100)
        self.hand_apply_btn.setText("执行手部开度" if self.live else "预演手部开度")
        self.real.multi_view = self.live and self.isVisible()
        if self.live:
            self.mode_badge.setText("真机 G1")
            self.mode_badge.setStyleSheet(
                "background:#fff3e0;color:#9e5200;border-radius:10px;padding:4px 10px;font-size:12px;font-weight:600;"
            )
            self.confirm_exec.setVisible(True)
            self.exec_live_btn.setVisible(True)
            self.hand_note.setText("Revo2 · 0–100% 开度")
        else:
            self.mode_badge.setText("纯仿真")
            self.mode_badge.setStyleSheet(
                "background:#e5f0ff;color:#0066d5;border-radius:10px;padding:4px 10px;font-size:12px;font-weight:600;"
            )
            self.confirm_exec.setVisible(False)
            self.exec_live_btn.setVisible(False)
            self.hand_note.setText("Revo 2 · 仅预演开度" if self.twin.revo else "橡胶手 · 固定姿态")
        self._update_controls()

    def _update_controls(self):
        if self.live:
            r = self.real
            body_ok = bool(r.online and r.st.get("body") and len(r.st["body"].get("q", [])) >= 29)
            blocked = (
                not body_ok
                or r.st.get("latched")
                or (r.running and not r.at_hold)
                or r.live_task is not None
                or r.releasing
                or bool(r.pending.intersection({"preview", "execute", "adjust", "run", "release", "stop", "reset"}))
            )
            for b in self.move_btns:
                b.setEnabled(not blocked)
            self.release_btn.setEnabled(bool(r.online and r.owner and not r.releasing))
            self.stop_btn.setEnabled(r.halt.isEnabled())
            hand_ok = bool(not blocked and r.st.get("hand_enabled"))
            for b in (*self.hand_presets, self.hand_apply_btn):
                b.setEnabled(hand_ok)
            self.hand_slider.setEnabled(hand_ok)
            self.hand_spin.setEnabled(hand_ok)
            self.exec_live_btn.setEnabled(bool(r.execute.isEnabled() and r.previewed is not None))
        else:
            a = self.agent.agent
            sim_ok = bool(a is not None and self.agent.renderer and not self.agent.timer.isActive() and not a.collisions)
            for b in self.move_btns:
                b.setEnabled(sim_ok)
            self.release_btn.setEnabled(self.agent.activity.release.isEnabled())
            self.stop_btn.setEnabled(True)
            for b in (*self.hand_presets, self.hand_apply_btn):
                b.setEnabled(sim_ok and self.twin.revo)
            self.hand_slider.setEnabled(sim_ok and self.twin.revo)
            self.hand_spin.setEnabled(sim_ok and self.twin.revo)

    def _tick(self):
        if not self.isVisible():
            return
        self._update_controls()
        if not self.live:return self._tick_sim()
        raw = self.real.phone.latest()
        pic = QPixmap()
        if raw and pic.loadFromData(raw, "JPEG"):
            self.phone_tile.set_frame(pic)
        else:
            self.phone_tile.set_frame(None)
            self.phone_tile.setText("点击连接手机视角")

        self._tick_live()

    def _tick_live(self):
        r = self.real
        body = r.st.get("body") if r.online else None
        if body and len(body.get("q", [])) >= 29:
            q = body["q"]
            self.twin.set_hands({k:v[0] for k,v in r.sdk_live.frames.items()})
            self.twin.render_pose(q, body.get("rpy"))
            self._update_palm_coords(q)
        else:
            self._clear_views()
            self.palm_info.setText("真机未连接，等待 29 轴本体数据")

        for idx, tile in enumerate((self.rgb_tile, self.depth_tile)):
            if idx in self._frame_times and time.monotonic()-self._frame_times[idx] > 2:
                tile.set_frame(None)
                tile.setText("等待新帧")
                del self._frame_times[idx]

    def _clear_views(self):
        self._frame_times.clear()
        for tile in (self.rgb_tile,self.depth_tile):
            tile.set_frame(None)
            tile.setText("等待画面")
        self.twin.clear()
        self.twin.last_pose = None

    def _on_frame_fetched(self, frame):
        if not self.isVisible() or not self.live:
            return
        for idx,key,tile in ((0,"rgb_jpeg",self.rgb_tile),(1,"depth_f32le_m",self.depth_tile)):
            if frame.get(key):
                try:
                    tile.set_frame(QPixmap.fromImage(decode_frame(frame,idx)))
                    self._frame_times[idx] = time.monotonic()
                except (ValueError,KeyError,TypeError):
                    tile.set_frame(None)
                    tile.setText("画面解码失败")

    def _tick_sim(self):
        a = self.agent.agent
        if a is None or not self.agent.renderer:
            self.phone_tile.set_frame(None)
            self._clear_views()
            self.palm_info.setText("正在加载 MuJoCo 仿真场景…")
            return
        q29 = np.r_[a.initial_q[:15], a.d.qpos[:14]]
        self.twin.set_hands(self.agent.editor.values)
        self.twin.render_pose(q29)
        self._update_palm_coords(q29)

        from agent_panel import sensor_view, pixmap
        table=self.agent.table_view
        key=(id(a),a.seed,a.now,a.d.qpos.tobytes(),self.twin.revo,
             tuple((k,tuple(v)) for k,v in self.agent.editor.values.items()))
        if self.phone_tile._pix is None or key!=getattr(self,"phone_key",None):
            frame=pixmap(table.frame(a,table.camera,self.twin.revo,self.agent.editor.values))
            self.phone_tile.set_frame(frame)
            if getattr(self,"large_phone",None):self.large_phone.set_frame(frame)
            self.phone_key=key

        if getattr(a, "rgb", None) is not None:
            self.rgb_tile.set_frame(pixmap(sensor_view(a, False)))
        if getattr(a, "depth", None) is not None:
            self.depth_tile.set_frame(pixmap(sensor_view(a, True)))

    def _ensure_ik_model(self):
        if self._ik_model is None:
            from agent.live_agent import step_model
            self._ik_model = step_model({}, np.zeros(29))
        return self._ik_model

    def _palm_positions(self, q29):
        import mujoco as mj
        m, d, _, _, _ = self._ensure_ik_model()
        d.qpos[:] = np.asarray(q29[15:29], float)
        mj.mj_forward(m, d)
        torso = d.body("torso_link")
        o, R = torso.xpos, torso.xmat.reshape(3, 3)
        ids = [m.site("left_tcp").id, m.site("right_tcp").id]
        pts = (d.site_xpos[ids] - o) @ R
        return pts[0], pts[1]

    def _update_palm_coords(self, q29):
        try:
            lp, rp = self._palm_positions(q29)
            self.palm_info.setText(
                f"左掌 ({lp[0]*1000:+.0f}, {lp[1]*1000:+.0f}, {lp[2]*1000:+.0f}) mm    |    "
                f"右掌 ({rp[0]*1000:+.0f}, {rp[1]*1000:+.0f}, {rp[2]*1000:+.0f}) mm"
            )
        except Exception as exc:
            self.palm_info.setText(f"手掌坐标暂不可用 · {exc}")

    def nudge_palm(self, dx, dy, dz):
        from agent.live_agent import step_model, palm_step, LIVE_DELTA_LIMIT

        offset = np.array([dx, dy, dz], float) * self.step_m
        if self.live:
            r = self.real
            if not r.online or not r.st.get("body"):
                self.feedback.setText("真机未连接或缺少本体状态。")
                return
            q29 = np.asarray(r.st["body"]["q"], float)
            scene = {}
        else:
            a = self.agent.agent
            if a is None or self.agent.timer.isActive():
                self.feedback.setText("仿真尚未就绪或正在运动中。")
                return
            q29 = np.r_[a.initial_q[:15], a.d.qpos[:14]]
            scene = {}

        try:
            m, d, o, R, _ = step_model(scene, q29)
            lp, rp = (d.site_xpos[[m.site(name+"_tcp").id for name in ("left","right")]] - o) @ R
            goals = np.vstack([lp, rp])
            if self.arm_side in (0, 2):
                goals[0] = lp + offset
            if self.arm_side in (1, 2):
                goals[1] = rp + offset

            base = q29[15:29].copy() if self.live else self.agent.agent.ref.copy()
            start = q29[15:29].copy()
            delta_14, _ = palm_step(m, d, o, R, scene, start, base, goals, LIVE_DELTA_LIMIT)
            goal = base + delta_14
            if np.any(goal < m.jnt_range[:14, 0]) or np.any(goal > m.jnt_range[:14, 1]):
                raise ValueError("目标超出关节机械限位")
        except Exception as exc:
            self.feedback.setText(f"安全校验未通过：{exc}")
            return

        if not self.live:
            from sim.tool_loop import SimLoop

            p = self.agent
            loop = SimLoop(p.agent, "Skydive 末端微调", None)
            try:
                decision = loop.prepare_delta(delta_14)
            except Exception as exc:
                self.feedback.setText(f"仿真预演失败：{exc}")
                return
            p.loop = loop
            p.manual = True
            p.request_id = None
            p.auto_return = False
            p.start_manual(decision)
            max_deg = float(np.degrees(np.max(np.abs(delta_14))))
            self.feedback.setText(
                f"仿真执行中 · 步长 {self.step_m*100:.0f} cm（最大关节增量 {max_deg:.1f}°）"
            )
            return

        # Real-machine path: populate LabPanel draft & preview safely
        r = self.real
        if self.arm_side == 2 and not np.allclose(delta_14[:7], delta_14[7:], atol=1e-3):
            self.feedback.setText("双臂增量不同，请切换左臂或右臂微调。")
            return
        values = delta_14[7:] if self.arm_side == 1 else delta_14[:7]
        r.device.setCurrentIndex(self.arm_side)
        r.arm_mode.setCurrentIndex(1)
        set_arm_draft(r, np.round(np.degrees(values), 1))
        r.preview_action()
        max_deg = float(np.degrees(np.max(np.abs(values))))
        self.feedback.setText(
            f"真机预演已提交 · 目标{('左臂','右臂','双臂')[self.arm_side]} "
            f"步长 {self.step_m*100:.0f} cm（最大关节增量 {max_deg:.1f}°）。\n"
            + ("预演通过后请点击「确认下发当前预演…」。" if not self.confirm_exec.isChecked() else "正在等待预演回执…")
        )
        if self.confirm_exec.isChecked():
            QTimer.singleShot(380, self._try_confirm_live)

    def _try_confirm_live(self):
        if not self.isVisible() or not self.live:
            return
        r = self.real
        if "preview" in r.pending:
            QTimer.singleShot(180, self._try_confirm_live)
            return
        if r.execute.isEnabled() and r.previewed is not None:
            r.execute_action()
            self.feedback.setText(r.result.text())
        else:
            self.feedback.setText(r.result.text())

    def _execute_live_preview(self):
        if self.live and self.real.execute.isEnabled():
            self.real.execute_action()
            self.feedback.setText(self.real.result.text())

    def apply_hand(self, pct):
        if not self.live:
            if not self.twin.revo:return
            self.agent.editor.set_opening(self.hand_side,pct)
            self.agent.editor.sync_hand()
            self.hand_spin.setValue(pct)
            self.hand_slider.setValue(pct)
            self.feedback.setText(f"仿真预演 · {('左手','右手')[self.hand_side]}开度 {pct}% · 碰撞模型不变")
            return
        r = self.real
        if not r.online or not r.st.get("hand_enabled"):
            self.feedback.setText("真机未连接或手部控制器未授权。")
            return
        self.hand_spin.setValue(pct)
        self._sync_hand(pct, from_slider=False)
        r.device.setCurrentIndex(3 + self.hand_side)
        r.opening.setValue(pct)
        r.preview_action()
        self.feedback.setText(f"已提交{('左手','右手')[self.hand_side]} {pct}% 开度预演…")
        if self.confirm_exec.isChecked():
            QTimer.singleShot(380, self._try_confirm_live)

    def release_hold(self):
        if self.live:
            if self.real.release_btn.isEnabled():
                self.real.release_hold()
                self.feedback.setText("已请求真机缓慢回位并释放保持。")
            else:
                self.feedback.setText("当前没有可释放的真机保持任务。")
        else:
            if self.agent.activity.release.isEnabled():
                self.agent.release_hold()
                self.feedback.setText("已启动仿真缓慢回位并释放。")
            else:
                self.feedback.setText("当前没有可释放的仿真保持动作。")
