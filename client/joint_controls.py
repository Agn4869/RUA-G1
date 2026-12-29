"""Joint names, tables and draft widgets shared by simulation and live control."""
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (
    QAbstractItemView, QComboBox, QDoubleSpinBox, QGridLayout, QHBoxLayout,
    QHeaderView, QLabel, QPushButton, QSlider, QSpinBox, QTableWidget,
    QTableWidgetItem, QWidget,
)
from g1_visual import button, card


ARM = ["肩俯仰", "肩横滚", "肩偏航", "肘", "腕横滚", "腕俯仰", "腕偏航"]
LEG = ["髋俯仰", "髋横滚", "髋偏航", "膝", "踝俯仰", "踝横滚"]
NAMES = (
    [side + n for side in ("左", "右") for n in LEG]
    + ["腰偏航", "腰横滚", "腰俯仰"]
    + [side + n for side in ("左", "右") for n in ARM]
)


def table(head, rows):
    t = QTableWidget(len(rows), len(head))
    t.setHorizontalHeaderLabels(head)
    t.horizontalHeaderItem(0).setTextAlignment(Qt.AlignLeft | Qt.AlignVCenter)
    t.verticalHeader().hide()
    t.verticalHeader().setDefaultSectionSize(26)
    t.setEditTriggers(QAbstractItemView.NoEditTriggers)
    t.setSelectionMode(QAbstractItemView.NoSelection)
    t.setShowGrid(False)
    t.setAlternatingRowColors(True)
    t.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
    for r, name in enumerate(rows):
        for c in range(len(head)):
            item = QTableWidgetItem(name if not c else "—")
            item.setTextAlignment(Qt.AlignCenter if c else Qt.AlignLeft | Qt.AlignVCenter)
            t.setItem(r, c, item)
    return t


def set_arm_draft(self, degrees):
    if len(degrees) != 7:
        raise ValueError("需要 7 个关节增量")
    for slider, spin, value in zip(self.arm_sliders, self.arm_spins, degrees):
        old_slider = slider.blockSignals(True)
        old_spin = spin.blockSignals(True)
        try:
            spin.setValue(float(value))
            slider.setValue(round(spin.value()*10))
        finally:
            slider.blockSignals(old_slider)
            spin.blockSignals(old_spin)
    self.changed()

def build_joint_tables(self,left,body,*,simulated=False):
    hand = card(left, "手部模型   /   各轴预演开度" if simulated else "Revo2   /   主动轴反馈")
    self.hands = table(
        ["关节","左手 %","右手 %"] if simulated else ["关节", "左手 °", "右手 °"], ["拇指掌骨", "拇指近端", "食指", "中指", "无名指", "小指"]
    )
    self.hands.verticalHeader().setMinimumSectionSize(22)
    self.hands.horizontalHeader().setFixedHeight(32)
    self.hands.setFixedHeight(180)
    self.hands.verticalHeader().setDefaultSectionSize(24)
    hand.addWidget(self.hands)
    if not simulated:
        self.hand_feed=QLabel('等待连接')
        self.hand_feed.setStyleSheet('font-size:12px;color:#496581')
        label=hand.takeAt(0).widget()
        heading=QHBoxLayout()
        heading.addWidget(label,1)
        heading.addWidget(self.hand_feed)
        hand.insertLayout(0,heading)
        from revo_right import show_right
        self.index_tests=QWidget()
        tests=QHBoxLayout(self.index_tests)
        tests.setContentsMargins(0,0,0,0)
        for side,label in [('left','左手'),('right','右手')]:
            test=QPushButton(label+'食指往返测试')
            test.clicked.connect(lambda _,key=side:show_right(self,key))
            tests.addWidget(test)
        hand.addWidget(self.index_tests)
    mid = card(body, "本体   /   29 轴", 29)
    self.joints = table(
        ["关节", "角度 °", "速度 rad/s"], [f"{i:02}  {name}" for i, name in enumerate(NAMES)]
    )
    self.joints.verticalHeader().setMinimumSectionSize(22)
    self.joints.verticalHeader().setDefaultSectionSize(29)
    self.joints.horizontalHeader().setSectionResizeMode(0, QHeaderView.ResizeToContents)
    mid.addWidget(self.joints, 1)
    self.imu = QLabel("IMU   —")
    mid.addWidget(self.imu)
    return hand,mid


def build_joint_controls(self,right,*,simulated=False):
    control = card(right, "单步联调", 1)
    heading=QHBoxLayout()
    heading.addWidget(control.takeAt(0).widget(),1)
    self.mode_help=QPushButton("模式说明")
    self.mode_help.setCheckable(True)
    self.mode_help.setCursor(Qt.PointingHandCursor)
    heading.addWidget(self.mode_help)
    control.addLayout(heading)
    self.mode_note=QLabel()
    self.mode_note.setWordWrap(True)
    self.mode_note.setStyleSheet("color:#155393;background:#eef6ff;border-radius:8px;padding:7px")
    self.mode_note.setTextFormat(Qt.PlainText)
    control.addWidget(self.mode_note)
    self.guide=QLabel()
    self.guide.setWordWrap(True)
    self.guide.setTextFormat(Qt.PlainText)
    self.guide.setObjectName("muted")
    self.guide.setText(
        ("仿真手指仅供外观预演，桌面碰撞仍按固定手计算。"
         if simulated else "实色为当前姿态，蓝色为目标。仅在确认实机动作后才会下发。")+
        "\n按本机历史记录，FSM 0 为零力矩，1 为阻尼，501 为常规运控，802 为走跑。以本机固件与实际回读为准。"+
        "\nPR 不是 FSM。未回读时模式未知，不能据此判断已站稳或已进入调试。"+
        "\n预演和清零都不执行动作。单步回位会在到位后返回，持续保持可继续微调，释放时结束保持。")
    self.guide.hide()
    self.mode_help.toggled.connect(self.guide.setVisible)
    control.addWidget(self.guide)
    self.device = QComboBox()
    self.device.addItems(["左臂", "右臂", "双臂 · 同轴同增量", "左手", "右手"])
    control.addWidget(self.device)
    modes = QHBoxLayout()
    self.arm_mode = QComboBox()
    self.arm_mode.addItems(["单步回位", "持续保持"])
    self.arm_mode.setAccessibleName("手臂动作模式")
    self.release_btn = button("缓慢回位并释放", self.release_hold, "blue")
    modes.addWidget(self.arm_mode, 1)
    modes.addWidget(self.release_btn)
    control.addLayout(modes)
    self.arm_panel = QWidget()
    arm_grid = QGridLayout(self.arm_panel)
    arm_grid.setContentsMargins(0, 0, 0, 0)
    arm_grid.setSpacing(5)
    self.arm_sliders = []
    self.arm_spins = []
    self.arm_targets = []
    for idx, name in enumerate(ARM):
        lbl = QLabel(name)
        sl = QSlider(Qt.Horizontal)
        sl.setMinimumWidth(78)
        sl.setRange(-286, 286)
        sl.setSingleStep(5)
        sp = QDoubleSpinBox()
        sp.setDecimals(1)
        sp.setRange(-28.6, 28.6)
        sp.setSingleStep(1.0)
        sp.setSuffix(" °")
        sp.setFixedWidth(84)
        tgt = QLabel("—")
        tgt.setFixedWidth(110)
        tgt.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        init_deg = 0.0
        sl.setValue(int(round(init_deg * 10)))
        sp.setValue(init_deg)

        def bind_arm(s=sl, b=sp):
            def on_slide(v):
                b.blockSignals(True)
                b.setValue(v / 10.0)
                b.blockSignals(False)
                self.changed()

            def on_spin(v):
                s.blockSignals(True)
                s.setValue(int(round(v * 10)))
                s.blockSignals(False)
                self.changed()

            s.valueChanged.connect(on_slide)
            b.valueChanged.connect(on_spin)

        bind_arm()
        self.arm_sliders.append(sl)
        self.arm_spins.append(sp)
        self.arm_targets.append(tgt)
        arm_grid.addWidget(lbl, idx, 0)
        arm_grid.addWidget(sl, idx, 1)
        arm_grid.addWidget(sp, idx, 2)
        arm_grid.addWidget(tgt, idx, 3)
    control.addWidget(self.arm_panel)

    if not simulated:
        self.hand_panel = QWidget()
        hand_row = QHBoxLayout(self.hand_panel)
        hand_row.setContentsMargins(0, 0, 0, 0)
        hand_row.setSpacing(6)
        self.hand_slider = QSlider(Qt.Horizontal)
        self.hand_slider.setRange(0, 100)
        self.hand_slider.setValue(100)
        self.opening = QSpinBox()
        self.opening.setRange(0, 100)
        self.opening.setSuffix(" % 开度")
        self.opening.setValue(100)
        self.opening.setFixedWidth(96)
        self.hand_slider.valueChanged.connect(self._hand_slide)
        self.opening.valueChanged.connect(self._hand_spin)
        hand_row.addWidget(self.hand_slider, 1)
        hand_row.addWidget(self.opening)
        control.addWidget(self.hand_panel)
        from revo_live import Live
        self.sdk_live=Live(self)
        control.addWidget(self.sdk_live)
    self.tip = QLabel("")
    self.tip.setWordWrap(True)
    control.addWidget(self.tip)
    quick = QGridLayout()
    quick.setSpacing(6)
    self.quick_btns = [
        button("肩俯仰 +1°", lambda: self.quick_arm(1.0)),
        button("肩俯仰 -1°", lambda: self.quick_arm(-1.0)),
        button("手全张 100%", lambda: self.quick_hand(100)),
        button("手轻合 20%", lambda: self.quick_hand(20)),
    ]
    for idx, qb in enumerate(self.quick_btns):
        quick.addWidget(qb, idx // 2, idx % 2)
    self.zero_btn = button("全部清零", self.zero_arm)
    quick.addWidget(self.zero_btn, 2, 0, 1, 2)
    control.addLayout(quick)
    self.preview = button("预演单步", self.preview_action, "blue")
    self.execute = button("确认实机单步…", self.execute_action, "orange")
    confirm_row=QHBoxLayout()
    confirm_row.addWidget(self.preview)
    confirm_row.addWidget(self.execute)
    control.addLayout(confirm_row)
    self.result = QLabel("Orin 服务启动后，直接点「连接真机」。默认通过 G1 自动获取读取令牌。")
    self.result.setTextFormat(Qt.PlainText)
    self.result.setWordWrap(True)
    self.result.setAlignment(Qt.AlignTop)
    control.addWidget(self.result, 1)
    if simulated:
        for button_ in self.quick_btns[2:]:button_.hide()
        self.execute.setText("执行仿真单步")
        self.execute.setObjectName("blue")
        self.result.setText("仅操作当前 MuJoCo 场景，不连接真机。")
    self.device.currentIndexChanged.connect(self.changed)
    self.arm_mode.currentIndexChanged.connect(self.changed)
    return control
