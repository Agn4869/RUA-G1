"""Explicitly enabled, offline-only views inside the existing workbench."""

import json
from datetime import datetime
from pathlib import Path

from PyQt5.QtWidgets import (
    QDialog,
    QFileDialog,
    QLabel,
    QMessageBox,
    QPlainTextEdit,
    QPushButton,
    QVBoxLayout,
)

from client.desk.execution_panel import ExecutionPanel
from client.desk.skill_catalog import decode_combo
from client.desk.task_manager import TaskManager
from navigation.diagnostics import TOPICS


def plan(data, registry):
    manager = TaskManager("office-preview", registry)
    steps = decode_combo(data, registry)
    manager.revise(
        [
            {
                "task_id": "combo",
                "action_id": str(i),
                "robot_id": "office-preview",
                "depends_on": [str(i - 1)] if i > 1 else [],
                "skill_id": tool,
                "args": {"target": target} if target else {},
            }
            for i, (tool, target) in enumerate(steps, 1)
        ]
    )
    return manager


def summary(data):
    report = json.loads(data)
    if (
        not isinstance(report, dict)
        or report.get("mode") != "offline"
        or report.get("source") not in ("field", "public", "simulation", "mock")
        or not isinstance(report.get("topics"), dict)
    ):
        raise ValueError("请选择 P0 离线诊断 JSON")
    lines = [
        "离线回放 · 数据标记 " + report["source"] + " · 不连接设备",
        f"按到达顺序配对的最大 RGB-D 时间差 (ms)  {report.get('max_arrival_pair_skew_ms')}",
    ]
    for name in TOPICS:
        row = report["topics"].get(name)
        if not isinstance(row, dict) or row.get("error"):
            lines.append(f"{name}  {row.get('error') if isinstance(row, dict) else 'missing'}")
            continue
        lines.append(f"\n{name}   {row.get('type')}   {row.get('frame_id')}")
        for key, unit in (
            ("hz", "Hz"),
            ("max_gap_ms", "最大帧间隔 ms"),
            ("valid_depth_ratio", "有效深度占比"),
            ("valid_xyz_ratio", "有效点占比"),
            ("counts", "计数"),
            ("dropped_frames", "丢帧数"),
        ):
            value = row.get(key)
            lines.append(f"  {unit}  {value if value is not None else '未测'}")
    return "\n".join(lines)


def attach(shell):
    from PyQt5.QtWidgets import QHBoxLayout

    bar = QHBoxLayout()
    shell.logs.axis.parentWidget().layout().insertLayout(2, bar)

    def review(combo):
        try:
            filename, _ = QFileDialog.getOpenFileName(shell, "只读检查", "", "JSON (*.json)")
            if not filename:
                return
            with Path(filename).open("rb") as f:
                data = f.read(65537)
            if len(data) > 65536:
                raise ValueError("文件过大")
            d = QDialog(shell)
            from PyQt5.QtCore import Qt

            d.setAttribute(Qt.WA_DeleteOnClose)
            d.setWindowTitle("P0 离线检查")
            d.resize(760, 520)
            layout = QVBoxLayout(d)
            if combo:
                target, registry, _ = shell.sim.skillsPane.snapshot()
                if target != "office" or not registry or not shell.sim.local:
                    raise ValueError("请先连接本机仿真以读取当前技能列表")
                manager = plan(data, registry)
                layout.addWidget(QLabel("仅校验依赖，不执行动作。ready 仅表示前置依赖已满足。"))
                panel = ExecutionPanel(d)
                layout.addWidget(panel)
                panel.closeRequested.connect(d.close)
                for e in manager.events(1, datetime.now().strftime("%H:%M:%S")):
                    panel.push(e)
            else:
                view = QPlainTextEdit()
                view.setReadOnly(True)
                view.setPlainText(summary(data))
                layout.addWidget(view)
            d.show()
        except Exception as exc:  # noqa: BLE001 - keep optional file preview failures inside Qt slot
            if "d" in locals():
                d.deleteLater()
            QMessageBox.warning(shell, "无法检查", str(exc))

    for label, combo in (("离线诊断", False), ("组合预演", True)):
        button = QPushButton(label)
        button.clicked.connect(lambda checked=False, c=combo: review(c))
        bar.addWidget(button)
