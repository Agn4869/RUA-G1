import json
from pathlib import Path
from PyQt5.QtCore import QProcess,Qt
from PyQt5.QtWidgets import QDialog,QVBoxLayout,QLabel,QPushButton,QMessageBox,QHBoxLayout

import time
from PyQt5.QtCore import QTimer

def available(panel):
    if (panel.running or panel.owner or panel.live_task or panel.releasing or
        panel.pending - {'state','frame','multiview','video_rgb','lidar','tile'} or
        panel.st.get('latched') or panel.st.get('busy')):
        return False
    if not panel.active and not panel.online:
        return not panel.cancel.is_set() and not panel.st
    return (panel.active and panel.online and not panel.cancel.is_set()
            and panel.host.text().strip()=='G1' and time.monotonic()-panel.last<1.2
            and bool(panel.st.get('body'))
            and all(panel.st.get(k) is False for k in
                    ('arm_enabled','hand_enabled','loco_enabled','grasp_enabled','busy','latched')))

class Right(QDialog):
    def __init__(self,panel,side='right'):
        if side not in ('left','right'):raise ValueError('hand')
        self.side=side
        self.label='左手' if side=='left' else '右手'
        addr=126 if side=='left' else 127
        super().__init__(panel)
        self.panel=panel
        self.setWindowTitle(f'RUA G1  ·  {self.label}单独调试')
        self.setMinimumWidth(560)
        layout=QVBoxLayout(self)
        layout.setContentsMargins(22,20,22,20)
        layout.setSpacing(14)
        layout.addWidget(QLabel(f'<b>Revo 2 触觉版　 /　{self.label}实机</b>　　G1 · 自动识别 · ID {addr}'))
        layout.addWidget(QLabel('ROS 2 手部测试，请保持 G1 只读连接。位置为归一化值 0–1000。'))
        from joint_controls import table
        self.grid=table(['关节','位置','速度','电流反馈','状态'],['拇指','拇指辅助','食指','中指','无名指','小指'])
        self.grid.setMinimumHeight(212)
        layout.addWidget(self.grid)
        self.note=QLabel()
        self.note.setWordWrap(True)
        self.note.setTextFormat(Qt.PlainText)
        layout.addWidget(self.note)
        layout.addWidget(QLabel('单次测试仅弯曲所选食指 80 / 1000，再回到起点。停止后不会自动回位。'))
        row=QHBoxLayout()
        layout.addLayout(row)
        self.read,self.go,self.stop=[QPushButton(t) for t in ('重新读取','食指小幅往返一次','停止食指')]
        for b,cb in zip((self.read,self.go,self.stop),(self.start,self.confirm,self.halt)):
            b.setAutoDefault(False)
            b.clicked.connect(cb)
            row.addWidget(b)
        self.stop.setStyleSheet('QPushButton:enabled{background:#af3024;color:white;}')
        self.proc=QProcess(self)
        self.proc.readyReadStandardOutput.connect(self.output)
        self.proc.finished.connect(self.end)
        self.proc.errorOccurred.connect(self.failed)
        self.local_record=None
        self.connected_at_open=panel.active
        self.guard=QTimer(self)
        self.guard.timeout.connect(self.check_link)
        self.guard.start(100)
        self.start()

    def finish_live(self,status):
        self.moving=False
        self.result=True
        self.stop.setEnabled(False)
        self.read.setEnabled(True)
        self.note.setText(status+' · 请核对现场姿态')

    def update_live(self):
        live=self.panel.sdk_live
        data=live.frames.get(self.side)
        if data:
            for j,col in enumerate(data):
                for i,v in enumerate(col):
                    self.grid.item(i,j+1).setText(str(v) if j!=3 else {0:'静止',1:'运动',2:'堵转'}.get(v,'异常'))
        if self.moving or self.result:return
        ready=bool(data and live.side_ready(self.side) and not live.busy and not live.comm_error and not live.is_locked(self.side)
                   and time.monotonic()-live.last<1.0 and all(v==0 for v in data[3]) and data[0][2]<=150)
        self.go.setEnabled(ready)
        self.note.setText(self.label+'已核验 · 实时读取' if ready else '等待有效反馈，食指需静止且接近张开。')

    def check_link(self):
        if not available(self.panel) or self.panel.active!=self.connected_at_open:
            if self.moving and self.stop.isEnabled(): self.halt()
            self.go.setEnabled(False)
            self.note.setText('连接或权限已变化，请关闭此窗口并检查整机状态。')

        elif self.connected_at_open:self.update_live()

    def start(self):
        self.moving=self.result=self.received=False
        self.go.setEnabled(False)
        self.stop.setEnabled(False)
        self.read.setEnabled(False)
        self.note.setText(f'正在通过 SSH 读取{self.label}状态…')
        if self.connected_at_open:
            self.read.setEnabled(True)
            self.update_live()
            return
        source=Path(__file__).with_name('revo_right_device.py').read_text(encoding='utf-8-sig')
        source=Path(__file__).with_name('revo_pair.py').read_text(encoding='utf-8-sig')+chr(10)+source
        source='SIDE='+repr(self.side)+chr(10)+source
        self.proc.start('ssh',['-T','-o','BatchMode=yes','-o','ConnectTimeout=5','-o','ServerAliveInterval=2','-o','ServerAliveCountMax=2','G1',
            """cd ~/g1_revo2_official_brainco/20260720_152819/source && python3 -Bu -c 'import sys,json;exec(json.loads(sys.stdin.readline()))'"""])
        self.proc.write((json.dumps(source)+chr(10)).encode())

    def output(self):
        while self.proc.canReadLine():
            line=bytes(self.proc.readLine())
            if not line.startswith(b'RUA '): continue
            r=json.loads(line[4:])
            if 'data' in r:
                self.received=True
                if self.local_record:self.local_record.sample(r["data"][0])
                for j,col in enumerate(r['data']):
                    for i,v in enumerate(col):
                        self.grid.item(i,j+1).setText(str(v) if j!=3 else {0:'静止',1:'运动',2:'堵转'}.get(v,'异常'))
                if 'ready' in r:
                    self.go.setEnabled(r['ready'])
                    self.note.setText(f'{self.label}已核验 · 静态快照，30 秒后需重新读取。' if r['ready'] else '姿态不符合测试条件，仅显示快照。')
            if r.get('done'):
                self.result=True
                if self.local_record:self.local_record.finish('已完成');self.local_record=None
                self.note.setText('已完成一次往返，回读确认食指已回到起点附近。')
            if 'error' in r:
                self.result=True
                self.note.setText(r['error']+'。请现场确认手指已停止。')

    def confirm(self):
        ans=QMessageBox.question(self,'现场确认',f'{self.label}已固定，食指活动范围内无人、无物，且没有其他控制程序运行？'+chr(10)+f'确认后{self.label}食指将弯曲约 8% 行程并返回。',QMessageBox.Yes|QMessageBox.No,QMessageBox.No)
        if ans!=QMessageBox.Yes or not self.go.isEnabled() or not available(self.panel) or self.panel.active!=self.connected_at_open: return
        self.go.setEnabled(False)
        self.stop.setEnabled(True)
        self.moving=True
        self.note.setText(self.label+'食指往返中…')
        if self.connected_at_open:
            live=self.panel.sdk_live
            data=live.frames.get(self.side)
            if live.busy or live.comm_error or live.is_locked(self.side) or not data or time.monotonic()-live.last>1.0:
                self.finish_live('反馈不可用')
                return
            self.read.setEnabled(False)
            live.dispatch(dict(side=self.side,axis=2,value=data[0][2]+80,base=data[0],cycle=True),self)
            return
        from execution_log import Run
        self.local_record=Run.hand(dict(axis=2,value=int(self.grid.item(2,1).text())+80,side=self.side,cycle=True))
        self.proc.write(b'INDEX_ONCE\n')

    def halt(self):
        if self.connected_at_open:
            self.panel.sdk_live.halt()
            return
        self.proc.write(b'STOP\n')
        self.note.setText('已请求停止，请现场核对。')
        self.stop.setEnabled(False)

    def failed(self,*args):
        if self.proc.state()==QProcess.NotRunning: self.end()

    def end(self,*args):
        self.output()
        if self.local_record:self.local_record.finish('停止或中断');self.local_record=None
        if not self.result:
            self.note.setText('通信中断，请立即现场确认停止。' if self.moving else
                '快照已过期，请重新读取。' if self.received and self.go.isEnabled() else
                self.note.text() if self.received else '读取失败，请检查 G1 网络和 SDK。')
        self.moving=False
        self.go.setEnabled(False)
        self.stop.setEnabled(False)
        self.read.setEnabled(True)

    def reject(self):
        if self.moving:
            self.halt()
            return
        if self.connected_at_open:
            self.guard.stop()
            return super().reject()
        self.proc.closeWriteChannel()
        if not self.proc.waitForFinished(500): self.proc.kill(); self.proc.waitForFinished(500)
        super().reject()

def show_right(panel,side='right'):
    if not panel.active or not available(panel):
        QMessageBox.warning(panel,'食指往返测试','请用 SSH 主机 G1 连接只读服务，等待本体数据更新。锁停、控制服务启用或任务占用时不能测试。')
        return
    dlg=Right(panel,side)
    dlg.exec_()
    dlg.deleteLater()
