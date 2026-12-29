import json,time
from pathlib import Path
from PyQt5.QtCore import QProcess,QTimer,Qt
from PyQt5.QtWidgets import QWidget,QVBoxLayout,QHBoxLayout,QComboBox,QSlider,QSpinBox,QPushButton,QLabel,QMessageBox
from revo_right import available
from arm_hand import CoordinatedHand

class Live(QWidget):
    def __init__(self,p):
        super().__init__()
        self.p=p
        self.next_read=0
        self.quick=None
        self.last_side=None
        self.journal=None
        self.side=None
        self.frames={}
        self.ports={}
        self.epoch=0
        self.connection_epoch=0
        self.session=None
        self.x=None
        self.busy=False
        self.locks={}
        self.ros_mode=""
        self.clear_request=None
        self.remote_busy=False
        self.last_errors={}
        self.comm_error=""
        self.last_error=""
        self.last_reason=""
        self.request=None
        self.last=0
        self.previous=False
        self.closing=True
        self.setVisible(False)
        box=QVBoxLayout(self)
        box.setContentsMargins(0,0,0,0)
        box.setSpacing(5)
        self.axis=QComboBox()
        self.axis.addItems(['整手开度','拇指弯曲','拇指旋转','食指','中指','无名指','小指'])
        box.addWidget(self.axis)
        row=QHBoxLayout()
        box.addLayout(row)
        self.slider=QSlider(Qt.Horizontal)
        self.spin=QSpinBox()
        for b in (self.slider,self.spin):
            b.setRange(0,100)
            row.addWidget(b)
        self.spin.setSuffix(' %')
        self.slider.valueChanged.connect(self.spin.setValue)
        self.spin.valueChanged.connect(self.slider.setValue)
        self.spin.valueChanged.connect(self.preview)
        self.axis.currentIndexChanged.connect(self.sync)
        self.hint=QLabel()
        self.hint.setWordWrap(True)
        box.addWidget(self.hint)
        row=QHBoxLayout()
        box.addLayout(row)
        self.presets=[]
        for name,value in [('全张',100),('轻合',80),('握拳',0)]:
            b=QPushButton(name)
            b.clicked.connect(lambda _,v=value:self.preset(v))
            row.addWidget(b)
            self.presets.append(b)
        row=QHBoxLayout()
        box.addLayout(row)
        self.apply=QPushButton('确认右手动作…')
        self.stop=QPushButton('停止右手')
        self.apply.setStyleSheet('QPushButton:enabled{background:#1564bd;color:white}')
        self.stop.setStyleSheet('QPushButton:enabled{background:#b22a22;color:white}')
        self.apply.clicked.connect(self.confirm)
        self.stop.clicked.connect(self.halt)
        row.addWidget(self.apply)
        row.addWidget(self.stop)
        self.note=QLabel('等待 G1 只读连接')
        self.note.setWordWrap(True)
        self.note.setTextFormat(Qt.PlainText)
        box.addWidget(self.note)
        self.retry=QPushButton('重新识别双手')
        self.retry.clicked.connect(self.retry_now)
        box.addWidget(self.retry)
        self.proc=QProcess(self)
        self.proc.readyReadStandardOutput.connect(self.output)
        self.proc.finished.connect(self.finished)
        self.proc.errorOccurred.connect(self.failed)
        self.timer=QTimer(self)
        self.timer.timeout.connect(self.tick)
        self.timer.start(100)
        self.enable(False)

    def is_locked(self,side):
        return side in self.locks

    def lock_reason(self,side):
        return self.locks.get(side)

    def unlock_side(self,side):
        if side in self.locks:
            self.clear_request=side
            self.note.setText("正在核验故障侧状态…")
            QTimer.singleShot(4500,self.unlock_timeout)

    def unlock_timeout(self):
        if self.note.text()=="正在核验故障侧状态…":
            self.clear_request=None
            self.note.setText("核验超时，请检查实时反馈后重试")

    def side_ready(self,side):
        return bool(self.ros_mode=="control" and not self.remote_busy and self.monitor() and available(self.p) and not self.comm_error
                    and side in self.frames and not self.is_locked(side))

    def enabled_here(self):
        return (self.ros_mode=="control" and not self.remote_busy and self.monitor() and available(self.p) and not self.comm_error
                and not self.is_locked(self.side) and (self.isVisible() or self.quick is not None))

    def monitor(self):
        p=self.p
        return (p.active and p.online and p.host.text().strip()=="G1"
                and not p.st.get("hand_enabled") and time.monotonic()-p.last<1.5)

    def record_end(self,status,reason=""):
        if self.journal:
            final_reason=reason or ("completed" if status=="已完成" else self.last_reason)
            self.journal.finish(status,self.last_error if status!="已完成" else "",reason=final_reason)
            self.journal=None
        if self.quick:
            dlg=self.quick
            self.quick=None
            dlg.finish_live(status)

    def dispatch(self,cmd,dialog=None):
        from execution_log import Run
        allowed = (dialog.ready(self,cmd) if isinstance(dialog,CoordinatedHand)
                   else self.side_ready(cmd['side']))
        if self.busy or not allowed or time.monotonic()-self.last>1.5:
            self.last_error="ROS 2 未就绪、只读或反馈过期"
            self.note.setText(self.last_error)
            if dialog:dialog.finish_live("未下发")
            return
        self.last_error=""
        self.last_reason=""
        self.quick=dialog
        self.request=cmd
        self.busy=True
        self.p.device.setEnabled(False)
        self.enable(False)
        self.last_side=cmd["side"]
        self.last_errors.pop(self.last_side,None)
        self.journal=Run.hand(cmd)
        self.journal.sample_frame(self.frames[self.last_side])
        self.note.setText('执行中 · 正在检查各轴反馈')

    def enable(self,yes):
        for w in [self.axis,self.spin,self.slider,self.apply,*self.presets]:
            w.setEnabled(yes and not self.busy and self.enabled_here())
        self.stop.setEnabled(self.busy)
        locked=self.is_locked(self.side)
        missing=bool(self.frames) and len(self.frames)<2
        self.retry.setText(f'确认现场已处理，解除{self.label}锁停' if locked else '重新识别双手')
        self.retry.setVisible(not self.busy and (locked or missing or bool(self.comm_error)))

    def sync(self,*_):
        if self.x is None:return
        q=self.x[0]
        i=self.axis.currentIndex()-1
        self.spin.setValue(round((q[i] if i>=0 else 1000-sum(q)/6)/10))
        self.preview()

    def preset(self,v):
        self.axis.setCurrentIndex(0)
        self.spin.setValue(v)

    def preview(self,*_):
        i=self.axis.currentIndex()
        self.hint.setText(('目标开度 %d%% · 100%% 张开，0%% 握拳' if not i else
            '目标位置 %d%% · 0–100%% 为该轴行程')%self.spin.value())

    def confirm(self):
        if not self.x or not self.enabled_here() or self.busy:return
        epoch=self.epoch
        cmd=dict(side=self.side,axis=self.axis.currentIndex()-1,value=self.spin.value()*10,base=self.x[0])
        if cmd['axis']==-1:cmd['value']=1000-cmd['value']
        question=self.label+' · '+self.ports[self.side]+' · '+self.axis.currentText()+'　'+self.hint.text()+'\n手指将停在目标位置。请确认所选手已固定、全程净空、无其他控制程序。'
        if QMessageBox.question(self,'确认'+self.label+'实机动作',question,QMessageBox.Yes|QMessageBox.No,QMessageBox.No)!=QMessageBox.Yes:return
        if epoch!=self.epoch or not self.enabled_here() or not self.apply.isEnabled() or time.monotonic()-self.last>1.5:return
        self.dispatch(cmd)

    def halt(self,*_):
        if not self.busy or self.last_reason=="user_stop":return
        self.request=None
        self.last_reason="user_stop"
        self.last_error="已请求停止"
        if self.last_side:
            self.last_errors[self.last_side]=self.last_error
        self.note.setText('已请求停止，正在停止当前动作…')
        if self.proc.state() and not self.closing:
            self.proc.write((json.dumps({'stop_motion':True,'side':self.last_side})+chr(10)).encode())
        else:
            self.busy=False
            self.record_end('停止或中断','user_stop')
            self.enable(False)

    def end(self):
        if self.proc.state() and not self.closing:
            self.closing=True
            self.proc.write(b'STOP\n')
            self.proc.closeWriteChannel()
        if self.busy:
            self.busy=False
            self.last_error=self.last_error or "手部通信中断"
            self.last_reason=self.last_reason or "comm_error"
            self.record_end('停止或中断',self.last_reason)
        self.epoch+=1
        self.connection_epoch+=1
        self.session=None
        self.clear_request=None
        self.ros_mode=""
        self.remote_busy=False
        self.frames={}
        self.ports={}
        self.x=None
        self.request=None
        self.enable(False)
        self.paint()

    def hideEvent(self,e):
        if self.busy and not self.quick:self.halt()
        super().hideEvent(e)

    def retry_now(self):
        if self.busy:return
        if self.is_locked(self.side):
            self.unlock_side(self.side)
            return
        self.comm_error=""
        self.last_error=""
        if self.proc.state():
            self.end()
            return
        self.tick()

    def failed(self,*_):
        self.comm_error="ROS 2 连接中断，请检查 G1 的 rua-revo2 容器，正在重连"
        if self.busy:
            self.last_error=self.comm_error
            self.last_reason="comm_error"
            if self.last_side:self.last_errors[self.last_side]=self.last_error
        self.next_read=time.monotonic()+1.5
        self.note.setText('通信短暂中断，正在自动重连…')
        self.end()

    def finished(self,*_):
        self.output()
        if not self.closing:self.failed()
        self.busy=False
        self.end()

    def authorized(self,cmd=None):
        if isinstance(self.quick,CoordinatedHand):
            return self.quick.ready(self,cmd)
        return available(self.p)

    def tick(self):
        if self.busy and not self.authorized():self.halt()
        if not self.monitor():
            if self.frames or not self.closing:self.end()
            self.note.setText('等待 G1 连接')
            self.paint()
            return
        if self.proc.state():
            if not self.closing and time.monotonic()-self.last>(4.0 if self.frames else 12):
                self.failed()
            return
        if time.monotonic()<self.next_read:return
        self.note.setText('正在重连并核验左右手…' if self.comm_error else '正在识别左右手…')
        self.closing=False
        self.last=time.monotonic()
        self.enable(False)
        self.proc.start('ssh',['-T','-o','BatchMode=yes','-o','ConnectTimeout=5','-o','ServerAliveInterval=2','-o','ServerAliveCountMax=2','G1',
            "docker exec -i rua-revo2 bash -c 'source /opt/ros/humble/setup.bash && cd /bridge && exec python3 -Bu console.py'"])

    def output(self):
        while self.proc.canReadLine():
            line=bytes(self.proc.readLine())
            if not line.startswith(b'RUA '):continue
            r=json.loads(line[4:])
            if self.closing:continue
            if r.get("session") and self.session!=r["session"]:
                self.session=r["session"]
                self.connection_epoch+=1
                if self.busy and isinstance(self.quick,CoordinatedHand):
                    self.request=None
                    self.busy=False
                    self.last_error="手部会话已变化"
                    self.record_end("会话已变化")
            if 'cleared' in r:
                self.note.setText(r.get("message","已解除该侧锁停" if r['cleared'] else "尚不能解除锁停"))
                continue
            if 'error' in r:
                reason=r.get('reason','comm_error')
                side=r.get('side') or self.last_side
                msg=str(r['error'])
                frame=r.get('frame')
                if frame and self.journal and side==self.last_side:
                    self.journal.sample_frame(frame)
                if reason in ('stall','hardware_fault') and side in ('left','right'):
                    self.locks[side]={'reason':reason,'message':msg}
                    self.last_errors[side]=msg
                    if self.busy and side!=self.last_side:
                        self.paint()
                        continue
                    self.last_error=msg
                    self.last_reason=reason
                    if self.busy:
                        self.busy=False
                        self.request=None
                        self.record_end('停止或中断',reason)
                    self.refresh_side()
                    self.paint()
                elif reason in ('not_reached','user_stop','stale_command'):
                    if side:self.last_errors[side]=msg
                    self.last_error=msg
                    self.last_reason=reason
                    if self.busy:
                        self.busy=False
                        self.request=None
                        self.record_end('停止或中断',reason)
                    self.note.setText(msg+'，可重新下达指令。')
                    self.enable(bool(self.x and all(v==0 for v in self.x[3])))
                    self.paint()
                else:
                    self.comm_error=msg
                    self.last_error=msg
                    self.last_reason=reason
                    self.next_read=time.monotonic()+1.5
                    self.note.setText(msg+'，正在自动重连…')
                    self.end()
            elif 'data' in r:
                if not self.monitor():self.end();continue
                self.last=time.monotonic()
                self.comm_error=""
                old_locks=self.locks
                self.locks={k:dict(reason="hardware_fault",message=v) for k,v in r.get("locks",{}).items()}
                self.ros_mode=r.get("mode","")
                self.remote_busy=bool(r.get("busy"))
                fresh=not self.frames or old_locks!=self.locks or set(self.frames)!=set(r['data'])
                self.frames=r['data']
                self.ports=r['ports']
                self.x=self.frames.get(self.side)
                if fresh and self.side:self.refresh_side()
                if self.journal and self.last_side in self.frames:
                    self.journal.sample_frame(self.frames[self.last_side])
                self.paint()
                self.enable(bool(self.x and all(v==0 for v in self.x[3])))
                reply={'stamp':r['stamp']}
                if self.clear_request:
                    reply.update(clear_lock=True,side=self.clear_request)
                    self.clear_request=None
                elif self.request:
                    if not self.authorized(self.request) or self.ros_mode!="control" or self.is_locked(self.last_side):
                        self.halt()
                        continue
                    reply.update(self.request)
                    self.request=None
                self.proc.write((json.dumps(reply)+chr(10)).encode())
            elif r.get('done'):
                side=r.get('side') or self.last_side
                if not self.busy or side!=self.last_side:continue
                if r.get("frame"):self.frames[side]=r["frame"]
                self.remote_busy=False
                if r.get('frame') and self.journal and side==self.last_side:
                    self.journal.sample_frame(r['frame'])
                self.busy=False
                self.last_side=None
                if isinstance(self.quick,CoordinatedHand) and (not r.get("frame") or self.last_reason=="user_stop"):
                    self.record_end("中止或缺少末帧")
                    continue
                self.record_end('已完成','completed')
                self.note.setText('已到位 · 可继续连续操作')
                self.enable(bool(self.x and all(v==0 for v in self.x[3])))

    def refresh_side(self):
        self.x=self.frames.get(self.side)
        self.enable(False)
        lock=self.lock_reason(self.side)
        if lock:
            self.note.setText(self.label+'已锁停 · '+lock['message']+'。请现场确认后点击下方按钮解除锁停。')
            return
        if self.x:
            self.sync()
            self.note.setText(self.label+'已选中 · 拖动只预览，确认后执行')
        elif self.frames:
            self.note.setText(self.label+'未识别，已禁用动作。可切换另一侧或重新识别。')

    def paint(self):
        t=self.p.hands
        if self.frames:
            parts=[]
            for side,label in [('left','左'),('right','右')]:
                if side not in self.frames:
                    parts.append(label+' 未识别')
                else:
                    port=self.ports.get(side,'').replace('tty','')
                    st='锁停' if self.is_locked(side) else '只读' if self.ros_mode!='control' else '就绪'
                    parts.append(f'{label} {port}({st})')
            self.p.hand_feed.setText('ROS 2  ·  '+'   '.join(parts))
        elif not self.p.online:self.p.hand_feed.setText('等待连接')
        elif self.p.st.get("hand_enabled"):self.p.hand_feed.setText('机载服务')
        elif self.p.host.text().strip()!='G1':self.p.hand_feed.setText('SDK 需要 G1 主机')
        else:self.p.hand_feed.setText('通信重连中' if self.comm_error or self.next_read>time.monotonic() else '正在识别')
        if self.frames or self.previous:
            t.item(0,0).setText('拇指弯曲' if self.frames else '拇指掌骨')
            t.item(1,0).setText('拇指旋转' if self.frames else '拇指近端')
            for j,(side,label) in enumerate([('left','左手'),('right','右手')],1):
                t.horizontalHeaderItem(j).setText(label+(' / 1000' if self.frames else ' °'))
                for i in range(6):
                    t.item(i,j).setText(str(self.frames[side][0][i]) if side in self.frames else '—')
        self.previous=bool(self.frames)

    def layout_mode(self):
        p=self.p
        index=p.device.currentIndex()
        walk=p.debug_tabs.currentIndex()==2
        on=not walk and index in (3,4) and not p.st.get('hand_enabled')
        side={3:'left',4:'right'}.get(index) if on else None
        if side!=self.side:
            if self.busy and not self.quick:self.halt()
            self.epoch+=1
            self.side=side
            if on:
                self.label='左手' if side=='left' else '右手'
                self.apply.setText('确认'+self.label+'动作…')
                self.stop.setText('停止'+self.label)
                self.refresh_side()
        self.setVisible(on)
        hand=index>=3
        p.walk_box.setVisible(walk)
        p.mode_note.setVisible(not walk)
        p.mode_help.setVisible(not walk and not hand)
        p.guide.setVisible(not walk and not hand and p.mode_help.isChecked())
        p.index_tests.setVisible(not p.st.get("hand_enabled"))
        p.device.setVisible(not walk)
        p.hand_panel.setVisible(not walk and not on and hand)
        for w in (p.arm_panel,p.arm_mode,p.release_btn,p.zero_btn):
            w.setVisible(not walk and not hand)
        for b in [p.tip,p.preview,p.execute,p.result]:b.setVisible(not on and not walk)
        for i,b in enumerate(p.quick_btns):
            b.setVisible(not walk and not on and (i>=2)==hand)
        p.debug_tabs.setEnabled(not p.running and not self.busy)
        if self.busy:p.device.setEnabled(False)
        if on:
            ports='   '.join(label+' '+self.ports.get(key,'—') for key,label in [('left','左'),('right','右')])
            p.mode_note.setText('SDK  ·  '+ports)
            if self.busy:p.device.setEnabled(False)
