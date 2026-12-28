"""UI only. No hardware publishers, model calls or motion-mode commands."""
from PyQt5.QtWidgets import QCheckBox
from PyQt5.QtCore import QTimer
from dataclasses import dataclass
import math,time
from PyQt5.QtCore import Qt,QSignalBlocker,pyqtSignal
from PyQt5.QtWidgets import (QFrame,QLabel,QPushButton,QHBoxLayout,QVBoxLayout,QGridLayout,
                             QDoubleSpinBox,QSlider,QScrollArea,QWidget,QSizePolicy)
from symbols import glyph

NAMES=('肩俯仰','肩侧摆','肩旋转','肘关节','腕滚转','腕俯仰','腕偏转')
def title(i):
    return ('左' if i<22 else '右')+NAMES[(i-15)%7]

@dataclass(frozen=True)
class Target:
    axis:int
    degrees:float

GUIDE="""想保持原厂平衡，应走原厂运控下的上肢接口。

0  零力矩     不能据此确认站稳。
1  阻尼     提供阻尼，不等于自主平衡。
501  常规运控     本机历史回读，仍需核验支撑与权限。
802  走跑     本机历史回读，不用于本次试调。
调试     低层接管路线，不适用。查询超时不能证明进入调试。

“零阻力”是口头说法，以实际模式回读为准。仿真 501/0 为测试设定，不能证明真机安全。"""

def mode_info(s):
    if not s or not s.link:return '等待回读','尚无有效的关节状态。'
    if len(s.codes)!=3 or any(s.codes[:2]) or s.fsm_id is None or s.fsm_mode is None:
        return '模式未知','运控查询超时（3104）。' if 3104 in s.codes[:2] else '运控查询没有有效返回。'
    fid=s.fsm_id
    name,reason={
        0:('零力矩','未确认主动支撑。'),
        1:('阻尼','阻尼状态不能确认站稳。'),
        501:('常规运控','仍需核验稳定支撑和手臂控制权。'),
        802:('走跑','不满足本次静态试调条件。'),
        500:('启动请求对应值','未确认稳定站立。'),
        801:('运动模式','需对照当前固件与子模式。')
    }.get(fid,('未映射模式','请核对本机固件。'))
    if any(s.motorstate):reason='关节状态异常。'
    return f'{name}  ·  {fid}/{s.fsm_mode}',reason

class JointPanel(QFrame):
    requested=pyqtSignal(object)
    def __init__(self,parent):
        super().__init__(parent)
        self.host=parent
        self.setObjectName('jointDock')
        self.setStyleSheet("""
        QFrame#jointDock{background:white;border-radius:16px;border:1px solid #e5e5ea;}
        QFrame#jointDock QLabel{background:transparent;color:#48484f;font-size:13px;}
        QFrame#jointDock QLabel#strong{font-weight:600;color:#19191d;font-size:16px;}
        QFrame#jointDock QPushButton{font-size:13px;color:#1d1d1f;border-radius:9px;padding:6px 8px;background:#efeff3;}
        QFrame#jointDock QPushButton:hover{background:#e4e4ea;}
        QFrame#jointDock QPushButton:checked{color:#0065d6;background:#e4f0ff;font-weight:600;}
        QFrame#jointDock QPushButton#run{color:white;background:#0071e3;padding:9px;font-weight:600;}
        QFrame#jointDock QPushButton#run:hover{background:#0077ed;}
        QFrame#jointDock QPushButton:disabled{color:#93939c;background:#f0f0f4;}
        QFrame#jointDock QPushButton#run:disabled{color:#93939c;background:#f0f0f4;}
        QFrame#jointDock QDoubleSpinBox{border:1px solid #dadadf;border-radius:8px;background:white;color:#1d1d1f;padding:4px;}
        QFrame#jointDock QScrollArea,QWidget#jointBody{border:none;background:white;}
        QSlider::groove:horizontal{height:5px;background:#e4e4ea;border-radius:2px;}
        QSlider::sub-page:horizontal{background:#0071e3;border-radius:2px;}
        QSlider::handle:horizontal{width:16px;margin:-6px 0;background:white;border:1px solid #c4c5ca;border-radius:8px;}
        """)
        box=QVBoxLayout(self);box.setContentsMargins(15,12,13,12);box.setSpacing(7)
        header=QHBoxLayout()
        header.addWidget(QLabel('关节调试',objectName='strong'));header.addStretch()
        self.help=QPushButton('模式说明')
        self.help.setCheckable(True)
        header.addWidget(self.help)
        close=QPushButton();close.setIcon(glyph('close'));close.setToolTip('收起面板')
        close.clicked.connect(lambda:parent.joints.setChecked(False))
        header.addWidget(close);box.addLayout(header)
        self.scroll=QScrollArea();self.scroll.setWidgetResizable(True)
        self.scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        body=QWidget(objectName='jointBody');self.scroll.setWidget(body);box.addWidget(self.scroll)
        col=QVBoxLayout(body);col.setContentsMargins(1,4,6,2);col.setSpacing(9)
        def text(msg='',strong=False):
            x=QLabel(msg,objectName='strong' if strong else '')
            x.setWordWrap(True);x.setTextFormat(Qt.PlainText)
            x.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Minimum)
            col.addWidget(x);return x
        self.mode=text('',True)
        self.status=text()
        self.armTabs=QWidget()
        tabs=QHBoxLayout(self.armTabs);tabs.setContentsMargins(0,0,0,0)
        self.sideButtons=[]
        for base,name in ((15,'左臂'),(22,'右臂')):
            b=QPushButton(name);b.setCheckable(True);b.clicked.connect(lambda _,n=base:self.select(n))
            self.sideButtons.append(b);tabs.addWidget(b)
        col.addWidget(self.armTabs);self.armTabs.hide()
        self.offsets=[]
        self.arm_slides=[]
        self.adjust=QWidget()
        grid=QGridLayout(self.adjust);grid.setContentsMargins(0,0,0,0);grid.setColumnStretch(1,1)
        for j,label in enumerate(('右臂关节','增量','预计目标')):grid.addWidget(QLabel(label),0,j)
        for j,(label,limit,value) in enumerate([(str(22+k)+'  '+name,limit,0.) for k,(name,limit) in enumerate(zip(NAMES,(2,1,1,2,2,2,5)))],1):
            box=QDoubleSpinBox();box.setDecimals(1);box.setRange(-limit,limit)
            box.setToolTip(f"增量范围 ±{limit}°，0 表示保持起始目标");box.setSingleStep(.1);box.setSuffix('°');box.setValue(value)
            box.setMinimumHeight(31);box.setMinimumWidth(80);box.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Fixed)
            goal=QLabel('—')
            slider=QSlider(Qt.Horizontal)
            slider.setRange(-10*limit,10*limit)
            slider.setMinimumWidth(50)
            self.arm_slides.append(slider)
            slider.valueChanged.connect(lambda val,b=box:b.setValue(val/10))
            def sync(val,s=slider):
                with QSignalBlocker(s):s.setValue(round(val*10))
            box.valueChanged.connect(sync)
            row=QHBoxLayout();row.addWidget(slider,1);row.addWidget(box)
            grid.addWidget(QLabel(label),j,0);grid.addLayout(row,j,1);grid.addWidget(goal,j,2)
            self.offsets.append((box,goal))
            box.valueChanged.connect(lambda _:self.refresh())
        self.choice=QCheckBox('自动回位')
        self.choice.setChecked(True)
        self.choice.setStyleSheet('QCheckBox{color:#165cb6;font-size:15px;background:white} QCheckBox::indicator{width:17px;height:17px}')
        self.choice.setMinimumHeight(32);self.choice.setMinimumWidth(100);self.choice.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Fixed)
        grid.addWidget(self.choice,8,0,1,2)
        clear=QPushButton('清零');clear.setToolTip('只清空输入的增量，不移动关节');clear.setMinimumWidth(56);clear.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Fixed)
        clear.clicked.connect(lambda:[b.setValue(0) for b,_ in self.offsets])
        grid.addWidget(clear,8,2)
        self.adjust.hide();col.addWidget(self.adjust)
        self.step=QPushButton('发送右臂试调',objectName='run')
        self.step.setToolTip('相对当前姿态调整，设为 0 的关节保持起始目标。')
        self.step.clicked.connect(self.step_once)
        self.step.hide()
        col.addWidget(self.step)
        self.back=QPushButton('手动回位 · 慢速')
        self.back.setMinimumHeight(35);self.back.hide();col.addWidget(self.back)
        self.back.clicked.connect(self.request_home)
        self.trial=None
        self.phaseTimer=QTimer(self);self.phaseTimer.timeout.connect(self.show_phase);self.phaseTimer.start(150)
        self.emergency=text('原厂急停 · 请看手机 App，RUA 无急停回读')
        self.emergency.hide()
        self.explain=text(GUIDE)
        self.explain.hide()
        self.help.toggled.connect(self.explain.setVisible)
        grid=QGridLayout();grid.setVerticalSpacing(5);grid.setHorizontalSpacing(6)
        for k,name in enumerate(('当前角度','左臂','右臂')):
            grid.addWidget(QLabel(name),0,k,Qt.AlignCenter)
        self.cells={}
        for j,name in enumerate(NAMES):
            grid.addWidget(QLabel(name),j+1,0,Qt.AlignCenter)
            for n in range(2):
                i=15+7*n+j;b=QPushButton('—')
                b.setCheckable(True);b.setMinimumWidth(78);b.setAccessibleName(title(i))
                b.setToolTip(f'{title(i)}  ·  q{i}')
                b.clicked.connect(lambda _,axis=i:self.select(axis))
                self.cells[i]=b;grid.addWidget(b,j+1,n+1)
        col.addLayout(grid)
        self.selected=text('',True)
        self.editor=QWidget()
        c=QVBoxLayout(self.editor);c.setContentsMargins(0,0,0,0);c.setSpacing(8)
        row=QHBoxLayout();row.addWidget(QLabel('目标角度'));row.addStretch()
        self.spin=QDoubleSpinBox();self.spin.setDecimals(2);self.spin.setSingleStep(1);self.spin.setSuffix('°')
        self.spin.setMinimumWidth(117);self.spin.setKeyboardTracking(False)
        row.addWidget(self.spin);c.addLayout(row)
        self.slider=QSlider(Qt.Horizontal);self.slider.setMinimumHeight(21);self.slider.setSingleStep(100)
        c.addWidget(self.slider)
        self.spin.valueChanged.connect(self.changed)
        self.slider.valueChanged.connect(lambda n:self.spin.setValue(n/100))
        self.run=QPushButton('试调并回位',objectName='run')
        self.run.clicked.connect(self.start)
        c.addWidget(self.run)
        action=QHBoxLayout()
        self.save=QPushButton('记住目标');self.recall=QPushButton('载入目标')
        self.save.clicked.connect(self.remember);self.recall.clicked.connect(self.restore)
        action.addWidget(self.save);action.addWidget(self.recall);c.addLayout(action)
        col.addWidget(self.editor)
        self.speedRow=QWidget()
        row=QHBoxLayout(self.speedRow);row.setContentsMargins(0,0,0,0)
        row.addWidget(QLabel('预检速度'));row.addStretch()
        self.speed=QDoubleSpinBox();self.speed.setRange(.1,30);self.speed.setDecimals(1)
        self.speed.setSuffix('°/s');self.speed.setValue(1);self.speed.setMinimumWidth(117)
        row.addWidget(self.speed);c.addWidget(self.speedRow)
        self.preview=QPushButton('提交板端预检 · 不动作',objectName='run')
        self.preview.clicked.connect(self.submit)
        c.addWidget(self.preview)
        self.commit=QPushButton('先核对板端执行条件')
        self.commit.setToolTip('需通过板端预检、现场独立授权与停机核验。预检不会自动执行。')
        self.commit.clicked.connect(self.execute_once)
        c.addWidget(self.commit)
        self.spin.valueChanged.connect(self.drop)
        self.speed.valueChanged.connect(self.drop)
        self.receipt=text()
        self.detail=text()
        col.addStretch()
        self.reset()

    def reset(self):
        self.drop()
        self.armTabs.hide();self.axis=22;self.saved=None;self.angles=();self.origin=None;self.session=None
        self.last=None;self.receipt.clear();self.detail.clear()
        self.run.setEnabled(False);self.editor.hide();self.preview.setEnabled(False)
        self.speed.setValue(1);self.lastMode=None
        self.epoch=None
        for b in self.cells.values():b.setText('—');b.setChecked(False)
        self.selected.clear();self.mode.setText('等待连接');self.status.clear()

    def select(self,i):
        self.drop()
        if (self.axis<22)!=(i<22):
            for spin,_ in self.offsets:
                with QSignalBlocker(spin):spin.setValue(0)
        self.axis=i
        if getattr(self.host,'local',False):
            self.origin=0.
            self.refresh()
        for k,b in self.cells.items():b.setChecked(k==i)
        if self.angles:
            self.origin=self.angles[i-15]
            lo=math.ceil((self.origin-15)*100);hi=math.floor((self.origin+15)*100)
            with QSignalBlocker(self.spin),QSignalBlocker(self.slider):
                self.spin.setRange(lo/100,hi/100);self.slider.setRange(lo,hi)
                self.spin.setValue(self.origin);self.slider.setValue(round(self.origin*100))
        self.update_label()
        self.changed(self.spin.value())

    def update_label(self):
        angle=f'{self.angles[self.axis-15]:.2f}°' if self.angles else '—'
        self.selected.setText(f'{title(self.axis)}   ·   q{self.axis}     {angle}')

    def changed(self,value):
        with QSignalBlocker(self.slider):self.slider.setValue(round(value*100))
        sim=self.host.target=='office'
        ready=bool(sim and self.origin is not None and self.angles and self.session is self.host.session
                   and not self.host.busy and not self.host.failed and getattr(self,'ready',False))
        self.run.setEnabled(ready and .04<=abs(value-self.origin)<=15+1e-8)
        self.save.setEnabled(ready)
        self.recall.setEnabled(ready and self.saved is not None)

    def remember(self):
        self.saved=Target(self.axis,self.spin.value());self.changed(self.spin.value())
        self.receipt.setText(f'本次会话已记住 {title(self.axis)} {self.saved.degrees:.2f}°。')

    def restore(self):
        if not self.saved:return
        self.select(self.saved.axis)
        if self.spin.minimum()<=self.saved.degrees<=self.spin.maximum():
            self.spin.setValue(self.saved.degrees)
            self.receipt.setText('目标已载入，尚未发送。')
        else:self.receipt.setText('起始姿态已变，未载入目标。')

    def start(self):
        if self.run.isEnabled() and self.session is self.host.session and self.host.target=='office':
            self.requested.emit(Target(self.axis,self.spin.value()))

    def submit(self):
        from board_preview import Preview
        self.refresh()
        if self.host.target=='real' and self.preview.isEnabled() and not self.host.busy:
            self.drop()
            self.host.dispatch('board',Preview(self.axis,self.spin.value(),self.speed.value()))

    def drop(self,*args):
        self.offer=None
        self.commit.setEnabled(False)
        device=getattr(getattr(self.host,'session',None),'device',None)
        self.commit.setText('先核对板端执行条件' if getattr(getattr(device,'reader',None),'request_arm',False) else '只读 · 现场实测菜单可申请')

    def check_offer(self):
        from board_preview import Preview
        return bool(self.offer and self.host.target=='real' and not self.host.failed and self.angles
            and self.offer.valid(self.host.session,Preview(self.axis,self.spin.value(),self.speed.value())))

    def execute_once(self):
        if self.host.busy or not self.check_offer():return
        offer=self.offer
        self.drop()
        self.host.dispatch('commit',offer)

    def request_home(self):
        if self.trial:self.trial.home.set()
        self.show_phase()
    def show_phase(self):
        t=self.trial
        live=bool(t and self.host.busy and getattr(self.host,'kind','')=='commit')
        self.back.setVisible(live)
        if not live:return
        self.adjust.setEnabled(False)
        phase=t.phase
        enabled=phase in ('starting','blend','outward','holding') and not t.home.is_set()
        self.back.setEnabled(enabled)
        status={'starting':'连接板端','blend':'平滑接管','outward':'同步移动','holding':'保持目标',
                'returning':'慢速回位','release':'逐步交还控制权','settling':'核对释放后姿态'}.get(phase,phase)
        if phase=='holding' and getattr(t.session.device.reader,'manual_hold',False):status+=' · 等待手动回位'
        elif phase=='holding':status+=f' · {max(0,math.ceil(15-time.monotonic()+t.phase_at))} 秒后回位'
        if t.home.is_set() and phase in ('starting','blend','outward','holding'):status='已请求回位，等待板端确认'
        self.status.setText(status+' · 非急停')
        self.step.setText(status)
    def step_once(self):
        from board_preview import ShoulderStep
        if (self.host.busy or self.host.failed or self.axis not in range(15 if self.host.local else 22,29) or self.host.target!='real'
                or self.session is not self.host.session or not self.step.isVisible()
                or not self.step.isEnabled()):return
        self.drop()
        self.step.setEnabled(False)
        if getattr(self.host,'step_panel',False):
            self.session.device.reader.request_arm=True
        delta=tuple(b.value() for b,_ in self.offsets)
        if self.host.local:delta=delta+(0.,)*7 if self.axis<22 else (0.,)*7+delta
        try:request=ShoulderStep(self.session,delta,not self.choice.isChecked())
        except ValueError:
            if getattr(self.host,'step_panel',False):self.session.device.reader.request_arm=False
            self.receipt.setText('当前状态不适用，未提交。')
            return
        self.trial=request
        self.host.dispatch('commit',request)
        self.show_phase()

    def refresh(self):
        w=self.host;s=w.session
        if self.session is not s:self.reset();self.session=s
        if not s:return
        sim=w.target=='office'
        reader=getattr(s.device,'reader',None)
        fixed=bool(not sim and getattr(w,'step_panel',False))
        manual=bool(not sim and getattr(reader,'state_only',False) and
                    (fixed or getattr(reader,'request_arm',False)) and self.axis in range(15 if w.local else 22,29))
        hold=getattr(reader,'manual_hold',False)
        self.choice.setText('自动回位' if hold else '自动回位（取消后保持 15 秒）')
        self.choice.setToolTip('取消勾选后保持目标，点击手动回位或连接中断后回位' if hold else '旧版板端最长保持 15 秒')
        wide=getattr(reader,'range_policy',1)==2
        base=15 if wide and self.axis<22 else 22
        self.armTabs.setVisible(wide);self.armTabs.setEnabled(not w.busy)
        for n,b in enumerate(self.sideButtons):b.setChecked(base==15+7*n)
        grid=self.adjust.layout()
        grid.itemAtPosition(0,0).widget().setText('左臂关节' if base==15 else '右臂关节')
        for j,name in enumerate(NAMES):grid.itemAtPosition(j+1,0).widget().setText(f'{base+j}  {name}')
        if not w.busy:
            from ranges import limits
            state=getattr(s.device,'current',None)
            for i,(box,_) in enumerate(self.offsets):
                if wide and state and len(state.q)>=29 and state.link:
                    lo,hi=limits(i+base-15,state.q[base+i])
                else:
                    hi=(2,1,1,2,2,2,5)[i];lo=-hi
                with QSignalBlocker(box):
                    if (box.minimum(),box.maximum())!=(lo,hi):
                        box.setRange(lo,hi)
                with QSignalBlocker(self.arm_slides[i]):
                    self.arm_slides[i].setRange(math.ceil(lo*10),math.floor(hi*10))
                    self.arm_slides[i].setValue(round(box.value()*10))
                    box.setToolTip(f'增量 {lo:g}° 至 {hi:g}°')
        spent=getattr(reader,'step_used',False)
        self.adjust.setVisible(manual)
        self.adjust.setEnabled(not spent and (not w.busy or w.kind=='system'))
        self.step.setVisible(manual)
        self.emergency.setVisible(manual)
        if manual:
            from board_preview import eligible
            bound=getattr(reader,'step_bound',False)
            self.step.setText('结果待核对' if spent else '发送右臂试调' if bound else '右臂 · 执行未接入')
            self.step.setEnabled(bound and max(abs(b.value()) for b,_ in self.offsets)>=(.1 if wide else .5) and not spent and not w.busy and not w.failed and eligible(s.device))
        self.editor.setVisible(not fixed)
        for b in (self.run,self.save,self.recall,self.slider):b.setVisible(sim)
        for b in (self.preview,self.speedRow,self.commit):b.setVisible(not sim)
        busy=w.busy and w.kind!='system'
        q=()
        if sim:
            q=getattr(s,'arm_snapshot',())
            st=getattr(s,'skill_state',{})
            self.ready=bool(st.get('at_table') and not st.get('busy') and not st.get('held') and
                            not st.get('tool_closed') and not st.get('stopped') and st.get('right_ready'))
            self.mode.setText('仿真  ·  501/0 模式设定')
            self.status.setText('单轴 ±15° 内预览，松开滑块不会发送。' if self.ready else '需在果篮桌旁空手待命。')
            self.detail.setText('SDK2 隔离回环 · 运动学预览，不验证负载或平衡。')
        else:
            self.ready=False
            state=getattr(s.device,'current',None)
            age=time.monotonic()-getattr(s.device,'state_time',0)
            epoch=getattr(s.device.reader,'state_epoch',0)
            if self.epoch!=epoch:
                self.epoch=epoch
                self.origin=None
                self.drop()
            if w.failed or not state or not state.link or age>5 or getattr(s.device,'state_delay',99)>5:
                self.mode.setText('真机只读  ·  等待有效状态')
                self.status.setText('连接中断或读数已过期。' if w.failed or self.angles else '读取关节与运控模式…')
                self.detail.setText('状态不明，禁止下发。')
            else:
                mode,why=mode_info(state)
                if self.lastMode!=(state.fsm_id,state.fsm_mode):
                    self.lastMode=(state.fsm_id,state.fsm_mode)
                    self.origin=None
                self.mode.setText('真机预检  ·  '+mode)
                self.status.setText(why+('仅 q22，差值 ≤1°，须独立授权。' if getattr(s.device.reader,'request_arm',False) else '仅预检，右肩试调差值限 1°。'))
                q=state.q[15:29]
                b='未知'
                if len(state.codes)==3:b=str(state.balance) if not state.codes[2] else f'未知（{state.codes[2]}）'
                self.detail.setText(f'平衡模式 {b}  ·  tick {state.tick}\n状态快照距今 {age:.1f} 秒。仅作观察，不能用于实时控制。')
        self.spin.setSingleStep(1 if sim else .1)
        self.angles=tuple(math.degrees(v) for v in q) if len(q)==14 and all(map(math.isfinite,q)) else ()
        for i,b in self.cells.items():
            a=f'{self.angles[i-15]:.2f}°' if self.angles else '—'
            if b.text()!=a:b.setText(a)
            b.setEnabled(bool(self.angles) and not busy)
            if fixed:b.setEnabled(i in range(15 if w.local else 22,29) and bool(self.angles) and not busy)
        if not self.angles:
            self.origin=None;self.drop()
            if not sim:
                self.spin.setSpecialValueText('—')
                with QSignalBlocker(self.spin):self.spin.setValue(self.spin.minimum())
        else:self.spin.setSpecialValueText('')
        if self.origin is None and self.angles:self.select(self.axis)
        self.editor.setEnabled(bool(self.angles and not busy))
        self.preview.setEnabled(bool(not sim and self.angles and not w.busy and not w.failed))
        if self.check_offer():
            self.commit.setEnabled(not w.busy)
            self.commit.setText(f'申请执行 q{self.axis} · {self.spin.value():.2f}°')
            self.status.setText('需独立现场授权。切换或超时后请重新预检。')
        elif self.offer:self.drop()
        if fixed and self.angles:
            for (box,label),idx in zip(self.offsets,range(base-15,base-8)):
                label.setText(f'{self.angles[idx]+box.value():.2f}°')
            self.mode.setText('右臂七关节 · '+mode)
            self.status.setText('XR 腰部保持通道未连接，当前只读取角度。' if not getattr(reader,'step_bound',False) else '已提交，等待核对回位。' if spent else
                ('按起始角计算增量，零增量保持原姿态。' if wide else '旧板端 · 沿用原试调范围。') if not busy else '试调中，请勿靠近手臂。')
        self.update_label()
        self.changed(self.spin.value())
