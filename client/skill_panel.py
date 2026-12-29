"""Collapsed-by-default local capability list. No tool dispatch, model call or hardware I/O."""
from pathlib import Path
from PyQt5.QtCore import Qt,QTimer,QSize
from PyQt5.QtWidgets import (QWidget,QVBoxLayout,QHBoxLayout,QLabel,QPushButton,
                             QScrollArea,QFrame,QFileDialog,QSizePolicy)
from skill_catalog import READY,WAIT,ABSENT,ACTIVE,catalog,load_combo
from symbols import glyph

STYLE="""
QFrame#skillsPane{background:white;border:1px solid #e5e5ea;border-radius:16px;}
QFrame#skillsPane QLabel{font-family:"Microsoft YaHei UI";font-size:14px;color:#1d1d1f;}
QFrame#skillsPane QLabel#name{font-size:15px;font-weight:600;}
QFrame#skillsPane QLabel#caption{font-size:13px;color:#6e6e73;}
QFrame#skillsPane QLabel#heading{font-size:16px;font-weight:700;color:#19191d;}
QFrame#skillsPane QLabel#chip{font-size:12px;color:#48484f;padding:3px 8px;background:#efeff4;border-radius:8px;}
QFrame#skillsPane QPushButton{font-size:13px;color:#0066d5;background:#e5f0ff;border:0;border-radius:9px;padding:5px 10px;font-weight:600;}
QFrame#skillsPane QPushButton:hover{background:#d4e7ff;}
QFrame#skillsPane QPushButton:disabled{color:#93939c;background:#f0f0f4;}
QFrame#skillsPane QFrame#skillCard{background:#fff;border-bottom:1px solid #efeff4;}
QFrame#skillsPane QScrollArea,QWidget#skillsBody{background:white;border:0;}
QFrame#skillsPane QScrollBar:vertical{width:8px;background:transparent;}
QFrame#skillsPane QScrollBar::handle:vertical{background:#d1d1d8;border-radius:4px;min-height:28px;}
QFrame#skillsPane QScrollBar::add-line:vertical,QFrame#skillsPane QScrollBar::sub-line:vertical{height:0;}
"""
def label(text,style=''):
    w=QLabel(text)
    w.setTextFormat(Qt.PlainText)
    if style:w.setObjectName(style)
    return w

def button(title,callback):
    b=QPushButton(title)
    b.setCursor(Qt.PointingHandCursor)
    b.clicked.connect(callback)
    return b

# Follows the public contracts of office_intent, office_policy and office_result.
DETAIL={
 'lift':('头部相机看清果篮并取得有效深度。','果篮桌旁，夹具空闲。看不清就停。','仿真夹具托住提梁。','估计离桌间距。夹具承托仅供场景评估。'),
 'place':('头部相机须同时看清原桌面和果篮。','须在原果篮桌旁持篮，遮挡时不放。','仿真夹具降低果篮并松开。','估计离桌间距。落稳与松开仅供场景评估。'),
 'open':('取头部新帧，检查冰箱门及深度。','明确说走过去再开门可先走预设路线，到站看清门板才推。','仿真探头推门，支持时引导转腰跟看。','对照门板和凹腔深度。门角仅供场景评估。'),
 'close_door':('头部须看清打开的活动门。','已在冰箱旁。仅见冰箱内腔不能关门。','仿真探头推动活动门关闭。','复查活动门是否合上。仅见凹腔时不执行。'),
 'navigate':('指定目的地，走预设路线。','仅按明确指令移动。四周 1 米内有障碍或雷达失效就停。','本地引导步态。','报告路线结束与目标可见性。位移仅供场景评估。'),
 'raise_right_arm':('先核对右臂待命姿态。','果篮桌旁空手待命。实例忙或失联就停。','SDK2 隔离回环抬右臂再回位。','检查关节回读、目标收发和零权重帧。'),
 'wave':('先读关节状态，核对待命姿态。','果篮桌旁，空手，右臂已复位。','SDK2 隔离回环控制虚拟右臂挥手两次后回位。','检查挥动与回位的关节回读及零权重帧。'),
 'carry_box':('头部新帧识别条码纸箱及深度。','双手空闲。含侧步，四周 1 米内有障碍或缺测就停。','本地引导双掌接触纸箱。','抬升、搬移和放稳仅供场景评估，头部视野无法独立确认。')
}
ROUTES={'仿真夹具':'夹具','仿真探头':'探头','引导轨迹':'引导','双掌引导':'双掌引导','SDK2 回环':'SDK2'}

class SkillsPanel(QFrame):
    def __init__(self,desk):
        super().__init__(desk)
        self.desk=desk
        self.setObjectName('skillsPane')
        self.setStyleSheet(STYLE)
        self.setSizePolicy(QSizePolicy.Preferred,QSizePolicy.Ignored)
        self.cache=None
        self.items=[]
        self.examples={}
        self.combo=[]
        self.expanded=set()
        self.rows={}
        self.details={}
        root=QVBoxLayout(self)
        root.setContentsMargins(16,13,13,11)
        root.setSpacing(6)
        header=QHBoxLayout()
        header.addWidget(label('机器人技能','heading'))
        header.addStretch()
        self.importBtn=button('导入组合',self.pick)
        self.importBtn.setToolTip('选择本机 JSON，仅组合本场景已有工具。本次窗口有效。')
        header.addWidget(self.importBtn)
        self.dismiss=button('×',lambda:desk.skills.setChecked(False))
        self.dismiss.setFixedSize(27,27)
        self.dismiss.setStyleSheet('font-size:20px;color:#657389;background:#f1f4f9;padding:0;border-radius:13px;')
        self.dismiss.setAccessibleName('关闭技能')
        header.addWidget(self.dismiss)
        root.addLayout(header)
        self.info=label('','caption')
        self.info.setWordWrap(True)
        root.addWidget(self.info)
        self.availability=label('','caption')
        self.availability.setWordWrap(True)
        self.availability.setStyleSheet("font-size:13px;color:#53535c;background:#f2f2f6;border-radius:8px;padding:7px")
        root.addWidget(self.availability)
        self.scroll=QScrollArea()
        self.scroll.setFrameShape(QFrame.NoFrame)
        self.scroll.setWidgetResizable(True)
        self.scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.scroll.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Ignored)
        root.addWidget(self.scroll,1)
        from PyQt5.QtWidgets import QGridLayout
        self.walkBar=QFrame();self.walkBar.setObjectName('pad')
        self.walkBar.setStyleSheet('QFrame#pad{background:#f5f8fd;border:1px solid #dce8fa;border-radius:14px} QFrame#pad QLabel{background:transparent;color:#1d1d1f;font-weight:600;font-size:14px}')
        pad=QGridLayout(self.walkBar);pad.setContentsMargins(12,10,12,12);pad.setSpacing(6)
        pad.addWidget(QLabel('行走遥控器'),0,0,1,2)
        self.walkState=QLabel('点按短步');pad.addWidget(self.walkState,0,2,Qt.AlignRight)
        self.walkButtons={}
        for key,name,row,col in [('forward','↑  前进',1,1),('left','↶  左转',2,0),('stop','■  停止',2,1),('right','右转  ↷',2,2),('back','↓  后退',3,1)]:
            b=QPushButton(name);b.clicked.connect(lambda _,k=key:self.desk.walk(k))
            b.setMinimumHeight(42);b.setCursor(Qt.PointingHandCursor)
            b.setSizePolicy(QSizePolicy.Expanding,QSizePolicy.Fixed)
            b.setStyleSheet('QPushButton{background:white;border:1px solid #d4e2f7;border-radius:10px;color:#0066d5;font-size:14px;font-weight:600}QPushButton:hover{background:#e5f0ff}QPushButton:pressed{background:#cbe1ff}QPushButton:disabled{color:#93939c;background:#f0f0f4;border-color:transparent}' if key!='stop' else 'QPushButton{background:#d92c31;color:white;font-weight:600;border-radius:10px}QPushButton:hover{background:#c22429}QPushButton:disabled{color:#93939c;background:#f0f0f4}')
            pad.addWidget(b,row,col);self.walkButtons[key]=b
        for i in range(3):pad.setColumnStretch(i,1)
        self.trialButton=button("连续行走 · 平地仿真",self.open_walk_trial)
        pad.addWidget(self.trialButton,4,0,1,3)
        root.addWidget(self.walkBar)
        self.tip=label('','caption')
        self.tip.setWordWrap(True)
        root.addWidget(self.tip)
        self.timer=QTimer(self)
        self.timer.setInterval(250)
        self.timer.timeout.connect(self.refresh)

    def showEvent(self,e):
        super().showEvent(e)
        if hasattr(self.desk,'target'):self.refresh()
        self.timer.start()

    def hideEvent(self,e):
        self.timer.stop()
        super().hideEvent(e)

    def open_walk_trial(self):
        if self.desk.busy or self.desk.failed:
            return
        try:
            from client.walk_trial import TrialDialog
            dialog=TrialDialog(self)
            dialog.exec_()
            dialog.deleteLater()
        except Exception as exc:
            self.desk.note("无法打开行走仿真 · "+str(exc)[:100])

    def snapshot(self):
        d=self.desk
        target=d.target
        ss=d.session
        registry={}
        st={}
        if getattr(d,'local',False) and ss and not ss.closed.is_set():
            return 'office',getattr(ss,'registry',{}),getattr(ss,'skill_state',{})
        if target=='office' and ss and not ss.closed.is_set():
            from office_intent import office_tools
            if ss.project is not None:
                registry=office_tools(ss)
                st=getattr(ss,'skill_state',{})
        if not ss or ss.closed.is_set():target='off'
        return target,registry,st

    def refresh(self):
        d=self.desk
        if not hasattr(d,'target'):return
        target,registry,st=self.snapshot()
        self.walkBar.setVisible(target=='office' and bool(registry))
        self.trialButton.setEnabled(not d.busy and not d.failed)
        self.walkState.setText('行走中' if d.busy and d.kind=='walk' else '点按短步')
        for key,b in self.walkButtons.items():
            b.setEnabled((d.busy and d.kind=='walk') if key=='stop' else not d.busy and not d.failed and not st.get('held'))
        waiting=d.busy and d.kind!='system' or st.get('busy',False)
        signature=(target,id(d.session),tuple(registry),tuple(st.items()),waiting,d.failed,d.model_on,len(self.combo))
        if signature==self.cache:return
        self.cache=signature
        self.importBtn.setVisible(target=='office')
        self.importBtn.setEnabled(bool(registry) and not d.failed)
        if target=='office':
            place='果篮桌旁' if st.get('at_table') else '冰箱前' if st.get('at_fridge') else '搬箱台' if st.get('at_box_station') else '途中' if st.get('busy') else '办公室'
            self.info.setText(('场景评估 · '+place+' · '+('持篮' if st.get('held') else '未持篮')+' · '+('冰箱门开' if st.get('door_open') else '冰箱门关')) if st and not d.failed else '仿真状态暂不可用')
            if st.get('viewer'):self.info.setText('仿真 · 仅浏览')
            self.tip.setText('模型仅用头部与关节读数，场景评估另列。')
        elif target=='real':
            self.info.setText('真机  ·  '+('连接异常' if d.failed else '仅开放本机观测，暂无动作权限'))
            self.tip.setText('在“现场实测”中手动检查。聊天没有控制权限。')
        else:
            self.info.setText('已断开，暂无可执行任务。')
            self.tip.setText('连接后自动更新可用技能。')
        items=catalog(target,registry,st,self.combo,enabled=d.model_on,busy=waiting,failed=d.failed)
        gated=sum(i.hint=="开启 AI 后可发送例句" for i in items)
        self.availability.setVisible(bool(gated))
        self.availability.setText(f"AI 已关闭，{gated} 项需开启后发送例句。短步遥控不依赖 AI。" if gated else "")
        self.items=items
        self.examples={}
        bar=self.scroll.verticalScrollBar()
        scroll_pos=bar.value()
        self.rows={}
        self.details={}
        body=QWidget(objectName='skillsBody')
        col=QVBoxLayout(body)
        col.setContentsMargins(0,2,5,4)
        col.setSpacing(0)
        for status in (ACTIVE,READY,WAIT,'组合例句',ABSENT):
            rows=[i for i in items if ('组合例句' if i.key.startswith('combo') else i.status)==status]
            if not rows:continue
            head=label(status+'   '+str(len(rows)) if status not in (ABSENT,ACTIVE) else '能力边界' if status==ABSENT else '正在执行')
            if status==WAIT and gated:
                head.setText("等待 AI 或场景条件   "+str(len(rows)))
            head.setStyleSheet('QLabel{font-size:13px;color:#79818b;font-weight:500;padding:11px 0 4px 5px;}')
            if status==ACTIVE:
                head.setStyleSheet('QLabel{font-size:13px;color:#146b62;padding:11px 0 4px 5px;}')
            col.addWidget(head)
            for item in rows:
                key=item.key
                icon=key if key in DETAIL or key=='box' else 'link'
                active=item.status==ACTIVE
                route=ROUTES.get(item.path,'') if item.status!=ABSENT else ''
                line=QHBoxLayout()
                line.setContentsMargins(0,0,0,0); line.setSpacing(2)
                b=QPushButton()
                self.rows[key]=b
                b.setCheckable(True)
                b.setChecked(key in self.expanded)
                b.setFixedHeight(45)
                b.setSizePolicy(QSizePolicy.Expanding,QSizePolicy.Fixed)
                b.setAccessibleName('，'.join(filter(None,(item.title,item.status,route,'展开或收起说明'))))
                b.setToolTip(item.hint)
                b.setCursor(Qt.PointingHandCursor)
                b.setStyleSheet('QPushButton{background:white;border:0;padding:0;} QPushButton:hover{background:#f6f7f9;}')
                inner=QHBoxLayout(b);inner.setContentsMargins(5,0,3,0);inner.setSpacing(7)
                marker=label('')
                marker.setPixmap(glyph(icon,'#146b62' if active else '#757e89',18).pixmap(QSize(18,18)))
                title=label(item.title)
                title.setStyleSheet('font-size:15px;color:'+('#146b62' if active else '#48515d')+';')
                arrow=label('')
                for child in (marker,title,arrow):
                    child.setAttribute(Qt.WA_TransparentForMouseEvents)
                    inner.addWidget(child)
                inner.addStretch()
                if route:
                    transport=label(route)
                    transport.setStyleSheet('font-size:12px;color:'+('#146b62' if active else '#677381')+';')
                    transport.setAttribute(Qt.WA_TransparentForMouseEvents)
                    inner.addWidget(transport)
                line.addWidget(b,1)
                if active:
                    clock=label('')
                    clock.setPixmap(glyph('active','#146b62',16).pixmap(QSize(16,16)))
                    clock.setToolTip('正在执行，完成后查看实际回执。')
                    line.addSpacing(6)
                    line.addWidget(clock)
                if item.status==READY and item.example:
                    fill=button('例句',lambda checked=False,i=item:self.fill(i))
                    fill.setStyleSheet('QPushButton{background:transparent;color:#47749e;padding:4px 6px;}QPushButton:hover{background:#f2f6fb;}')
                    fill.setAccessibleName(item.title+'，填入例句')
                    fill.setToolTip(item.example)
                    self.examples[key]=fill
                    line.addWidget(fill)
                col.addLayout(line)
                block=QWidget()
                self.details[key]=block
                form=QVBoxLayout(block)
                form.setContentsMargins(33,0,7,9)
                form.setSpacing(7)
                if item.status==ABSENT:
                    pairs=[('未接入',item.hint)]
                else:
                    data=DETAIL.get(key,(item.example,'按顺序逐项核验，任一步失败即停止。','只填入对话框，发送后由模型选择工具。','每项单独回读，导入不增加动作权限。'))
                    if key=='navigate':
                        dest='果篮桌、冰箱。空手可单独去搬箱台。' if st.get('station_supported') else '目的地为果篮桌或冰箱。'
                        data=(dest,*data[1:])
                    pairs=list(zip(('输入','限制','执行','核验'),data))
                    if item.status in (WAIT,ACTIVE):pairs.insert(0,('当前',item.hint))
                for caption,bodytext in pairs:
                    desc=label(caption+'    '+bodytext,'caption')
                    desc.setWordWrap(True)
                    desc.setStyleSheet('color:#5b6573;font-size:13px;')
                    form.addWidget(desc)
                col.addWidget(block)
                def toggle(on,k=key,part=block,indicator=arrow):
                    if on:self.expanded.add(k)
                    else:self.expanded.discard(k)
                    part.setVisible(on)
                    indicator.setPixmap(glyph('up' if on else 'down','#8c949e',14).pixmap(QSize(14,14)))
                toggle(b.isChecked())
                b.toggled.connect(toggle)
        col.addStretch()
        self.scroll.setWidget(body)
        self.scroll.verticalScrollBar().setValue(scroll_pos)
        QTimer.singleShot(0,lambda:self.scroll.verticalScrollBar().setValue(scroll_pos) if self.scroll.widget() is body else None)

    def fill(self,item):
        self.refresh()
        d=self.desk
        if self.snapshot()[0]!='office' or item not in self.items or d.busy or not d.model_on or d.failed:return
        if d.entry.text().strip():
            self.tip.setText('已保留输入内容，请清空后再填入例句。')
            return
        d.entry.setText(item.example)
        d.entry.setFocus()
        self.tip.setText('已填入，尚未发送。可先编辑。')

    def pick(self):
        file,_=QFileDialog.getOpenFileName(self,'选择本地组合',str(Path(__file__).resolve().parent/'desk'/'组合示例'),'组合文件 (*.json)')
        if file:self.importFile(file)

    def importFile(self,file):
        target,registry,st=self.snapshot()
        if target!='office' or not registry or self.desk.failed:
            self.tip.setText('只能在已加载的办公室仿真中导入。')
            return False
        try:
            steps=load_combo(file,registry)
            if steps in self.combo:raise ValueError('本窗口已导入相同组合。')
            if len(self.combo)>=8:raise ValueError('本窗口最多保留八个组合。')
        except (OSError,TypeError):
            self.tip.setText('读取失败，请选择本机普通 JSON 文件。')
            return False
        except ValueError as exc:
            self.tip.setText(str(exc))
            return False
        self.combo.append(steps)
        self.refresh()
        self.tip.setText('已导入组合 '+str(len(self.combo))+'，仅本窗口可用。点击例句后自行发送。')
        b=self.examples.get('combo'+str(len(self.combo)))
        if b:QTimer.singleShot(80,lambda:self.scroll.ensureWidgetVisible(b) if b in self.examples.values() else None)
        return True
