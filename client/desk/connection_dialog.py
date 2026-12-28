"""Visible connection settings. Only explicit test/connect clicks may start SSH."""
import threading
from pathlib import Path
from PyQt5.QtCore import Qt,pyqtSignal
from PyQt5.QtWidgets import (QDialog,QLabel,QVBoxLayout,QHBoxLayout,QPushButton,QComboBox,
                             QLineEdit,QGridLayout,QFileDialog,QFrame,QCheckBox)
from settings_style import body, card, icon, Picker
import connection as c
from g1 import ReadOnlyG1

class ConnectionDialog(QDialog):
    status=pyqtSignal(object,int,str,object)
    joinRequested=pyqtSignal(object)
    def __init__(self,parent):
        super().__init__(parent)
        self.desk=parent
        self.setWindowTitle('RUA  /  G1    ·    真机连接设置')
        self.reader=None
        self.selected=None
        self.active=parent.target=='real' and not parent.failed
        self.entries=c.aliases()
        self.status.connect(self.receive)
        box=body(self,646,646)
        form=card(box,'板载 Orin','link','SSH 只读',True)
        self.only=QCheckBox('关节与运控通道 · 不打开相机，默认只读')
        self.only.setChecked(bool(getattr(parent,'state_only',False)))
        self.only.setEnabled(not self.active)
        form.addWidget(self.only)
        grid=QGridLayout()
        grid.setHorizontalSpacing(12)
        grid.setVerticalSpacing(9)
        form.addLayout(grid)
        self.picker=Picker()
        self.picker.setSizeAdjustPolicy(QComboBox.AdjustToMinimumContentsLengthWithIcon)
        self.picker.addItem('手动填写','')
        for a in self.entries:self.picker.addItem('SSH  /  '+a,a)
        self.host,self.port,self.user,self.key,self.folder=[QLineEdit() for _ in range(5)]
        self.host.setPlaceholderText('主机名或 IP')
        self.key.setPlaceholderText('可选，留空使用 OpenSSH 默认身份')
        self.port.setMaximumWidth(100)
        self.port.setMaxLength(5)
        self.browse=QPushButton('选择文件')
        for i,(label,field) in enumerate(zip(('连接配置','主机地址','用户名','密钥文件','Light 目录'),
                              (self.picker,self.host,self.user,self.key,self.folder))):
            grid.addWidget(QLabel(label),i,0)
            grid.addWidget(field,i,1,1,[3,1,3,2,3][i])
        grid.addWidget(QLabel('端口'),1,2)
        grid.addWidget(self.port,1,3)
        grid.addWidget(self.browse,3,3)
        grid.setColumnStretch(1,1)
        self.cloud=QLineEdit()
        self.cloud.setPlaceholderText('可选，本机实时 PointCloud2 JSON 文件')
        self.cloud.setToolTip('仅接受已对齐的 rua_lidar_flu 点云。留空时右图显示未接入，可切换相机深度。')
        self.cloud_button=QPushButton('选择文件')
        self.cloud_button.clicked.connect(self.choose_cloud)
        grid.addWidget(QLabel('激光点云'),5,0)
        grid.addWidget(self.cloud,5,1,1,2)
        grid.addWidget(self.cloud_button,5,3)
        for b in (self.browse,self.cloud_button):
            b.setObjectName('browse')
            b.setCursor(Qt.PointingHandCursor)
            icon(b,'folder','#476174',16)
        self.origin=QLabel(objectName='caption')
        self.origin.setTextFormat(Qt.PlainText)
        self.origin.setWordWrap(True)
        form.addWidget(self.origin)
        checks=card(box,'连接检查','scan')
        row=QHBoxLayout()
        row.setSpacing(8)
        checks.addLayout(row)
        self.labels=[]
        for s in c.STAGES:
            col=QVBoxLayout()
            col.setSpacing(3)
            name=QLabel(s);name.setAlignment(Qt.AlignCenter)
            name.setStyleSheet('font-weight:600;font-size:15px;')
            label=QLabel();label.setAlignment(Qt.AlignCenter)
            col.addWidget(name);col.addWidget(label)
            self.labels.append(label);row.addLayout(col,1)
        self.tip=QLabel();self.tip.setWordWrap(True);self.tip.setTextFormat(Qt.PlainText)
        self.tip.setMinimumHeight(22);checks.addWidget(self.tip)
        buttons=QHBoxLayout()
        box.addLayout(buttons)
        def button(title,fn):
            b=QPushButton(title);b.setCursor(Qt.PointingHandCursor)
            b.setAutoDefault(False);b.clicked.connect(fn);buttons.addWidget(b)
            return b
        self.stop=button('断开连接',self.disconnectReal)
        self.stop.setVisible(parent.target=='real')
        self.cancel=button('取消',self.reject)
        buttons.addStretch()
        self.test=button('测试连接',self.probe)
        self.store=button('保存',self.persist)
        self.join=button('连接只读',self.start)
        self.join.setObjectName('save')
        self.stop.setObjectName('clear')
        box.addStretch()
        self.fields=(self.picker,self.host,self.port,self.user,self.key,self.folder,self.browse)
        saved=c.load()
        if parent.target=='real':saved=getattr(parent.session.device.reader,'profile',saved)
        initial=saved or next((v for a,v in self.entries.items() if a.lower()=='g1'),c.Profile())
        self.picker.setCurrentIndex(max(0,self.picker.findData(initial.alias)))
        self.fill(initial)
        self.only.toggled.connect(self.changed)
        for f in self.fields[1:-1]:f.textChanged.connect(self.changed)
        self.cloud.textChanged.connect(self.changed)
        self.picker.activated.connect(self.pick)
        self.browse.clicked.connect(self.choose)
        if parent.target=='real':
            for i,(v,ok) in parent.session.stage_results.copy().items():
                self.paintStage(i,v if ok else '未通过',ok)
            if parent.session.problem:self.message(parent.session.problem,True)
            else:self.message('当前连接中，请先断开再测试其他配置。' if self.active else parent.reply.text(),not self.active)
        self.test.setEnabled(not self.active)
        self.join.setEnabled(not self.active)

    def fill(self,p):
        self.selected=p
        self.cloud.setText(p.cloud_path)
        for f,v in zip(self.fields[1:-1],(p.host,str(p.port),p.user,p.key,p.folder)):
            f.blockSignals(True);f.setText(v);f.blockSignals(False)
        self.changed()

    def pick(self,index):
        p=self.entries.get(self.picker.itemData(index),c.Profile())
        self.fill(p)

    def changed(self):
        p=self.selected
        if self.host.text().strip()!=p.host or self.port.text()!=str(p.port):
            self.picker.setCurrentIndex(0)
            self.selected=c.Profile()
        fp=self.selected.fingerprint
        self.origin.setText(('指纹别名  '+fp if fp else '按主机地址校验指纹')+'    ·    只保存配置和文件路径')
        for i in range(4):self.paintStage(i,'待测试',None)
        self.message('请先断开当前连接再测试。' if self.active else '测试只读状态，跳过相机。' if self.only.isChecked() else '测试会登录开发板并试取一帧。保存配置不会连接。')

    def choose(self):
        name,_=QFileDialog.getOpenFileName(self,'选择本机 SSH 密钥文件',str(Path.home()/'.ssh'))
        if name:self.key.setText(name)

    def choose_cloud(self):
        name,_=QFileDialog.getOpenFileName(self,'选择实时点云文件',str(Path.home()),'PointCloud2 (*.json)')
        if name:self.cloud.setText(name)

    def profile(self):
        try:
            if not self.port.text().isdigit():raise ValueError('请填写数字端口。')
            return c.Profile(self.host.text().strip(),int(self.port.text()),self.user.text().strip(),
                             self.key.text().strip(),self.folder.text().strip().rstrip('/'),
                             self.selected.alias,self.selected.fingerprint,self.cloud.text().strip()).validate()
        except (ValueError,OSError) as e:
            self.message(str(e) if isinstance(e,ValueError) else '无法读取文件路径。',True)

    def message(self,t,bad=False):
        self.tip.setText(t)
        self.tip.setStyleSheet('font-size:14px;color:'+('#a64e22' if bad else '#23766d')+';')

    def paintStage(self,i,label,ok):
        v=self.labels[i];v.setText(label)
        v.setStyleSheet('font-size:13px;color:'+('#65808a' if ok is None else '#057469' if ok else '#ab4716')+';')

    def persist(self):
        p=self.profile()
        if p:
            try:c.save(p)
            except (OSError,ValueError):
                self.message('保存失败，请检查文件路径和本机目录权限。',True)
                return
            self.message('配置已保存。当前连接保持不变。')
            return p

    def start(self):
        if self.active or self.reader:return
        p=self.persist()
        if p:
            self.desk.state_only=self.only.isChecked()
            if self.isWindow():
                self.accept()
                self.desk.open(False,p)
            else:self.joinRequested.emit(p)

    def disconnectReal(self):
        self.desk.selectTarget('off')
        self.active=False
        self.only.setEnabled(True)
        self.stop.hide()
        self.test.setEnabled(True);self.join.setEnabled(True)
        self.changed()
        self.message('已断开，可重新测试或连接。')

    def probe(self):
        if self.active or self.reader:return
        p=self.profile()
        if not p:return
        self.changed()
        try:reader=c.LightReader(p)
        except (ValueError,OSError):
            self.message('配置已变化，请重新核对。',True)
            return
        self.reader=reader
        reader.state_only=self.only.isChecked()
        self.only.setEnabled(False)
        for f in (*self.fields,self.test,self.join,self.store,self.stop,self.cloud,self.cloud_button):f.setEnabled(False)
        self.message('正在检查 '+p.address+'，取消可停止。')
        def worker():
            def report(i,label,ok=None):
                if not reader.closed.is_set():self.status.emit(reader,i,label,ok)
            try:
                reader.diagnose(ReadOnlyG1(reader),report)
                report(-1,'全部通过。测试会话已结束，连接只读后才会刷新。',True)
            except c.Issue as e:
                report(e.stage,'未通过',False)
                report(-1,str(e),False)
            except Exception:
                report(-1,'测试中断，请核对 OpenSSH 客户端和板端 Light 版本。',False)
            finally:reader.close()
        threading.Thread(target=worker,daemon=True).start()

    def receive(self,reader,i,label,ok):
        if self.reader is not reader:return
        if i>=0:self.paintStage(i,label,ok)
        else:
            self.reader=None
            self.only.setEnabled(True)
            self.message(label,not ok)
            for f in (*self.fields,self.test,self.join,self.store,self.stop,self.cloud,self.cloud_button):f.setEnabled(True)

    def cancelProbe(self):
        if self.reader:self.reader.close()
        self.reader=None

    def done(self,result):
        self.cancelProbe()
        super().done(result)
