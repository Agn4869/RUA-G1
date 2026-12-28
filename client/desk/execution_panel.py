"""Scrollable, local execution receipts. Events come from the desktop, never a transport."""
from PyQt5.QtCore import Qt, QRectF, QPointF, QSize, QTimer, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QPainter, QPen, QPainterPath
from PyQt5.QtWidgets import (QWidget, QFrame, QLabel, QVBoxLayout, QHBoxLayout,
                             QAbstractButton, QPushButton, QScrollArea, QSizePolicy)
import re


_GRAY, _ACTIVE, _WARNING = '#656e77', '#334352', '#94472e'
_API = ('api_request','api_sent','api_result','decision')
_UNRESOLVED = ('denied','unknown','failed','stopped')
_NAMES = {
    'decision':'模型选择', 'request':'请求', 'scope':'核对视野', 'api_request':'请求 API', 'api_sent':'API 已发送', 'api_result':'API 已返回',
    'selected':'已选择', 'sending':'发送中', 'received':'已接收', 'running':'执行中',
    'feedback':'回执', 'denied':'拒绝', 'unknown':'结果未知', 'failed':'失败',
    'stopped':'已停止', 'answer':'回复', 'done':'本轮结束'
}
_STYLE = """
QFrame#logSurface {background:white;border:1px solid #e2e6ef;border-radius:23px;}
QFrame#logSurface QLabel {font-family:"Microsoft YaHei UI";color:#1e2531;font-size:14px;}
QFrame#logSurface QLabel#logTitle {font-size:17px;font-weight:700;}
QFrame#logSurface QLabel#empty {font-size:14px;color:#6a7a90;}
QFrame#logSurface QLabel#receipt {background:white;color:#526070;padding:1px 4px 12px 0;font-size:13px;}
QFrame#logSurface QPushButton {border:0;border-radius:14px;font-size:13px;color:#596575;font-weight:400;background:transparent;padding:0 10px;}
QFrame#logSurface QPushButton:hover {background:#f2f4f6;}
QFrame#logSurface QPushButton#dismiss {font-size:21px;font-weight:400;color:#58667c;background:transparent;padding:0;}
QFrame#logSurface QPushButton#dismiss:hover {background:#e2e7ef;color:#202634;}
QFrame#logSurface QScrollArea, QWidget#logBody {background:white;border:0;}
QFrame#logSurface QScrollBar:vertical {width:7px;background:transparent;}
QFrame#logSurface QScrollBar::handle:vertical {background:#d3dbe5;border-radius:3px;min-height:26px;}
QFrame#logSurface QScrollBar::add-line:vertical, QFrame#logSurface QScrollBar::sub-line:vertical {height:0;}
QFrame#logSurface QScrollBar::add-page:vertical, QFrame#logSurface QScrollBar::sub-page:vertical {background:transparent;}
"""


def _font(size,bold=False):
    f=QFont('Microsoft YaHei UI')
    f.setPixelSize(size)
    f.setBold(bold)
    f.setStyleStrategy(QFont.PreferAntialias|QFont.NoSubpixelAntialias)
    return f


_PRIVATE=re.compile(
    r'(?i)(https?://|[a-z]:[\\/]|data:image|-----BEGIN |authorization\s*[:=]|'
    r'(?:sk|rk)-[a-z0-9_-]{8,}|\bbearer\s+\S+|(?:api[_ -]?key|password|secret|access[_ -]?token|'
    r'密钥|密码|令牌)\s*["\x27]?\s*[:：=]|[\w.+-]+@[\w.-]+\.[a-z]{2,}|(?:\d{1,3}\.){3}\d{1,3}|[a-z0-9+/=_-]{96,})')


def _clean(value):
    text=str(value or '')
    return '内容已隐藏' if _PRIVATE.search(text) else text


def draw_line_icon(p,kind,x,y,color='#7e878f'):
    """Small unfilled, round-ended strokes in a 16 px square."""
    p.save()
    p.translate(x,y)
    p.setPen(QPen(QColor(color),1.2,Qt.SolidLine,Qt.RoundCap,Qt.RoundJoin))
    p.setBrush(Qt.NoBrush)
    def line(*v):
        path=QPainterPath(QPointF(*v[:2]))
        for i in range(2,len(v),2):path.lineTo(*v[i:i+2])
        p.drawPath(path)
    if kind=='screen':
        p.drawRoundedRect(QRectF(.9,1.5,14.2,10.3),1.8,1.8)
        line(8,12,8,14.6);line(5.5,14.6,10.5,14.6)
    elif kind=='eye':
        path=QPainterPath(QPointF(.7,8))
        path.cubicTo(4.3,.9,11.7,.9,15.3,8)
        path.cubicTo(11.7,15.1,4.3,15.1,.7,8)
        p.drawPath(path)
        p.drawEllipse(QPointF(8,8),2.2,2.2)
    elif kind=='reply':
        path=QPainterPath()
        path.addRoundedRect(QRectF(1,1.9,14,10.7),2.6,2.6)
        p.drawPath(path)
        line(4,12.7,3.6,14.9,7,12.7);line(4,5.7,12,5.7);line(4,8.8,9,8.8)
    elif kind=='sent':
        line(1,6.4,15,1.1,10.1,15,7.1,9.2,1,6.4);line(7.1,9.2,15,1.1)
    elif kind=='inbox':
        line(8,1.4,8,10.3);line(4.8,7.2,8,10.3,11.2,7.2)
        path=QPainterPath(QPointF(1.4,9.2))
        path.lineTo(1.4,12.4);path.quadTo(1.4,14.3,3.3,14.3)
        path.lineTo(12.7,14.3);path.quadTo(14.6,14.3,14.6,12.4)
        path.lineTo(14.6,9.2)
        p.drawPath(path)
    else:
        p.drawEllipse(QPointF(8,8),7,7)
        if kind=='clock':line(8,3.7,8,8.1,5.7,10.4)
        elif kind=='check':line(4.6,8.2,7.1,10.6,11.5,5.7)
        elif kind=='stop':line(4.7,8,11.3,8)
        elif kind=='error':line(8,4.2,8,8.7);line(8,11.3,8,11.6)
        else:line(8,4.3,8,11.3);line(5.3,8.7,8,11.4,10.7,8.7)
    p.restore()


def _completed(title,summary):
    if any(word in summary for word in ('没有移动','未重复','已经提着','无需移动','未执行')):
        return summary.rstrip('。')
    if title.startswith('前往'):return '路线结束，已看到目标区域'
    return {'提起果篮':'头部深度显示果篮离桌','打开冰箱门':'头部画面显示门已打开',
            '放回果篮':'头部深度显示果篮接近桌面','关闭冰箱门':'头部画面显示门已合上',
            '挥手致意并回位':'关节回读确认挥手并回位',
            '抬右臂并回位':'已确认右臂抬起并回位','查看状态':'已读取仿真状态',
            '切换视角':'已切换观察视角','采集状态样本':'已采集状态样本',
            '运控与权限预检':'已完成运控与权限预检'}.get(title,'已确认'+title)


class _Entry(QAbstractButton):
    """One selectable timeline header, not one widget per progress sample."""
    def __init__(self,kind,turn,step):
        super().__init__()
        self.kind,self.turn,self.step=kind,turn,step
        self.folded=False
        self.ended=False
        self.compressed=''
        self.events=[]
        self.setCheckable(True)
        self.setCursor(Qt.PointingHandCursor)
        self.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Fixed)
        self.setFocusPolicy(Qt.StrongFocus)
        self.setToolTip('收起或展开本轮记录' if kind=='request' else '展开或收起原始记录')
        self.toggled.connect(self._toggle)
        self.details=QLabel()
        self.details.setObjectName('receipt')
        self.details.setTextFormat(Qt.PlainText)
        self.details.setWordWrap(True)
        self.details.setTextInteractionFlags(Qt.TextSelectableByMouse|Qt.TextSelectableByKeyboard)
        self.details.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Preferred)
        self.details.hide()
        self.setFixedHeight(45)

    def _toggle(self,opened):
        if self.kind=='request':
            self.folded=opened
            self._arrange()
            self.update()
            return
        if opened:self._details()
        self.details.setVisible(opened)
        self.update()

    def _details(self):
        paragraphs=[]
        for e in self.events:
            phase=_NAMES.get(e['phase'],e['phase'])
            heading=e['ts']+'   '+phase
            if e['title'] and e['title']!=phase and (self.kind!='step' or not paragraphs):
                heading+='   '+e['title']
            parts=[heading]
            for field in ('summary','detail'):
                value=e[field]
                if value and value not in parts and value!=phase:parts.append(value)
            paragraphs.append('\n'.join(parts))
        self.details.setText('\n\n'.join(paragraphs))

    def record(self,event):
        if self.events:
            prev=self.events[-1]
            if event==prev:return
            # Keep independent API calls and distinct physical receipts, even
            # when their text matches. Only continuous progress is ephemeral.
            if event['phase']=='running' and prev['phase']=='running':
                self.events.pop()
        self.events.append(event)
        self._arrange()
        if self.isChecked() and self.kind!='request':self._details()
        self.update()

    def _arrange(self):
        first,last=self.events[0],self.events[-1]
        phase=last['phase']
        title=first['title'] or '本步操作'
        self.phase=phase
        self.time=last['ts']
        icon='screen'
        color=_GRAY
        if self.kind=='request':
            q=first['summary'] if title in ('请求','我的请求') else title+first['summary']
            label=f'第 {self.turn} 轮 · '+(self.compressed+' · ' if self.folded and self.compressed else '')+q
            self.setToolTip(first['ts']+'   '+(first['detail'] or q)+'\n点击收起或展开本轮记录')
        elif self.kind=='scope':
            icon='eye'
            label='已核对目标视野' if last['detail'] and '无当前观测' not in last['detail'] else '已核对本轮动作范围'
        elif self.kind=='api':
            desc=first['summary']
            subject=('动作范围' if '动作' in desc else '工具回执' if '回执' in desc
                     else '本次文字' if '文字' in desc else '对话请求')
            if phase=='decision':
                icon,label='reply',last['summary']
            elif phase=='api_request':
                icon,label,color='clock','正在准备'+subject,_ACTIVE
            elif phase=='api_sent':
                icon,label,color='sent','已发送'+subject,_ACTIVE
            else:
                status=re.search(r'HTTP\s+(\d{3})',last['summary'])
                if status and status[1]!='200':
                    icon,label,color='error','接口返回错误 · HTTP '+status[1],_WARNING
                else:
                    icon,label='inbox','已收到接口响应'
                    if subject=='工具回执':label='已收到回执复核响应'
        elif self.kind=='step':
            if phase=='feedback':
                icon,label='check',_completed(title,last['summary'])
            elif phase in _UNRESOLVED:
                label={'denied':'已阻止','unknown':'尚未确认','failed':'执行失败 · ','stopped':'已停止'}[phase]+title
                icon,color='stop' if phase in ('denied','stopped') else 'error',_WARNING
            else:
                prefix={'selected':'已选择','sending':'正在提交','received':'已接收','running':'正在'}
                label=prefix.get(phase,'正在核对')+title
                icon,color='sent' if phase=='sending' else 'clock',_ACTIVE
        else:
            outcome=next((e for e in reversed(self.events) if e['phase'] in _UNRESOLVED),None)
            answer=next((e for e in reversed(self.events) if e['phase']=='answer'),None)
            if outcome:
                p=outcome['phase']
                reason=outcome['title']
                label={'denied':'已阻止执行','failed':'未确认完成','unknown':'执行结果未知',
                       'stopped':'已停止本轮任务'}[p]
                if reason and reason not in label:label+=' · '+reason
                icon,color='stop' if p in ('denied','stopped') else 'error',_WARNING
            elif answer:
                icon='reply'
                label='已回复，未执行动作' if '无动作' in answer['title'] else '已收到模型答复'
            else:
                icon,label='clock','本轮已结束'
        if self.ended and phase in ('api_request','selected','sending','received','running'):
            icon,color='error',_WARNING
            label='未确认请求发送' if self.kind=='api' else '未确认完成 · '+title
        self.symbol,self.color=icon,color
        self.title=' '.join(label.split())
        self.setAccessibleName(self.title)
        self.setAccessibleDescription('点击折叠或展开本轮' if self.kind=='request' else '点击查看时间和完整记录')

    def paintEvent(self,event):
        if not self.events:return
        p=QPainter(self)
        p.setRenderHints(QPainter.Antialiasing|QPainter.TextAntialiasing)
        w,h=self.width(),self.height()
        hover=self.underMouse() or self.hasFocus()
        if hover:
            p.fillRect(self.rect(),QColor('#f7f8fa'))
        draw_line_icon(p,self.symbol,13,(h-16)/2,self.color if self.color!=_GRAY else '#7e878f')
        p.setPen(QColor(self.color))
        p.setFont(_font(16))
        fm=p.fontMetrics()
        text=fm.elidedText(self.title,Qt.ElideRight,max(1,w-64))
        p.drawText(QRectF(40,0,w-62,h),Qt.AlignVCenter|Qt.AlignLeft,text)
        if self.kind=='request' or hover or self.isChecked() or len(self.events)>1 or text!=self.title:
            p.setPen(QPen(QColor('#879099'),1.2,Qt.SolidLine,Qt.RoundCap))
            x=min(w-11,40+fm.horizontalAdvance(text)+11)
            if self.folded:
                p.drawLine(QPointF(x-2,h/2-4),QPointF(x+2,h/2))
                p.drawLine(QPointF(x+2,h/2),QPointF(x-2,h/2+4))
            else:
                dy=-1.8 if self.isChecked() else 1.8
                p.drawLine(QPointF(x-4,h/2-dy),QPointF(x,h/2+dy))
                p.drawLine(QPointF(x,h/2+dy),QPointF(x+4,h/2-dy))
        p.end()


class ExecutionPanel(QWidget):
    closeRequested=pyqtSignal()
    _posted=pyqtSignal(dict)

    def __init__(self,parent=None):
        super().__init__(parent)
        self.setStyleSheet(_STYLE)
        self.setMinimumSize(220,136)
        self.setSizePolicy(QSizePolicy.Preferred,QSizePolicy.Expanding)
        outer=QVBoxLayout(self)
        outer.setContentsMargins(0,0,0,0)
        frame=QFrame(objectName='logSurface')
        outer.addWidget(frame)
        layout=QVBoxLayout(frame)
        layout.setContentsMargins(11,8,10,18)
        layout.setSpacing(0)
        header=QHBoxLayout()
        header.setContentsMargins(9,5,6,8)
        header.setSpacing(8)
        header.addWidget(QLabel('执行记录',objectName='logTitle'))
        header.addStretch()
        self.latest=QPushButton('回到最新')
        self.latest.setFixedHeight(28)
        self.latest.setCursor(Qt.PointingHandCursor)
        self.latest.hide()
        self.latest.clicked.connect(self._bottom)
        header.addWidget(self.latest)
        self.dismiss=QPushButton('×',objectName='dismiss')
        self.dismiss.setFixedSize(28,28)
        self.dismiss.setCursor(Qt.PointingHandCursor)
        self.dismiss.setToolTip('关闭执行记录')
        self.dismiss.setAccessibleName('关闭执行记录')
        self.dismiss.clicked.connect(self.closeRequested.emit)
        header.addWidget(self.dismiss)
        layout.addLayout(header)
        self.empty=QLabel('发送消息后，\n可在这里查看执行进度和回执。',objectName='empty')
        self.empty.setAlignment(Qt.AlignCenter)
        self.empty.setWordWrap(True)
        layout.addWidget(self.empty,1)
        self.scroll=QScrollArea()
        self.scroll.setWidgetResizable(True)
        self.scroll.setFrameShape(QFrame.NoFrame)
        self.scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.scroll.setMinimumHeight(0)
        self.scroll.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Ignored)
        body=QWidget(objectName='logBody')
        self.rows=QVBoxLayout(body)
        self.rows.setContentsMargins(0,0,1,0)
        self.rows.setSpacing(0)
        self.rows.addStretch()
        self.scroll.setWidget(body)
        layout.addWidget(self.scroll,1)
        self.scroll.hide()
        self.entries={}
        self._api_index={}
        self._turns={}
        self._current=None
        self._posted.connect(self._receive)
        bar=self.scroll.verticalScrollBar()
        bar.valueChanged.connect(self._position)
        bar.rangeChanged.connect(self._position)
        self._follow=QTimer(self)
        self._follow.setSingleShot(True)
        self._follow.timeout.connect(self._bottom)

    def sizeHint(self):
        return QSize(318,600)

    def minimumSizeHint(self):
        return QSize(220,136)

    def _position(self,*args):
        bar=self.scroll.verticalScrollBar()
        self.latest.setVisible(bar.maximum()-bar.value()>18)

    def _bottom(self):
        bar=self.scroll.verticalScrollBar()
        bar.setValue(bar.maximum())

    def push(self,event):
        """Safe from either worker or GUI threads. Snapshot before queueing."""
        self._posted.emit(dict(event))

    def _receive(self,e):
        turn,step=int(e['turn']),int(e['step'])
        phase=e['phase']
        if phase=='request':kind='request'
        elif phase=='scope' or (phase=='api_result' and e.get('title')=='本轮动作范围'):kind='scope'
        elif phase in _API:kind='api'
        elif phase in ('answer','done') or not step:kind='final'
        else:kind='step'
        index=step if kind=='step' else 0
        if kind=='api':
            index=self._api_index.get(turn,0)
            if phase=='api_request' and (turn,kind,index) in self.entries:index+=1
            self._api_index[turn]=index
        key=(turn,kind,index)
        if not self.entries:
            self.empty.hide()
            self.scroll.show()
        bar=self.scroll.verticalScrollBar()
        follow=bar.maximum()-bar.value()<=18 or self._follow.isActive()
        if key not in self.entries:
            if kind=='request' and self.entries:
                if self._current is not None:
                    previous=self.entries.get((self._current,'request',0))
                    if previous and not previous.isChecked() and follow:
                        previous.setChecked(True)
                line=QFrame()
                line.setFixedHeight(1)
                line.setStyleSheet('background:#e7ecf3;border:0;')
                self.rows.insertSpacing(self.rows.count()-1,11)
                self.rows.insertWidget(self.rows.count()-1,line)
                self.rows.insertSpacing(self.rows.count()-1,6)
            entry=_Entry(kind,turn,step)
            self.entries[key]=entry
            self._turns.setdefault(turn,[]).append(entry)
            if kind=='request':
                self._current=turn
                entry.toggled.connect(lambda folded,t=turn:self._fold(t,folded))
            else:
                entry.toggled.connect(lambda opened,r=entry:self._reveal(r,opened))
            self.rows.insertWidget(self.rows.count()-1,entry)
            details=QHBoxLayout()
            details.setContentsMargins(40,0,7,0)
            details.addWidget(entry.details)
            self.rows.insertLayout(self.rows.count()-1,details)
        row=self.entries[key]
        row.record({k:_clean(e.get(k)) for k in ('phase','title','summary','detail','ts')})
        if kind=='final':
            for other in self._turns[turn]:
                if other.kind in ('api','step') and not other.ended:
                    other.ended=True
                    other._arrange()
                    other.update()
        header=self.entries.get((turn,'request',0))
        if header and header.folded:
            self._fold(turn,True)
        if follow:self._follow.start(0)

    def _fold(self,turn,folded):
        header=self.entries[turn,'request',0]
        rows=[r for r in self._turns[turn] if r is not header]
        if not folded:
            request=header.events[0]
            text=request['detail'] or (request['summary'] if request['title'] in ('请求','我的请求')
                                       else request['title']+request['summary'])
            header.details.setText(request['ts']+'   原始请求\n'+_clean(text))
        header.details.setVisible(not folded)
        for row in rows:
            row.setVisible(not folded)
            row.details.setVisible(not folded and row.isChecked())
        if folded:
            issues=[e['phase'] for row in rows for e in row.events if e['phase'] in _UNRESOLVED]
            finished=sum(row.kind=='step' and row.phase=='feedback' for row in rows)
            last=rows[-1] if rows else header
            if issues:summary={'failed':'未完成','denied':'已阻止','unknown':'未确认','stopped':'已停止'}[issues[-1]]
            elif last.kind=='final':summary='已回复' if any(e['phase']=='answer' for e in last.events) else '已结束'
            else:summary=last.title if last is not header else ''
            if finished:
                total=sum(row.kind=='step' for row in rows)
                if issues:summary=f'{finished}/{total} 步 · '+summary
                elif last.kind=='final':summary=f'已确认 {finished} 步'
            header.compressed=summary
        header._arrange()
        header.update()

    def _reveal(self,row,opened):
        if not opened:return
        self._follow.stop()
        def reveal():
            if not row.isChecked():return
            y=row.y()
            bar=self.scroll.verticalScrollBar()
            bottom=row.details.y()+row.details.height()
            height=self.scroll.viewport().height()
            if y<bar.value() or bottom>bar.value()+height:
                bar.setValue(max(0,min(y,bottom-height) if y>=bar.value() else y))
        QTimer.singleShot(0,reveal)
