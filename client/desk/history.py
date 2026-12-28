from PyQt5.QtWidgets import (QScrollArea,QVBoxLayout,QHBoxLayout,QWidget,QLabel,
                              QPushButton,QSizePolicy,QFrame)
from PyQt5.QtCore import Qt,QTimer
from symbols import glyph

class Conversation(QScrollArea):
    def __init__(self):
        super().__init__()
        self.setWidgetResizable(True)
        self.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.setFrameShape(QFrame.NoFrame)
        self.setStyleSheet("""
        QScrollArea,QWidget#turns{background:white;border:0;}
        QScrollBar:vertical{width:8px;background:white;margin:0;}
        QScrollBar::handle:vertical{background:#d1d1d8;min-height:26px;border-radius:4px;}
        QScrollBar::add-line:vertical,QScrollBar::sub-line:vertical{height:0;}
        QScrollBar::add-page:vertical,QScrollBar::sub-page:vertical{background:transparent;}
        QLabel#question{color:#005bb8;background:#e8f2ff;padding:8px 14px;border-radius:13px;font-size:14px;font-weight:500;}
        QLabel#message{font-size:14px;color:#1d1d1f;padding:4px;}
        QLabel#speaker{color:#0066d5;font-size:12px;font-weight:600;background:#e8f2ff;padding:4px 9px;border-radius:8px;}
        QLabel#details{font-size:13px;background:#f5f5f7;border-radius:10px;padding:10px;color:#48484f;}
        QPushButton#more{color:#585862;font-size:13px;background:white;padding:4px 8px;border-radius:7px;}
        QPushButton#more:hover{background:#efeff4;}
        """)
        self.turns=[]
        body=QWidget();body.setObjectName('turns')
        self.col=QVBoxLayout(body)
        self.col.setContentsMargins(0,3,9,5)
        self.col.setSpacing(9)
        self.col.addStretch()
        self.setWidget(body)
    def follow(self):
        def down():
            bar=self.verticalScrollBar()
            bar.setValue(bar.maximum())
        QTimer.singleShot(0,down)
        QTimer.singleShot(80,down)
    def resizeEvent(self,event):
        super().resizeEvent(event)
        if hasattr(self,'turns'):self.follow()
    def line(self,text,name):
        l=QLabel(text)
        l.setTextFormat(Qt.PlainText)
        l.setObjectName(name)
        l.setWordWrap(True)
        l.setTextInteractionFlags(Qt.TextSelectableByMouse)
        return l
    def question(self,text):
        row=QHBoxLayout()
        row.addStretch()
        q=self.line(text,'question')
        q.setMaximumWidth(max(330,self.viewport().width()*2//3))
        if len(text)<=26:
            q.setWordWrap(False)
            q.setSizePolicy(QSizePolicy.Minimum,QSizePolicy.Preferred)
        else:
            q.setMinimumWidth(min(520,q.maximumWidth()))
        row.addWidget(q)
        self.col.addLayout(row)
        self.follow()
    def answer(self,text,evidence=(),source='模拟'):
        row=QHBoxLayout();row.setSpacing(10)
        badge=self.source.replace('办公室模拟','仿真')
        if evidence and 'API 成功' in evidence[0]:
            badge+=' · '+('AI' if evidence[0].startswith('模型回复') else evidence[0].split(' · ')[0])
        who=self.line('RUA  /  '+badge,'speaker')
        who.setWordWrap(False)
        row.addWidget(who,0,Qt.AlignTop)
        msg=self.line(text,'message')
        row.addWidget(msg,1)
        btn=QPushButton('依据')
        btn.setIcon(glyph('down','#63788d',14))
        btn.setObjectName('more')
        btn.setCursor(Qt.PointingHandCursor)
        btn.setCheckable(True)
        row.addWidget(btn)
        self.col.addLayout(row)
        extra=self.line(source+'   ·   '+'\n'.join(evidence),'details')
        extra.hide()
        self.col.addWidget(extra)
        def expand(opened):
            btn.setText('收起' if opened else '依据')
            extra.setVisible(opened)
            if opened:QTimer.singleShot(30,lambda:self.ensureWidgetVisible(extra,0,5))
        btn.toggled.connect(expand)
        self.turns.append((msg,btn,extra))
        self.follow()
