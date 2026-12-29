"""Opt-in map dialog. Only a private subprocess receives simulation commands."""
import json
import math
from pathlib import Path
import re
import subprocess
import tempfile
import threading
import time

import numpy as np
from PyQt5.QtCore import Qt, QPointF, QRectF, pyqtSignal, QTimer
from PyQt5.QtGui import QImage, QPainter, QColor, QPen, QPolygonF
from PyQt5.QtWidgets import (QDialog, QWidget, QHBoxLayout, QVBoxLayout, QLabel,
                             QPushButton, QLineEdit, QPlainTextEdit)

OFFICE = "G1_20261229_101445_rebuilt"


def launch(folder):
    def linux(p):
        p=Path(p).resolve()
        if len(p.drive)!=2:
            raise ValueError("需要本地磁盘")
        return "/mnt/"+p.drive[0].lower()+p.as_posix()[2:]
    script=Path(__file__).resolve().parents[1]/"navigation/nav_sim.py"
    return subprocess.Popen(["wsl.exe","-d","Ubuntu-24.04","--exec","bash","-c",
        'set -e; ulimit -c 0; source /opt/ros/jazzy/setup.bash; exec python3 -B "$1" "$2"',
        "office_trial",linux(script),linux(folder)], stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,stderr=subprocess.STDOUT,creationflags=subprocess.CREATE_NO_WINDOW)


def parse(text):
    text=re.sub(r"\s+","",text).rstrip("。！!")
    if re.search("停|取消|别走",text):
        return dict(op="stop")
    if re.search("障碍|环境|前面|周围|进度|位置|在哪|状态",text):
        return dict(op="sense")
    num=r"(-?\d+(?:\.\d+)?)"
    m=re.fullmatch(r"(?:导航到|走到|改到|改成)"+num+"[,，]"+num,text)
    if m:
        return dict(op="go",x=float(m[1]),y=float(m[2]))
    m=re.fullmatch(r"(?:前进|再走|向前走|往前走)"+num+"(?:米|m)",text)
    if m and 0<float(m[1])<=3:
        return dict(op="relative",x=float(m[1]))
    from client.agent_walk import parse as walk_parse
    action=walk_parse(text)
    if action and action[0] in ("advance","remaining") and 0<action[1]<=3:
        return dict(op="relative",x=action[1])
    return None


def infer(transport,text,state):
    fields=dict(op=dict(type="string",enum=["go","relative","sense","stop","clarify"]),
                x=dict(type="number"),y=dict(type="number"),yaw=dict(type="number"))
    schema=dict(type="object",properties=fields,required=list(fields),additionalProperties=False)
    prompt=("你是办公室离线仿真 Agent。仅把明确的目标或改目标请求转为一个工具。"
            "go 为地图绝对坐标米，relative 为从当前仿真位置向前 x、向左 y 米，yaw 为弧度。"
            "环境或进度查询用 sense，取消用 stop。不确定、否定、多个动作或没有明确坐标距离用 clarify。"
            "不要猜测物体位置，未知区域不能通行。未使用数字填 0。")
    data={k:state[k] for k in ("pose","goal","sectors")}
    ans=transport(prompt,dict(instruction=text,simulation=data),schema)
    if (not isinstance(ans,dict) or set(ans)!=set(fields) or ans["op"] not in fields["op"]["enum"]
            or any(type(ans[k]) not in (int,float) or not math.isfinite(ans[k]) for k in ("x","y","yaw"))
            or abs(ans["yaw"])>math.pi or (ans["op"]=="relative" and math.hypot(ans["x"],ans["y"])>3)):
        raise ValueError("invalid tool")
    return ans


class OfficeMap(QWidget):
    clicked=pyqtSignal(float,float)

    def __init__(self):
        super().__init__()
        self.setMinimumSize(480,350)
        self.setCursor(Qt.CrossCursor)
        self.image=None
        self.state={}
        self.path=[]
        self.trail=[]
        self.center=(-1.15,3.28)
        self.span=6.

    def grid(self,g,meta):
        pixels=np.full((*g.shape,3),[36,53,73],np.uint8)
        pixels[g==254]=[220,234,240]
        pixels[g==0]=[107,133,157]
        h,w=g.shape
        self.image=QImage(pixels.data,w,h,w*3,QImage.Format_RGB888).copy()
        self.origin=meta["origin"][:2]
        self.res=meta["resolution"]
        self.update()

    def point(self,x,y,*_):
        return QPointF(self.width()/2+(x-self.center[0])*self.scale,
                       self.height()/2-(y-self.center[1])*self.scale)

    def mousePressEvent(self,e):
        if self.image and e.button()==Qt.LeftButton:
            self.clicked.emit(self.center[0]+(e.x()-self.width()/2)/self.scale,
                              self.center[1]-(e.y()-self.height()/2)/self.scale)

    def wheelEvent(self,e):
        self.span=max(3,min(40,self.span*(.8 if e.angleDelta().y()>0 else 1.25)))
        self.update()

    def paintEvent(self,event):
        p=QPainter(self)
        p.fillRect(self.rect(),QColor("#122236"))
        self.scale=self.width()/self.span
        if self.image is None:
            p.setPen(Qt.white)
            p.drawText(self.rect(),Qt.AlignCenter,"正在读取办公室点云")
            return
        x,y=self.origin
        p.drawImage(QRectF(self.point(x,y+self.image.height()*self.res),
                    self.point(x+self.image.width()*self.res,y)),self.image)
        p.setRenderHint(QPainter.Antialiasing)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#ec6a38"))
        r=max(1.3,self.scale*.013)
        for x,y in self.state.get("local",[]):
            p.drawEllipse(self.point(x,y),r,r)
        for line,color in ((self.path,"#1466ef"),(self.trail,"#00a780")):
            if len(line)>1:
                p.setPen(QPen(QColor(color),4))
                p.drawPolyline(QPolygonF([self.point(*pt) for pt in line]))
        if self.state.get("goal"):
            p.setPen(QPen(Qt.white,2))
            p.setBrush(QColor("#2366ef"))
            p.drawEllipse(self.point(*self.state["goal"]),8.,8.)
        if self.state.get("pose"):
            x,y,a=self.state["pose"]
            p.save()
            p.translate(self.point(x,y))
            p.rotate(-math.degrees(a))
            p.setPen(QPen(QColor("#008768"),2))
            p.setBrush(QColor(0,170,135,60))
            p.drawEllipse(QPointF(),.30*self.scale,.30*self.scale)
            p.setBrush(QColor("#008768"))
            p.drawPolygon(QPolygonF([QPointF(16,0),QPointF(-10,10),QPointF(-6,0),QPointF(-10,-10)]))
            p.restore()
        p.fillRect(12,12,285,32,QColor("#122236"))
        p.setPen(Qt.white)
        p.drawText(22,34,"地图坐标   +X 向右    +Y 向上    ·    仿真")
        p.fillRect(12,self.height()-52,int(self.scale)+24,42,QColor("#122236"))
        p.drawText(23,self.height()-33,"1 m")
        p.drawLine(24,self.height()-22,int(24+self.scale),self.height()-22)


class TrialDialog(QDialog):
    event_in=pyqtSignal(object)
    answer=pyqtSignal(int,object)

    def __init__(self,parent=None,*,replay=False):
        super().__init__(parent)
        self.setWindowTitle("地图与导航 · Nav2 离线仿真")
        self.resize(1140,710)
        self.setStyleSheet("""
          QDialog {background:#f3f6fa}
          QLabel,QPushButton,QLineEdit,QPlainTextEdit {font:14px 'Microsoft YaHei UI';color:#193554}
          QPushButton,QLineEdit,QPlainTextEdit {background:white;border:1px solid #cbd9e9;border-radius:6px;padding:8px}
          QPushButton:hover {background:#e3efff}
          QPushButton:disabled {color:#a0adbc}
          """)
        self.proc=None
        self.closed=False
        self.serial=0
        self.updated=0
        self.ready=False
        self.state={}
        outer=QVBoxLayout(self)
        outer.setContentsMargins(18,16,18,16)
        title=QLabel("办公室   /   G1 · 2026-12-29 10:14:45     ·     Nav2 离线仿真     ·     不连接真机")
        title.setStyleSheet("font-size:18px;font-weight:bold;padding:5px")
        outer.addWidget(title)
        row=QHBoxLayout()
        outer.addLayout(row,1)
        self.map=OfficeMap()
        row.addWidget(self.map,1)
        side=QWidget()
        side.setFixedWidth(320)
        box=QVBoxLayout(side)
        row.addWidget(side)
        self.status=QLabel("正在启动 Nav2 …")
        self.status.setStyleSheet("font-size:17px;font-weight:bold;color:#006d61")
        box.addWidget(self.status)
        self.details=QLabel("等待仿真位姿和局部代价地图")
        self.details.setMinimumHeight(137)
        box.addWidget(self.details)
        self.demo=QPushButton("导航到示例点  (−0.65, 3.15)")
        self.demo.clicked.connect(lambda:self.command(dict(op="go",x=-.65,y=3.15)))
        box.addWidget(self.demo)
        self.block=QPushButton("在前方添加模拟障碍")
        self.block.clicked.connect(lambda:self.command(dict(op="block")))
        box.addWidget(self.block)
        self.brake=QPushButton("停止仿真行走")
        self.brake.setStyleSheet("background:#c6313a;color:white;font-weight:bold")
        self.brake.clicked.connect(lambda:self.command(dict(op="stop")))
        box.addWidget(self.brake)
        box.addWidget(QLabel("Agent  ·  仿真回执"))
        self.log=QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(100)
        box.addWidget(self.log,1)
        box.addWidget(QLabel("输入「前进1米」「改到 -1.45,3.15」「停」"))
        self.entry=QLineEdit()
        self.entry.setPlaceholderText("前面有障碍吗？")
        self.entry.returnPressed.connect(self.ask)
        box.addWidget(self.entry)
        self.send=QPushButton("发送给仿真 Agent")
        self.send.clicked.connect(self.ask)
        box.addWidget(self.send)
        outer.addWidget(QLabel("点击浅色地面设置或修改目标   ·   滚轮缩放     |     深蓝 未知     灰蓝 障碍     橙点 局部禁行     蓝线 规划     绿线 实际轨迹"))
        for button in (self.demo,self.block,self.brake,self.send):
            button.setAutoDefault(False)
        self.map.clicked.connect(lambda x,y:self.command(dict(op="go",x=x,y=y)))
        self.event_in.connect(self.receive)
        self.answer.connect(self.decide)
        self.timer=QTimer(self)
        self.timer.timeout.connect(self.check)
        self.timer.start(300)
        self.check()
        if not replay:
            threading.Thread(target=self.worker,daemon=True).start()

    def worker(self):
        try:
            from client.map_data import default_root,load
            from client.map_products import occupancy,save_grid
            directory=default_root()/OFFICE
            g,meta,floor=occupancy(load(directory).cloud,.1)
            self.event_in.emit(dict(event="grid",data=(g,meta)))
            with tempfile.TemporaryDirectory(prefix="rua_nav_") as tmp:
                folder=Path(tmp)/"grid"
                save_grid(folder,g,meta,floor)
                if self.closed:
                    return
                with launch(folder) as proc:
                    self.proc=proc
                    if self.closed:
                        proc.stdin.close()
                    for line in proc.stdout:
                        if not self.closed and line.startswith(b"{"):
                            self.event_in.emit(json.loads(line))
                    proc.wait()
        except Exception as exc:
            if not self.closed:
                self.event_in.emit(dict(event="error",reason=str(exc)[:110]))
            return
        if not self.closed:
            self.event_in.emit(dict(event="error",reason="检查地图、WSL、Nav2 或是否重复打开"))

    def check(self):
        ok=self.ready and time.monotonic()-self.updated<1.2 and self.state.get("healthy",False)
        for button in (self.demo,self.block,self.send,self.entry):
            button.setEnabled(ok)
        if self.ready and not ok:
            self.status.setText("数据中断 · 暂停导航")

    def receive(self,d):
        if self.closed:
            return
        e=d["event"]
        if e=="grid":
            self.map.grid(*d["data"])
        elif e=="ready":
            self.ready=True
            self.log.appendPlainText("已连接本地 Nav2，使用模拟激光和仿真位姿。")
        elif e=="state":
            self.updated=time.monotonic()
            if "hits" in d:
                from client.front_observation import clusters
                d["sectors"]["front"]["regions"]=clusters(np.asarray(d["hits"]).reshape(-1,3))["candidate_regions"]
            self.map.state=self.state=d
            if not self.map.trail or self.map.trail[-1]!=d["pose"]:
                self.map.trail.append(d["pose"])
            self.map.trail=self.map.trail[-3000:]
            self.map.update()
            self.check()
            x,y,a=d["pose"]
            v,w=d["speed"]
            if d["healthy"]:
                self.status.setText("导航中" if d["goal"] else "就绪")
            self.block.setText("移除模拟障碍" if d["block"] else "在前方添加模拟障碍")
            self.details.setText(f"X   {x:.2f} m      Y   {y:.2f} m      {math.degrees(a):.1f}°\n"
                                 f"速度   {v:.2f} m/s     {w:.2f} rad/s\n"+self.sense())
        elif e=="path":
            self.map.path=d["points"]
        elif e=="sent":
            self.map.path=[]
            self.log.appendPlainText("请求目标  (%.2f, %.2f)"%tuple(d["goal"][:2]))
        elif e=="accepted":
            self.log.appendPlainText("Nav2 已接受目标")
        elif e=="stop":
            why={"replace":"改目标","user":"用户停止","blocked":"净空不足","stale":"数据中断",
                 "ARM_NOT_RELEASED":"上肢未释放","YAW_STOP":"偏航过大","LASER_STOP":"激光保护",
                 "STREAM_TIMEOUT":"速度断流"}.get(d["reason"],d["reason"])
            self.log.appendPlainText("仿真速度已归零 · "+why)
        elif e=="reject":
            self.log.appendPlainText("未执行 · "+dict(unsafe="未知、被占用或净空不足",duplicate="重复目标",
                unavailable="数据未就绪").get(d["reason"],d["reason"]))
        elif e=="result":
            self.serial+=1
            self.map.path=[]
            if self.state:
                self.receive(dict(self.state,pose=d["pose"],speed=d["speed"],goal=None))
            label="已到达" if d["reached"] else {0:"目标被拒绝",5:"已取消",6:"导航中止"}.get(d["status"],"未确认到达")
            self.log.appendPlainText(f"{label} · 距目标 {d['error']:.2f} m")
        elif e=="error":
            self.ready=False
            self.status.setText("仿真服务已退出")
            self.log.appendPlainText(d["reason"])
            self.check()


    def sense(self):
        def fmt(v):
            return "—" if v is None else f"{v:.2f} m"
        items=self.state["sectors"]
        n=items["front"].get("regions")
        count=f"前方 {n} 个回波区域（非物体数）" if n else "前方未形成可靠回波区域"
        return (count+"\n前方最近障碍  "+fmt(items["front"]["obstacle_m"])+
                "    未知  "+fmt(items["front"]["unknown_m"])+
                "\n左  "+fmt(items["left"]["obstacle_m"])+"     右  "+fmt(items["right"]["obstacle_m"])+
                "\n— 表示 3 m 内未观测到，不能确认畅通")

    def command(self,cmd):
        self.serial+=1
        op=cmd["op"]
        if self.closed or (op!="stop" and (not self.ready or time.monotonic()-self.updated>=1.2
                                          or not self.state.get("healthy"))):
            self.log.appendPlainText("等待有效地图状态")
            return
        if op=="sense":
            self.log.appendPlainText(self.details.text())
            return
        if op=="clarify":
            self.log.appendPlainText("请给出明确距离或地图坐标。")
            return
        if self.proc and self.proc.poll() is None:
            try:
                self.proc.stdin.write((json.dumps(cmd,allow_nan=False)+"\n").encode())
                self.proc.stdin.flush()
            except (OSError,ValueError):
                self.log.appendPlainText("发送失败，未确认执行。")

    def ask(self):
        text=self.entry.text().strip()
        self.entry.clear()
        if not text:
            return
        self.log.appendPlainText("› "+text)
        cmd=parse(text)
        if cmd:
            self.command(cmd)
            return
        cfg=getattr(getattr(getattr(self.parent(),"shell",None),"agent",None),"model_config",None)
        if not cfg:
            self.command(dict(op="clarify"))
            return
        self.serial+=1
        ticket,state=self.serial,self.state
        def run():
            try:
                import ai_settings
                result=infer(ai_settings.get_transport(expected=cfg),text,state)
            except Exception:
                result=dict(op="clarify")
            try:
                self.answer.emit(ticket,result)
            except RuntimeError:
                pass
        threading.Thread(target=run,daemon=True).start()

    def decide(self,ticket,cmd):
        if not self.closed and ticket==self.serial:
            self.command(cmd)

    def done(self,code):
        if not self.closed:
            self.closed=True
            self.serial+=1
            self.timer.stop()
            if self.proc:
                try:
                    self.proc.stdin.close()
                except OSError:
                    pass
        super().done(code)
