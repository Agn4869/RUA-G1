"""Text commands in the existing Robot Agent. Only owns an embedded MuJoCo trial."""
import json
import re
import threading
import time
from PyQt5.QtCore import QObject,pyqtSignal
from client import walk_tools
from client.desk.task_manager import TaskManager


def parse(text,active=False):
    text=re.sub(r"\s+","",text.lower()).rstrip("！。!，,")
    if active and text in ("停","停止","立即停","立即停止","停下","停下来","暂停","取消","停止行走","取消行走","停止任务","急停","stop"):
        return "cancel",None
    if active and text in ("进度","走了多远","还剩多远","状态","行走状态"):
        return "status",None
    m=re.fullmatch(r"(?:请)?(?:仿真)?(?:连续)?(前进|往前走|向前走|直走|改成|改为|目标改成|目标改为|再走)(?:前进|走)?(半|[零一二两三四五六七八九0-9]+(?:[点.][零一二三四五六七八九0-9]+)?)(米|厘米|m|cm)",text)
    if not m:
        return None
    action,num,unit=m.groups()
    if action.startswith(("改","目标")):
        op="amend"
    elif action=="再走":
        op="remaining"
    else:
        op="advance"
    meters=.5 if num=="半" else float(num.translate(str.maketrans("零一二两三四五六七八九点","01223456789.")))
    return op,meters/(100 if unit in ("cm","厘米") else 1)


class AgentWalk(QObject):
    response=pyqtSignal(int,object)
    observed=pyqtSignal(int,object)

    def __init__(self,shell):
        super().__init__()
        self.shell=shell
        self.epoch=0
        self.pending=None
        self.response.connect(self.receive)
        self.observed.connect(self.show_front)
        self.view=None
        self.task=None
        self.ticket=None
        self.serial=0
        self.changes=[]

    @property
    def active(self):
        return self.ticket is not None

    def log(self,message,text=None):
        w=self.shell
        h=w.sim.history
        previous=h.source
        h.source="连续行走仿真"
        if text:
            h.question(text)
        h.answer(message,[json.dumps(self.view.trial.status(),ensure_ascii=False)] if self.view else [],h.source)
        h.source=previous
        w.status.setText(message)
        if self.view and self.view.isVisible():
            self.view.message.setText(message)

    def invalidate(self):
        self.epoch+=1
        self.pending=None

    def cancel(self):
        self.invalidate()
        if self.active:
            self.task.cancel()
            self.view.cancel()

    def finish(self,status):
        if not self.active or status["id"]!=self.serial:
            return
        self.invalidate()
        reason=status["reason"]
        final="unknown" if status["state"]=="fault" else "verified" if reason=="arrived" else "stopped"
        receipt=dict(status,changes=self.changes)
        if final=="unknown" and self.task.cancelled:
            # No stop confirmation. Do not mark cancellation as successfully stopped.
            self.task=None
        else:
            self.task.finish(self.ticket,final,receipt)
        self.ticket=None
        msg={"arrived":"到达","passed":"新目标已越过，已停止，未倒退","missed":"已停止，未达到目标精度",
             "cancelled":"取消并停稳","drift":"偏离目标，已停步","blocked":"模拟障碍，已停步",
             "stale":"输入超时，已停步","focus":"失焦，已停步","timeout":"超时，已停步"}.get(reason,"未确认停稳")
        self.log(f"仿真{msg} · 前向 {status['forward_m']:.2f} 米，左向 {status['left_m']:+.2f} 米")

    def prepare(self):
        from client.walk_trial import TrialDialog
        from PyQt5.QtWidgets import QLabel,QWidget
        w=self.shell
        if self.view is None:
            panel=TrialDialog(w,embedded=True)
            panel.message=QLabel()
            panel.message.setWordWrap(True)
            panel.layout().insertWidget(1,panel.message)
            panel.layout().setStretch(2,1)
            panel.receipt.connect(self.finish)
            self.slot=QWidget()
            w.content.addWidget(self.slot)
            w.layout().insertWidget(w.layout().indexOf(w.work)+1,panel,1)
            self.view=panel
        elif self.view.trial.state=="fault":
            self.view.initialize()

        if w.section!=0 or w.skills:
            w.route(0)
        if w.drawer.isVisible():
            w.showHistory()
        w.content.setCurrentWidget(self.slot)
        w.work.hide()
        self.view.show()
        w.entry.setFocus()
        w.entry.setPlaceholderText("改成 1 米 · 再走 0.5 米 · 进度 · 停")
        w.back.setVisible(True)

    def ask_front(self,text):
        from client.front_observation import question
        if not question(text):
            return False
        w=self.shell
        if w.pages.currentIndex()!=1:
            self.log("仿真没有实时雷达。查询历史记录请明确提到 SLAM 地图。",text)
            if not w.drawer.isVisible():
                w.showHistory()
            return True
        self.invalidate()
        epoch=self.epoch
        r=w.real
        h=w.real_history
        h.question(text)
        if not w.drawer.isVisible():
            w.showHistory()
        if (not r.active or not r.online or not r.token or r.running or r.st.get("busy")
                or not r.st.get("lidar") or "lidar" in r.st.get("camera_stale",())):
            h.answer("当前没有可查询的新鲜雷达快照，无法判断前方。",[],"雷达")
            return True
        port,token,generation=r.port,r.token,r.generation
        started=time.monotonic()
        def read():
            try:
                from lab_panel import post
                from client.lab_lidar import aligned
                from client.map_data import snapshot
                from client.front_observation import clusters
                result=clusters(aligned(snapshot(post(port,token,"lidar",{},timeout=.8))))
            except Exception:
                result=None
            try:
                self.observed.emit(epoch,(generation,started,result))
            except RuntimeError:
                pass
        threading.Thread(target=read,daemon=True).start()
        return True

    def show_front(self,epoch,payload):
        from client.front_observation import describe_front
        generation,started,result=payload
        w=self.shell
        if epoch!=self.epoch or w.pages.currentIndex()!=1:
            return
        if (not w.real.online or generation!=w.real.generation or time.monotonic()-started>.8
                or w.real.running or w.real.st.get("busy")):
            result=None
        w.real_history.answer(describe_front(result),[json.dumps(result,ensure_ascii=False)],"雷达")

    def agent_page(self):
        w=self.shell
        return w.content.currentWidget() is w.agent or bool(self.view and self.view.isVisible())

    def plan(self,text,map_query=False):
        w=self.shell
        cfg=w.agent.model_config
        if not cfg:
            self.log("请在仿真 Robot Agent 页面开启 AI，或直接输入明确距离。",text)
            if not w.drawer.isVisible():
                w.showHistory()
            return True
        status=self.view.trial.status() if self.view else dict(simulation=True,state="idle")
        record=None
        if map_query:
            page=getattr(w,"map_page",None)
            if page and page.source.currentIndex()!=1 and page.scene.record and not page.session:
                record=page.scene.record
                elapsed=page.scene.elapsed
            if not record:
                self.log("请先在地图与导航中打开要查询的回放，再返回 Robot Agent。",text)
                if not w.drawer.isVisible():
                    w.showHistory()
                return True
        self.invalidate()
        epoch=self.epoch
        self.pending=(text,cfg,self.ticket,status.get("revision"),map_query)
        self.log("正在分析历史地图" if map_query else "模型正在选择仿真行走工具",text)
        def run():
            try:
                import ai_settings
                transport=ai_settings.get_transport(expected=cfg)
                if map_query:
                    from client.map_context import describe,explain
                    summary=describe(record,elapsed)
                    result=("map",0,explain(transport,text,summary))
                else:
                    result=walk_tools.infer(transport,text,status)
            except Exception:
                result=None
            try:
                self.response.emit(epoch,result)
            except RuntimeError:
                pass
        threading.Thread(target=run,daemon=True).start()
        return True

    def receive(self,epoch,result):
        if epoch!=self.epoch or not self.pending:
            return
        text,cfg,ticket,revision,query=self.pending
        self.invalidate()
        w=self.shell
        if (w.pages.currentIndex()!=0 or not self.agent_page() or w.agent.model_config!=cfg
                or self.ticket!=ticket or (self.view and self.view.trial.revision!=revision)):
            return
        if not result:
            self.log("未获有效模型回复，没有下发新动作。")
        elif query:
            self.log("历史 SLAM 回放 · "+result[2])
        else:
            op,distance,reason=result
            self.log("模型选择 "+op+" · "+reason)
            if op=="clarify":
                pass
            elif op in ("status","cancel") and not self.active:
                self.log("目前没有运行中的仿真行走任务。")
            elif op=="advance" and not w.isActiveWindow():
                self.log("工作台已失焦，没有启动行走。")
            else:
                self.dispatch(op,distance,None)
        if not self.active and not w.drawer.isVisible():
            w.showHistory()

    def submit(self,text):
        w=self.shell
        if w.pages.currentIndex()!=0:
            return False
        cmd=parse(text,self.active or bool(self.pending))
        if self.pending and cmd and cmd[0]=="cancel" and not self.active:
            self.invalidate()
            self.log("已取消待处理的模型请求",text)
            return True
        if cmd and cmd[0]=="status" and not self.active:
            self.log("等待模型回复，尚未开始行走。",text)
            return True
        if not cmd:
            if self.agent_page() and re.search(r"SLAM|地图|点云|栅格",text,re.I):
                return self.plan(text,map_query=True)
            if self.agent_page() and walk_tools.relevant(text,self.active):
                return self.plan(text)
            self.invalidate()
            if not self.active:
                if self.view and self.view.isVisible():
                    w.route(0)
                return False
            self.log("行走中，可输入「改成 1 米」「再走半米」或「停」。其他任务未执行。",text)
            return True
        op,distance=cmd
        if op!="status":
            self.invalidate()
        return self.dispatch(op,distance,text)

    def dispatch(self,op,distance,text):
        w=self.shell
        if op=="cancel":
            self.cancel()
            self.log("已请求停步，等待仿真反馈",text)
            return True
        if op=="status":
            t=self.view.trial
            self.log(f"前向 {t.forward:.2f} 米，目标 {t.goal:.2f} 米，剩余 {max(0,t.goal-t.forward):.2f} 米",text)
            return True
        if op=="remaining" and self.active:
            distance+=self.view.trial.forward
        if not .3<=distance<=3:
            self.log("仿真总目标需在 0.3 到 3 米内，未改动任务",text)
            return True
        if op!="advance":
            if not self.active or self.view.trial.state!="moving":
                self.log("没有可修改的行走目标",text)
                return True
            t=self.view.trial
            t.request(dict(op="amend",id=self.serial,revision=t.revision,meters=distance))
            self.changes.append(dict(revision=t.revision,total_m=distance,at_m=t.forward))
            self.log(f"总目标已改为 {distance:.2f} 米"+("，正在停步" if t.state=="stopping" else "，继续行走"),text)
            return True
        if (self.active or w.sim.blocked() or getattr(getattr(w,"hand_agent",None),"active",False) or w.agent.timer.isActive()
                or w.real.running or getattr(getattr(w.real,"sdk_live",None),"busy",False)):
            self.log("已有任务占用，未启动。修改当前距离请用「改成…米」。",text)
            return True
        try:
            self.prepare()
        except Exception as exc:
            self.log("仿真启动失败 · "+str(exc)[:90],text)
            return True
        if self.view.block.isChecked():
            self.log("模拟障碍仍存在，未启动",text)
            return True
        self.serial+=1
        self.changes=[]
        self.task=TaskManager("mujoco",{"advance"})
        key=str(self.serial)
        rev=self.task.revise([dict(task_id=key,action_id=key,robot_id="mujoco",skill_id="advance",
                                  depends_on=[],args={"meters":distance})])
        self.ticket=self.task.begin_preview(key,rev)
        self.view.distance.setValue(distance)
        self.view.advance_to(self.serial,distance)
        self.log(f"仿真前进 {distance:g} 米 · 可随时输入「停」",text)
        return True

    def close(self):
        if self.view:
            self.cancel()
            self.view.done(0)
