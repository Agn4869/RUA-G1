"""Text-only LLM tool planning with a local, serialized Revo 2 executor."""
import threading
import time
from PyQt5.QtCore import QObject, QTimer, pyqtSignal
from PyQt5.QtWidgets import QMessageBox
import hand_tools as tools
from hand_motion import hand_stages
from revo_right import available
from revo_visual import OPEN


class HandAgent(QObject):
    planned=pyqtSignal(int,object,str)

    def __init__(self,w):
        super().__init__(w)
        self.w=w
        self.sdk=w.real.sdk_live
        self.ticket=0
        self.active=False
        self.queue=[]
        self.current=None
        self.planned.connect(self.receive)
        self.animation=QTimer(self)
        self.animation.setInterval(60)
        self.animation.timeout.connect(self.animate)

    def report(self,msg,show=True):
        h=self.w.real_history if self.live else self.w.sim.history
        source="真机灵巧手" if self.live else "仿真灵巧手"
        h.answer(msg,[],source)
        if show and not self.w.drawer.isVisible() and not self.w.closing:
            self.w.showHistory()

    def cancel(self,reason):
        if not self.active:return
        self.ticket+=1
        self.active=False
        self.queue.clear()
        self.current=None
        self.animation.stop()
        if self.sdk.quick is self and self.sdk.busy:self.sdk.halt()
        if reason!="窗口关闭":self.report("手部任务已中止 · "+reason,False)

    def config(self):
        if self.live:
            return self.w.real.policy_config if self.w.real.model_policy else None
        return self.w.agent.model_config if self.w.content.currentWidget() is self.w.agent else None

    def submit(self,text):
        stop=text.lower() in ("急停","stop","停止","暂停","停止任务","暂停任务","暂停ai")
        if stop:
            if self.active and text.lower() not in ("急停","stop"):
                self.stop(tools.hand_stop("both"))
                return True
            self.cancel("停止请求")
            return False
        try:
            direct=tools.immediate(text)
        except ValueError as exc:
            if not self.active:self.live=bool(self.w.pages.currentIndex())
            self.report(str(exc))
            return True
        if not self.active:self.live=bool(self.w.pages.currentIndex())
        h=self.w.real_history if self.live else self.w.sim.history
        help_requested=text in ("手部工具","手部帮助","灵巧手工具")
        if not direct and not help_requested:
            if text.lower() in ("释放","释放保持","release","缓慢回位并释放","继续","随机摆放"):
                self.cancel("切换控制任务")
                return False
            if not self.config() or (self.live and self.w.real.live_task):
                if not self.active and not self.sdk.busy:return False
        if direct or help_requested:h.question(text)
        if help_requested:
            self.report('灵巧手工具 · left 左手 / right 右手 / both 双手（先左后右）\\n'
                        'hand_open("left") 全张    hand_pre_grasp("left") 预抓握（试验）\\n'
                        'hand_close("left", 30) 闭合 30%，0 全张，100 全握，百分比表示行程\\n'
                        'hand_set_finger("right", "index", 20) 右手食指弯曲到 20%\\n'
                        '可选轴 thumb、thumb_rotation、index、middle、ring、pinky\\n'
                        'hand_get_state("both") 读取状态    hand_stop("both") 停止手部任务\\n'
                        '开启 AI 后可输入“左手闭合 30%，然后读取左手状态”。真机动作需确认。')
            return True
        if direct and direct.tool=="hand_stop":
            self.stop(direct)
            return True
        if direct and direct.tool=="hand_get_state":
            try:self.report(self.state(direct.sides))
            except ValueError as exc:self.report(str(exc))
            return True
        if self.active or self.sdk.busy:
            self.report("已有手部请求。请等待完成或输入「停止双手」。")
            return True
        self.ticket+=1
        self.active=True
        self.current=None
        self.queue=[]
        self.started=time.monotonic()
        self.epoch=self.sdk.epoch
        self.generation=self.w.real.generation
        self.model=None
        if direct:
            self.receive(self.ticket,[direct],"")
            return True
        self.model=self.config()
        if not self.model:
            self.cancel("请在 Robot Agent 开启 AI，或输入明确指令，例如 hand_close(\"left\", 60)。")
            if not self.w.drawer.isVisible():self.w.showHistory()
            return True
        ticket=self.ticket
        cfg=self.model
        self.instruction=text
        self.w.status.setText("正在选择任务工具…")
        def plan():
            try:
                import ai_settings
                transport=ai_settings.get_transport(expected=cfg)
                if not transport:raise ValueError("尚未配置大语言模型")
                calls=tools.infer(transport,text)
                error=""
            except Exception:
                calls=[]
                error="未获得有效任务计划，请检查模型配置或说明动作和侧别。未下发动作。"
            try:self.planned.emit(ticket,calls,error)
            except RuntimeError:pass
        threading.Thread(target=plan,daemon=True).start()
        return True

    def stop(self,call):
        running=self.sdk.last_side if self.live and self.sdk.busy else None
        if self.current:running=self.current[1]
        if running and running not in call.sides:
            self.report("正在操作另一侧，请指定正确侧别或输入「停止双手」。")
            return
        pending=self.active
        self.cancel("停止请求")
        if self.live and self.sdk.busy and not self.sdk.closing:self.sdk.halt()
        self.report("已请求停止，后续步骤已取消。请核对实物状态。" if running and self.live else
                    "手部计划已取消。" if pending else "当前没有本工作台发起的手部动作。")

    def frame(self,side):
        if not self.live:
            if not self.w.real.twin.revo:raise ValueError("请在设置中选择强脑 Revo 2 手部模型。")
            return [list(self.w.agent.editor.values.get(side,OPEN))]
        s=self.sdk
        if not s.monitor() or s.closing or time.monotonic()-s.last>=1.0 or side not in s.frames:
            raise ValueError(tools.SIDES[side]+"无新鲜反馈，请连接 G1 并核对 SDK 识别状态。")
        return s.frames[side]

    def state(self,sides):
        lines=[]
        for side in sides:
            try:data=self.frame(side)
            except ValueError as exc:
                lines.append(str(exc))
                continue
            lines.append(tools.SIDES[side]+" · "+("SDK 实测" if self.live else "仿真姿态，无实测电流"))
            lines.append("  ".join(f"{name} {v/10:g}%" for name,v in zip(tools.LABELS,data[0])))
            if self.live:
                lines.append(f"速度 {data[1]}    电流 {data[2]}    状态码 {data[3]}")
        return "\n".join(lines)

    def ready(self,side):
        if self.live!=bool(self.w.pages.currentIndex()):raise ValueError("工作模式已切换")
        if self.model and self.config()!=self.model:raise ValueError("模型设置已更改")
        if self.live:
            s=self.sdk
            p=self.w.real
            if s.ros_mode=="read-only":raise ValueError("ROS 2 灵巧手节点为只读模式，未下发动作")
            if self.epoch!=s.epoch:raise ValueError("手部连接已变化，请重新确认动作")
            lock=s.lock_reason(side)
            if lock:
                raise ValueError(tools.SIDES[side]+"已锁停 · "+lock["message"]+
                                 "。现场核对后，请到「关节调试 → 灵巧手」解除该侧锁停。")
            if s.comm_error:
                raise ValueError("灵巧手 SDK 正在重连并核验设备，请稍候反馈恢复。")
            if s.busy:raise ValueError("手部 SDK 正在执行其他动作")
            if self.generation!=p.generation:
                raise ValueError("设备或连接发生变化，请等反馈恢复后重新请求")
            if not s.monitor():raise ValueError("手部监控未就绪，请核对 G1 连接与机载手部控制权限")
            if not available(p):
                if p.st.get("latched"):raise ValueError("整机处于锁停状态")
                if any(p.st.get(k) for k in ("arm_enabled","hand_enabled","loco_enabled","grasp_enabled")):
                    raise ValueError("机载控制权限已开启，独立手部 SDK 需要只读服务")
                if time.monotonic()-p.last>=1.2:raise ValueError("G1 整机反馈已超时")
                raise ValueError("整机任务占用或控制状态尚未就绪，请等待任务结束")
            q,v,_,st=self.frame(side)
            if any(x!=0 for x in st):raise ValueError(tools.SIDES[side]+"正在运动或状态异常")
            return list(q)
        if self.w.agent.timer.isActive() or self.w.sim.blocked():
            raise ValueError("请先暂停其他仿真任务。")
        return list(self.frame(side)[0])

    def receive(self,ticket,calls,error):
        if not self.active or ticket!=self.ticket:return
        try:
            if self.model:
                if (self.config()!=self.model or self.live!=bool(self.w.pages.currentIndex()) or
                    self.live and self.generation!=self.w.real.generation or time.monotonic()-self.started>60):
                    raise ValueError("工作模式、连接或模型已改变，或任务已过期")
                if not error and (calls is None or calls=="coordinated"):
                    self.active=False
                    self.w.ask_general(self.instruction, coordinated=calls=="coordinated")
                    return
                h=self.w.real_history if self.live else self.w.sim.history
                h.question(self.instruction)
            if error:raise ValueError(error)
            if self.model:self.report("模型选择 · "+" → ".join(c.tool+" ("+c.label+")" for c in calls),False)
            if len(calls)==1 and calls[0].tool=="hand_stop":
                self.stop(calls[0])
                return
            self.baseline={}
            for call in calls:
                tools.validate(call)
                for side in call.sides:
                    if call.tool!="hand_get_state":
                        self.baseline[side]=self.ready(side)
                self.queue.append(call)
            if self.live and self.baseline:
                plan="\n".join(f"{n}. {c.label}" for n,c in enumerate(calls,1))
                if any(c.side=="both" for c in calls):plan+="\n双手按先左后右执行。"
                if any(c.tool=="hand_pre_grasp" for c in calls):
                    plan+="\n预抓握尚未实物验证。六轴目标为 40%、76%、20%、20%、20%、20%。"
                plan+="\n闭合度 0% 全张，100% 全握。请确认固定稳固、手部净空、无其他控制程序。"
                result=QMessageBox.question(self.w,"确认真机灵巧手动作",plan,QMessageBox.Yes|QMessageBox.No,QMessageBox.No)
                if not self.active or ticket!=self.ticket:return
                if result!=QMessageBox.Yes:raise ValueError("已取消，未下发动作")
            self.results=[]
            self.pending=[]
            self.advance()
        except ValueError as exc:self.fail(str(exc))

    def fail(self,msg):
        self.cancel(msg)
        if not self.w.drawer.isVisible():self.w.showHistory()

    def advance(self):
        if not self.active:return
        try:
            while not self.pending:
                if not self.queue:
                    self.active=False
                    self.current=None
                    self.report("\n".join(self.results))
                    return
                call=self.queue.pop(0)
                if call.tool=="hand_get_state":
                    self.results.append(self.state(call.sides))
                    continue
                self.pending=[(call,side) for side in call.sides]
            call,side=self.current=self.pending.pop(0)
            q=self.ready(side)
            cmd=call.command(side,q)
            self.goals=hand_stages(q,cmd["axis"],cmd["value"],cmd.get("pre_grasp",False))
            self.expected=self.goals[-1]
            if self.live:
                self.sdk.dispatch(cmd,self)
            else:
                self.pose=q
                self.animation.start()
        except ValueError as exc:self.fail(str(exc))

    def animate(self):
        if not self.active or not self.current:return
        call,side=self.current
        try:
            q=self.ready(side)
            if q!=self.pose:raise ValueError("仿真姿态已被其他控制修改")
            goal=self.goals[0]
            self.pose=[x+max(-60,min(60,y-x)) for x,y in zip(q,goal)]
            editor=self.w.agent.editor
            editor.values[side]=self.pose
            editor.openings[0 if side=="left" else 1]=round(100-sum(self.pose)/60)
            editor.sync_hand()
            self.w.agent.draw()
            if self.pose==goal:self.goals.pop(0)
            if not self.goals:
                self.animation.stop()
                self.complete(self.pose)
        except ValueError as exc:self.fail(str(exc))

    def finish_live(self,status):
        if not self.active:return
        side=self.current[1] if self.current else None
        if status!="已完成":
            msg=(self.sdk.last_errors.get(side) if side else None) or getattr(self.sdk,"last_error","") or "SDK 停止或反馈中断"
            self.fail(msg+"，后续动作已取消。")
            return
        try:
            actual=list(self.frame(side)[0])
            self.complete(actual)
        except ValueError as exc:self.fail(str(exc))

    def complete(self,q):
        call,side=self.current
        self.baseline[side]=list(q)
        label=call.label.replace("双手",tools.SIDES[side])
        self.results.append(label+(" · 已到位" if self.live else " · 已预演"))
        self.current=None
        ticket=self.ticket
        QTimer.singleShot(120,lambda:self.advance() if self.ticket==ticket else None)
