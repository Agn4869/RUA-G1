"""One foreground task, alternating between an arm hold and a Revo 2 action."""
import time
from collections import deque
import numpy as np
from PyQt5.QtCore import QTimer
from PyQt5.QtWidgets import QMessageBox
from hand_tools import Call
from hand_motion import hand_stages


def sample(panel, body):
    if not hasattr(panel, "attitude_samples"):
        panel.attitude_samples = deque(maxlen=100)
    samples = panel.attitude_samples
    q = np.asarray((body or {}).get("q"), float)
    r = np.asarray((body or {}).get("rpy"), float)
    if q.shape != (29,) or r.shape != (3,) or not np.isfinite(np.r_[r,q]).all():
        samples.clear()
        return
    if samples and (samples[-1][0] != panel.generation or panel.last-samples[-1][1] > .5):
        samples.clear()
    samples.append((panel.generation,panel.last,np.r_[r[:2],q[12:15]]))


class Coordination:
    def __init__(self, panel, side, tolerance):
        self.p, self.side, self.tol = panel, side, tolerance
        self.sdk = panel.sdk_live
        self.gen, self.epoch = panel.generation, self.sdk.connection_epoch
        self.phase = "start"
        self.reference = None
        self.expected = None

    def check(self, moving=False):
        p, s, side = self.p, self.sdk, self.side
        now = time.monotonic()
        if (p.generation!=self.gen or not p.online or p.cancel.is_set() or p.releasing
                or p.st.get("latched",True) or not p.st.get("arm_enabled")
                or any(p.st.get(k) for k in ("hand_enabled","grasp_enabled","loco_enabled"))
                or now-p.last>1.2 or p.pending.intersection({"stop","reset","release","adjust","join"})):
            raise ValueError("整机锁停、反馈过期或控制权限变化")
        if p.owner or p.running:
            if not p.stable_hold():
                raise ValueError("手臂未稳定保持")
        elif p.st.get("busy") or p.st.get("holding") or self.phase=="approach":
            raise ValueError("手臂控制权不匹配")
        samples = list(getattr(p,"attitude_samples",()))
        recent = [v for g,t,v in samples if g==self.gen and now-t<=1.5]
        if (len(recent)<3 or samples[-1][1]!=p.last or now-p.last>.5
                or not any(g==self.gen and .9<=now-t<=1.5 for g,t,v in samples)
                or np.ptp(recent,axis=0).max()>self.tol
                or self.reference is not None and np.max(abs(recent[-1]-self.reference))>self.tol):
            raise ValueError("机身或腰部姿态变化，暂停协同，请检查支撑")
        if self.reference is None:
            self.reference = recent[-1].copy()
        if (not s.monitor() or s.connection_epoch!=self.epoch or s.comm_error or s.ros_mode!="control"
                or s.is_locked(side) or now-s.last>1.5 or side not in s.frames
                or not moving and (s.busy or s.remote_busy)):
            raise ValueError("灵巧手未就绪、锁停或被占用")
        frame = np.asarray(s.frames[side],float)
        if (frame.shape!=(4,6) or not np.isfinite(frame).all() or
                np.any((frame[0]<0)|(frame[0]>1000)) or not moving and np.any(frame[3])):
            raise ValueError("灵巧手反馈异常或未停止")
        if not moving and self.expected is not None and max(abs(frame[0]-self.expected))>25:
            raise ValueError("手指偏离上一阶段目标")
        return dict(side=side,phase=self.phase,position=list(s.frames[side][0]),
                    state=list(s.frames[side][3]),roll_pitch_rad=recent[-1][:2].tolist())

    def confirm(self, task, step, detail):
        p = self.p
        def verify():
            if (p.live_task is not task or not p.model_policy or p.owner!=step[4]
                    or time.monotonic()-step[2]>30 or p.pose_changed(step)):
                raise ValueError("画面、姿态或任务已变化，未执行")
            return self.check()["position"]
        before = verify()
        if QMessageBox.question(p,"真机臂手协同 · 仅执行这一步",
                detail+"\n确认支撑可靠、路径和夹点无人、急停可用。未验证动态平衡，是否继续？",
                QMessageBox.Yes|QMessageBox.No,QMessageBox.No)!=QMessageBox.Yes:
            raise ValueError("已取消本步")
        after = verify()
        if np.max(np.abs(np.subtract(before,after)))>25:
            raise ValueError("确认期间手指位置变化")
        return after

    def hand(self, task, step, decision):
        call = Call(decision["tool"],self.side,percent=decision["percent"])
        closing = call.tool=="hand_close"
        if decision["side"]!=self.side or (closing and not self.p.stable_hold()):
            raise ValueError("侧别或保持状态变化")
        detail = "请确认提手已在指间，闭合后不会自动提起。" if closing else "请确认手中无物。"
        base = self.confirm(task,step,call.label+"\n"+detail)
        cmd = call.command(self.side,base)
        task["phase"]="hand"
        self.sdk.dispatch(cmd,CoordinatedHand(self,task,cmd))


class CoordinatedHand:
    def __init__(self, coord, task, cmd):
        self.coord, self.task, self.cmd = coord,task,cmd
        self.owner = coord.p.owner
        self.goal = hand_stages(cmd["base"],cmd["axis"],cmd["value"],cmd.get("pre_grasp",False))[-1]

    def ready(self, sdk, cmd=None):
        c = self.coord
        p = c.p
        if (sdk is not c.sdk or p.live_task is not self.task or self.task.get("coord") is not c
                or self.task["phase"]!="hand" or p.owner!=self.owner or not p.model_policy):
            return False
        try:
            pos = c.check(moving=True)["position"]
            return cmd is None or (cmd is self.cmd and not sdk.remote_busy
                    and not any(sdk.frames[c.side][3]) and max(abs(np.subtract(pos,cmd["base"])))<=25)
        except (ValueError,TypeError):
            return False

    def finish_live(self,status):
        c, task = self.coord,self.task
        p, s = c.p,c.sdk
        if p.live_task is not task:
            return
        frame = s.frames.get(c.side)
        task["trace"].event("hand_result",status=status,side=c.side,target=self.goal,feedback=frame)
        if (status!="已完成" or s.last_reason=="user_stop" or not self.ready(s)
                or any(frame[3]) or max(abs(np.subtract(frame[0],self.goal)))>25):
            p.finish_task("手部中止或未到位，后续动作已取消。"+s.last_error)
            return
        tool = self.cmd["tool"]
        if tool=="hand_close":
            p.finish_task("闭合位置已到，未验证抓稳。手臂仍保持，未提起，请现场核验。","等待核验")
            return
        c.expected = self.goal
        c.phase = "open" if tool=="hand_open" else "prepared"
        task["history"].append(dict(tool=tool,side=c.side,actual=frame[0]))
        task["phase"]="read"
        QTimer.singleShot(250,lambda: p.next_observation() if p.live_task is task else None)
