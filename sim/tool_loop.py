"""One simulated RGB-D observation per decision. Only the GUI thread touches the world."""
import cv2
import numpy as np
import mujoco as mj
from agent.spatial import plane
from agent.rgbd import paired_scene
from agent.run_audit import RunAudit
from agent.live_agent import decide_step, step_model, check_step


def observe(a, *, manual=False):
    mj.mj_forward(a.m,a.d)
    a.rgb,a.depth = a.camera.capture(a.d)
    a.frame_time=a.now
    torso=a.d.body("torso_link")
    origin,R=torso.xpos,torso.xmat.reshape(3,3)
    depth=a.depth
    h,w=depth.shape
    f = a.camera.focal
    k = [[f,0,(w-1)/2],[0,f,(h-1)/2],[0,0,1]]
    scene,jpeg=paired_scene(cv2.cvtColor(a.rgb,cv2.COLOR_RGB2BGR),depth,k,
                            (a.camera.origin-origin)@R,
                            R.T@a.camera.rotation@np.diag([1.,-1.,-1.]),source="simulation")
    scene["registered"]=True
    if not getattr(a,"with_table",True):
        scene.pop("plane",None)
        scene.pop("table_front_m",None)
        return scene,np.r_[a.initial_q[:15],a.d.qpos[:14]],jpeg
    if not manual:
        return scene,np.r_[a.initial_q[:15],a.d.qpos[:14]],jpeg
    y,x=np.nonzero((depth>.08)&(depth<1.8))
    if len(x)>1000:
        rays=np.column_stack(((x+.5-w/2)/a.camera.focal,(h/2-y-.5)/a.camera.focal,-np.ones(len(x))))
        cloud=(a.camera.origin+(rays*depth[y,x,None])@a.camera.rotation.T-origin)@R
        try:
            n,z=plane(cloud[::3])
            tabletop=cloud[abs(cloud@n-z)<.008]
            scene.update(plane=[*n.tolist(),float(z)],table_front_m=float(np.percentile(tabletop[:,0],1)))
        except ValueError:
            pass
    return scene,np.r_[a.initial_q[:15],a.d.qpos[:14]],jpeg


class SimLoop:
    def __init__(self,a,instruction,transport_for_image):
        self.a=a
        self.text=instruction
        self.factory=transport_for_image
        self.phase="observe"
        self.note="等待仿真相机"
        self.history=[]
        self.plan={}
        self.audit=self.trace=None
        self.count=0
        self.home=a.initial_q[15:].copy()
        self.held=not np.allclose(a.ref,self.home)
        self.releasing=False
        self.limit=32

    def manual_step(self,side,axis,degrees):
        """Check a local jog or a return in the same measured scene as AI moves."""
        if degrees is None:
            return self.prepare_delta(None)
        if side not in (0,1) or axis not in range(7) or degrees not in (-1,1):
            raise ValueError("无效的关节微调")
        delta=np.zeros(14)
        delta[7*side+axis]=np.radians(degrees)
        return self.prepare_delta(delta)

    def prepare_delta(self,delta):
        scene,q,_=observe(self.a,manual=True)
        m,d,_,_,edge=step_model(scene,q)
        self.table_checked=edge is not None
        base=self.a.ref.copy()
        if delta is None:
            goal=self.home.copy()
            decision=dict(tool="release",reason="手动释放")
        else:
            delta=np.asarray(delta,float)
            if delta.shape!=(14,) or not np.isfinite(delta).all() or not 0<max(abs(delta))<=.50:
                raise ValueError("无效的关节增量")
            goal=base+delta
            decision=dict(tool="move_joints_delta",reason="手动微调",
                          action=dict(hold=True,kind="arm",delta=dict(left=delta[:7].tolist(),right=delta[7:].tolist())))
        if np.any(goal<m.jnt_range[:14,0]) or np.any(goal>m.jnt_range[:14,1]):
            raise ValueError("关节超出模型范围")
        check_step(m,d,[q[15:],base,goal])
        self.count=1
        self.phase="thinking"
        self.accept(decision)
        return decision

    def request(self,on_plan=None):
        if self.phase!="observe":
            raise ValueError("上一步尚未到位")
        a=self.a
        scene,q,jpeg=observe(a)
        if self.releasing or self.count>=self.limit:
            self.phase="end"
            self.note="已回到起姿" if self.releasing else "本轮观察次数已用完，可继续"
            return None
        held=np.r_[q[12:15],a.ref] if self.held else None
        home=self.home.copy()
        history=self.history[-4:]
        self.count+=1
        if self.audit is None:
            self.audit=RunAudit("sim",self.text)
        trace=self.trace=self.audit.round(self.count)
        trace.event("observation",image=jpeg,q_rad=q,plan=self.plan,lidar_mm=scene.get("lidar_mm"))
        self.phase="thinking"
        self.note="正在看图、规划并检查单步路径"
        progress=self.plan
        def save_plan(revised):
            nonlocal progress
            progress=revised
            trace.event("plan",**revised)
            if on_plan:
                on_plan(revised)
        def infer():
            try:
                return decide_step(self.text,scene,q,self.factory(jpeg),held,home,history,step_limit=.12,
                                   plan=progress,on_plan=save_plan,audit=trace)
            except ValueError as exc:
                reason=str(exc)
                if reason.startswith(("单步","双掌已到","目标超出","关节超出","未生成有效")):
                    return dict(tool="replan",reason=reason+"。未移动，请根据最新画面重新决策。",**progress)
                raise
        return infer

    def accept(self,decision):
        if self.phase!="thinking":
            return
        if decision.get("plan_steps"):
            self.plan={k:decision[k] for k in ("plan_steps","completed_steps","current_step")}
        if self.trace:
            self.trace.event("selected",decision=decision)
        self.history.append(decision)
        tool=decision["tool"]
        self.note=tool+" · "+decision["reason"]
        if tool=="replan":
            self.phase="observe"
            if len(self.history)>=3 and all(item["tool"]=="replan" for item in self.history[-3:]):
                self.phase="end"
                self.note="连续三次未找到可行步 · "+decision["reason"]
        elif tool in ("stop","done"):
            self.phase="end"
        elif tool=="observe":
            self.phase="observe"
        else:
            self.start=self.a.ref.copy()
            self.releasing=tool=="release"
            if self.releasing:
                self.goal=self.home.copy()
            else:
                delta=decision["action"]["delta"]
                self.goal=self.start+np.r_[delta["left"],delta["right"]]
            self.duration=max(.12,1.51*max(abs(self.goal-self.start))/.4)
            self.elapsed=0.
            self.stable=0
            self.phase="moving"
            if self.trace:
                self.trace.event("execution",status="started",target_rad=self.goal)

    def tick(self):
        if self.phase!="moving":
            return
        a=self.a
        self.elapsed+=.01
        u=min(1.,self.elapsed/self.duration)
        a.ref=self.start+(self.goal-self.start)*u*u*(3-2*u)
        a.advance_physics(a.ref)
        if a.collisions:
            self.phase="end"
            self.note="仿真检测到意外碰撞，暂停"
            if self.trace:
                self.trace.event("execution",status="collision",detail=str(a.collisions))
            return
        if u==1:
            settled=max(abs(a.d.qpos[:14]-self.goal))<.025 and max(abs(a.d.qvel[:14]))<.1
            self.stable=self.stable+1 if settled else 0
            if self.stable>=5:
                self.held=True
                if self.trace:
                    self.trace.event("execution",status="released" if self.releasing else "holding",
                                     actual_rad=a.d.qpos[:14].copy())
                self.phase="observe"
            elif self.elapsed>self.duration+1.5:
                self.phase="end"
                self.note="关节未稳住，暂停纠偏"
                if self.trace:
                    self.trace.event("execution",status="not_settled",actual_rad=a.d.qpos[:14].copy())
