"""Flat-ground simulation only. No ROS, SDK, RPC or robot output."""
from collections import deque
import math
import numpy as np

ZERO=(0.,0.,0.)
HOLD={"forward":(.24,0.,0.),"back":(-.18,0.,0.),
      "left":(0.,0.,.35),"right":(0.,0.,-.35)}


class WalkTrial:
    """A local simulated owner with monotonically increasing request IDs."""
    def __init__(self,gait):
        self.gait=gait
        self.command=ZERO
        self.frames=gait.stream(iter(lambda:self.command,None))
        self.state="idle"
        self.reason=""
        self.request_id=0
        self.revision=0
        self.steps=0
        self.history=deque(maxlen=21)
        self.goal=None
        self.direction=None
        self.forward=self.lateral=0.
        for _ in range(45):
            self.q,self.joints=next(self.frames)

    def request(self,request):
        # The agent can request a bounded relative distance, not send joint commands.
        if not isinstance(request,dict) or type(request.get("id")) is not int:
            raise ValueError("invalid request")
        rid=request["id"]
        op=request.get("op")
        if op=="cancel" and set(request)=={"id","op"} and rid==self.request_id:
            self.stop("cancelled")
            return self.status()
        if op=="amend":
            if (self.state!="moving" or self.goal is None or rid!=self.request_id or
                    type(request.get("revision")) is not int or request["revision"]!=self.revision or
                    set(request)!={"op","id","revision","meters"} or
                    type(request["meters"]) not in (float,int) or not .3<=request["meters"]<=3):
                raise ValueError("stale or invalid amendment")
            self.goal=float(request["meters"])
            self.revision+=1
            if self.forward>=self.goal-.065:
                self.stop("target" if self.forward<=self.goal else "passed")
            return self.status()
        if (self.state in ("moving","stopping","fault") or rid<=self.request_id or
                op!="advance" or set(request)!={"op","id","meters"} or
                type(request["meters"]) not in (float,int) or not .3<=request["meters"]<=3):
            raise ValueError("invalid, duplicate or busy")
        self.begin("forward",rid,request["meters"])
        return self.status()

    def begin(self,direction,rid,goal=None):
        if self.state in ("moving","stopping","fault") or direction not in HOLD or rid<=self.request_id:
            raise ValueError("busy or invalid")
        self.direction,self.goal,self.request_id=direction,goal,rid
        self.revision=1
        self.origin=self.q[:2].copy()
        w,x,y,z=self.q[3:7]
        angle=math.atan2(2*(w*z+x*y),1-2*(z*z+y*y))
        c,s=math.cos(angle),math.sin(angle)
        self.axes=np.array([[c,s],[-s,c]])
        self.state,self.reason="moving",""
        self.forward=self.lateral=0.
        self.steps=0

    def stop(self,reason):
        self.command=ZERO
        if self.state=="moving":
            self.state,self.reason="stopping",reason
            self.history.clear()
            self.brake_step=self.steps

    def tick(self,*,fresh,clear,held=False):
        if self.state=="moving":
            if not fresh:
                self.stop("stale")
            elif not clear:
                self.stop("blocked")
            elif self.goal is None and not held:
                self.stop("released")
            elif self.steps>=1250:
                self.stop("timeout")
            elif self.goal is not None and abs(self.lateral)>.25:
                self.stop("drift")
            elif self.goal is not None and self.forward>=self.goal-.065:
                self.stop("target")
            else:
                self.command=HOLD[self.direction]
        if self.state not in ("moving","stopping"):
            return
        try:
            self.q,self.joints=next(self.frames)
        except Exception:
            self.command=ZERO
            self.state,self.reason="fault","simulation"
            raise
        self.steps+=1
        self.forward,self.lateral=map(float,self.axes@(self.q[:2]-self.origin))
        if self.state=="stopping":
            self.history.append(self.q[:2].copy())
            elapsed=self.steps-self.brake_step
            if elapsed>=80 and np.linalg.norm(np.ptp(self.history,axis=0))<.025:
                self.state="stopped"
                if self.reason=="target":
                    self.reason="arrived" if math.hypot(self.goal-self.forward,self.lateral)<.12 else "missed"
            elif elapsed>=200:
                self.state,self.reason="fault","unsettled"

    def status(self):
        return dict(simulation=True,id=self.request_id,revision=self.revision,state=self.state,reason=self.reason,
                    target_m=self.goal,forward_m=round(self.forward,3),left_m=round(self.lateral,3),
                    elapsed_s=round(.02*self.steps,2))
