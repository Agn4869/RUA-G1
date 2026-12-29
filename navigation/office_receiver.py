"""A speed sink with no SDK. Simulated encoder, IMU, FSM and arm feedback."""
from pathlib import Path
import sys
from time import monotonic
from math import atan2, sin, cos

root = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(root/"orin"), str(root/"work/deps")]
from g1_control import IsolatedLoco, stop_loco


class FakeLoco:
    simulation_only = True
    applied = (0.,0.)

    def SetTimeout(self, value):
        pass

    def GetFsmId(self):
        return 0, 501

    def SetVelocity(self, vx, vy, yaw, duration):
        self.applied = (vx,yaw)
        return 0

    def StopMove(self):
        self.applied = (0.,0.)
        return 0


class Receiver:
    """Lease belongs to one action. A cancel cannot revive a stopped process."""
    def __init__(self):
        self.loco = None
        self.weight = 0.
        self.arm_busy = False
        self.expected = None
        self.last = 0.
        self.applied = (0.,0.)

    def start(self):
        if self.loco or self.arm_busy or self.weight != 0:
            raise ValueError("ARM_NOT_RELEASED_OR_BUSY")
        self.loco = IsolatedLoco(0, "offline", factory=FakeLoco)
        self.expected = None

    def drive(self, v, w, heading, dt, stamp, heartbeat, clearance):
        if not self.loco:
            return 0.,0.
        now = monotonic()
        if self.expected is None:
            self.expected = heading
        err = heading-self.expected
        body = dict(q=[0.]*29,dq=[0.]*29,temperature_c=[25.]*29,mode_pr=0,
                    faults=[0]*29,rpy=[0.,0.,heading],stamp=now)
        if (now-self.last >= .09 or (v,w)!=self.applied or self.arm_busy or
                self.weight!=0 or clearance<=.35 or abs(atan2(sin(err),cos(err)))>.20):
            self.applied = self.loco.continuous(v,w,body=body,arm_weight=self.weight,
                arm_busy=self.arm_busy,heartbeat=heartbeat,laser_stamp=stamp,
                clearance=clearance,yaw_error=atan2(sin(err),cos(err)))
            self.last = now
        self.expected += self.applied[1]*dt
        return self.applied

    def stop(self):
        if self.loco:
            loco,self.loco=self.loco,None
            try:
                if not loco.cancelled.is_set():
                    stop_loco(loco)
            finally:
                loco.close()
        self.applied=(0.,0.)
        self.last=0.
