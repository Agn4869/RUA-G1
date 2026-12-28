"""Simulation policy only. Horizontal distance from the lidar axis in metres."""
from dataclasses import dataclass
import math
import time
import numpy as np
import office_lidar

RADIUS=1.0
MAX_AGE=.75  # simulator-only scan deadline; physics waits while the sensor runs
@dataclass(frozen=True)
class Reading:
    blocked:bool
    reason:str
    distance:float|None=None
    angle:float|None=None

def assess(points):
    """Use first returns only. No identity, target position, map or goal exception."""
    unknown=Reading(True,'雷达回波缺失或异常')
    if not isinstance(points,np.ndarray) or points.ndim!=2 or points.shape[1]!=3 or not len(points):return unknown
    if not np.isfinite(points).all():return unknown
    x,y,z=points.T
    r=np.hypot(x,y)
    az=np.arctan2(y,x)
    # A floor needs a broad, level lower envelope at plausible sensor height.
    # Leave any unclassified low object as an obstacle.
    floor=np.zeros(len(r),bool)
    low=z.min()
    if -1.38<=low<=-1.12:
        band=(z-low)<.003
        sectors=np.histogram(az[band],bins=12,range=(-math.pi,math.pi))[0]
        if (sectors>=5).sum()>=4 and band.sum()>=100:
            floor=band
    valid=~floor
    if not valid.any():return unknown
    j=int(np.argmin(np.where(valid,r,np.inf)))
    a=math.degrees(float(az[j]))
    d=float(r[j])
    direction=('正前','左前','左侧','左后','正后','右后','右侧','右前')[int((a+22.5)%360//45)]
    if d<=RADIUS:
        return Reading(True,f'{direction}方 {d:.3f} 米有回波，进入 1 米禁行范围',d,a)
    # Returns from a single plane or a narrow viewing cone cannot clear a turn.
    ring=valid&(np.abs(z)<=.25*r)
    sectors=np.histogram(az[ring],bins=36,range=(-math.pi,math.pi))[0]
    if (sectors<3).any():return Reading(True,'雷达周向覆盖不足')
    return Reading(False,'本次扫描未检出 1 米内障碍',d,a)

class Watch:
    def __init__(self,session):
        self.session=session
        self.n=0
        self.last=None
        self.evidence=''
    def read(self):
        self.n+=1
        t=time.monotonic()
        try:
            frame=office_lidar.scan(self.session.m,self.session.d)
            reading=assess(frame)
            if frame is self.last or not 0<=time.monotonic()-t<=MAX_AGE:
                reading=Reading(True,'雷达重复帧或采集超时')
            self.last=frame
        except Exception:
            reading=Reading(True,'无法取得雷达新帧')
        self.evidence=f'第 {self.n} 次独立扫描 · 雷达水平半径 · '+reading.reason
        if reading.angle is not None:self.evidence+=f' · 正前为 0°，向左为正，方位 {reading.angle:+.1f}°'
        return reading

def half_step(ranges,*,stand_off,tolerance,limit):
    """Offline calculation only. Caller provides fresh (sequence, usable range).
    Requires the same visible target on a straight, independently cleared path.
    This neither grants permission nor drives the guided office trajectory.
    """
    if not all(math.isfinite(x) and x>0 for x in (stand_off,tolerance)) or type(limit)!=int or limit<1:
        raise ValueError('invalid stop parameters')
    last=0
    prev=math.inf
    for i,(seq,d) in enumerate(ranges):
        if i>=limit:return 'limit'
        if type(seq)!=int or seq<=last or type(d) not in (int,float) or not math.isfinite(d) or d<=0:
            return 'unknown'
        if d<=RADIUS:return 'blocked'
        remaining=d-max(RADIUS,stand_off)
        if remaining<=tolerance:return 'within_range'
        if d>=prev:return 'no_progress'
        last,prev=seq,d
        yield remaining/2
    return 'unknown'
