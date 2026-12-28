"""Independent MID-360 geometric first returns for the fixed-root G1 desktop."""
import copy
from functools import lru_cache
import math
import site
import sys
import numpy as np
if site.getusersitepackages() not in sys.path: sys.path.append(site.getusersitepackages())
import mujoco as mj

ORIGIN=np.array([.0002835,.00003,.428434])
PITCH=.05112069379091391
# torso_R_sensor = Rz(0) Ry(pitch) Rx(pi)
_C,_S=math.cos(PITCH),math.sin(PITCH)
TORSO_R_SENSOR=np.array([[_C,0.,-_S],[0.,-1.,0.],[-_S,0.,-_C]])
MIN_RANGE,MAX_RANGE=.1,40.
COUNT=8192
# Deterministic equal-solid-angle samples, not the manufacturer's scan pattern.
_i=np.arange(COUNT)+.5
_az=_i*(math.pi*(3.-math.sqrt(5.)))
_lo,_hi=np.sin(np.deg2rad([-7.,52.]))
_v=_lo+(_hi-_lo)*_i/COUNT
_h=np.sqrt(1.-_v*_v)
RAYS=np.column_stack((_h*np.cos(_az),_h*np.sin(_az),_v))@TORSO_R_SENSOR.T
GROUPS=np.array([1,0,0,1,0,0],np.uint8)

@lru_cache(maxsize=2)
def _ray_model(model):
    # Keep original geometry indices/transforms for mj_multiRay but isolate the
    # ray-only exclusions. Never change live solver or renderer group masks.
    m=copy.copy(model)
    for i in range(m.ngeom):
        g=m.geom(i)
        group=int(m.geom_group[i])
        if (group==3 and ('head' in g.name or 'lidar' in g.name or 'mid360' in g.name)
            or (group==0 and not m.geom_contype[i] and not m.geom_conaffinity[i] and g.name!='wall')):
            m.geom_group[i]=5
    return m

def scan(model,data):
    """Nx3 float32 metres, radar origin, horizontal +X forward +Y left +Z up.
    Caller owns the model/data lock and has called mj_forward after changes.
    """
    m=_ray_model(model)
    b=m.body('torso_link').id
    r=data.xmat[b].reshape(3,3)
    origin=data.xpos[b]+r@ORIGIN
    world=RAYS@r.T
    ids=np.empty(COUNT,dtype=np.int32)
    ranges=np.empty(COUNT)
    mj.mj_multiRay(m,data,origin,world.ravel(),GROUPS,True,-1,ids,ranges,None,COUNT,MAX_RANGE)
    ok=(ids>=0)&(ranges>=MIN_RANGE)&(ranges<=MAX_RANGE)
    # Keep the torso's yaw while undoing roll and pitch of the reference axes.
    yaw=math.atan2(r[1,0],r[0,0])
    c,s=math.cos(yaw),math.sin(yaw)
    basis=np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])
    return ((world[ok]@basis)*ranges[ok,None]).astype('f')
