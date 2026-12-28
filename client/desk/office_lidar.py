"""Gala office: simulated MID-360 geometric first returns. No camera inputs."""
from functools import lru_cache
import copy
import math
import numpy as np
from lidar import mj, MAX_RANGE, MIN_RANGE, ORIGIN, RAYS, COUNT

_MASK=np.array([1,1,0,0,0,0],np.uint8)
_BODY=np.array([0,1,0,0,0,0],np.uint8)

def _torso(m):
    exact=mj.mj_name2id(m,mj.mjtObj.mjOBJ_BODY,'torso_link')
    if exact>=0:return exact
    names=[j for j in range(m.nbody) if m.body(j).name.endswith('torso_link')]
    if len(names)!=1:raise ValueError('须指定唯一的 G1 torso_link 坐标系')
    return names[0]

@lru_cache(maxsize=2)
def _prepare(model):
    # Clone only for the scan masks. All transforms come from current mjData.
    m=copy.copy(model)
    torso=_torso(m)
    root=m.body_rootid[torso]
    for j in range(m.ngeom):
        b=m.geom_bodyid[j]
        mesh=m.geom_dataid[j]
        name=' '.join((m.body(b).name,m.geom(j).name,
             m.mesh(mesh).name if mesh>=0 and m.geom_type[j]==mj.mjtGeom.mjGEOM_MESH else '')).lower()
        own=m.body_rootid[b]==root
        # The head housing encloses the emitter in the stock G1 assets.
        housing=own and any(token in name for token in ('head','mid360','lidar','d435'))
        # Gala uses invisible group 3 hulls for several physical items.
        # Do not select by render alpha, group, or whether a body is movable.
        solid=bool(m.geom_contype[j] or m.geom_conaffinity[j])
        if own and m.geom_group[j]==3:solid=True
        if not own and any(token in name for token in ('human','person','pedestrian','walker')):
            solid=True
        if m.geom(j).name=='wall':solid=True
        m.geom_group[j]=(1 if own else 0) if solid and not housing else 5
        if m.geom_group[j] in (0,1):
            m.geom_matid[j]=-1
            m.geom_rgba[j,3]=1.
    return m,torso

def scan(model,data):
    """Return float32 N x 3, metres around MID360; +X forward, +Y left, +Z up.
    Requires matching mjData after forward kinematics; caller owns scene lock.
    Rebuild the model when changing geometry or collision masks.
    """
    m,b=_prepare(model)
    r=data.xmat[b].reshape(3,3)
    origin=data.xpos[b]+r@ORIGIN
    world=RAYS@r.T
    ids=np.empty(COUNT,np.int32)
    dist=np.empty(COUNT)
    mj.mj_multiRay(m,data,origin,world.ravel(),_MASK,True,-1,ids,dist,None,COUNT,MAX_RANGE)
    # Calibrated self mask: raycast only the robot at the same joint pose.
    # A beam blocked by our body stays unknown; do not see through it.
    own=np.empty_like(dist)
    mj.mj_multiRay(m,data,origin,world.ravel(),_BODY,True,-1,ids,own,None,COUNT,MAX_RANGE)
    good=(dist>=MIN_RANGE)&(dist<=MAX_RANGE)&((own<0)|(dist<own-1e-7))
    yaw=math.atan2(r[1,0],r[0,0])
    c,s=math.cos(yaw),math.sin(yaw)
    basis=np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])
    return ((world[good]@basis)*dist[good,None]).astype(np.float32)
