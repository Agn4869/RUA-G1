"""Isolated velocity policy. No hardware backend."""
import numpy as np
import mujoco as mj
from pathlib import Path
import onnxruntime as ort
ROOT=Path(__file__).resolve().parents[1]
class Gait:
    def __init__(self):
        opts=ort.SessionOptions();opts.intra_op_num_threads=2
        self.session=ort.InferenceSession(str(ROOT/'assets/walk/velocity_model.onnx'),opts,providers=['CPUExecutionProvider'])
        meta=self.session.get_modelmeta().custom_metadata_map
        self.names=meta['joint_names'].strip(',').split(',')
        self.kp,self.kd,self.default,self.scale=[np.fromstring(meta[key].strip(','),sep=',') for key in ['joint_stiffness','joint_damping','default_joint_pos','action_scale']]
        m=self.m=mj.MjModel.from_xml_path(str(ROOT/'assets/walk/29dof/g1_29dof_rev_1_0.xml'))
        m.opt.timestep=.002
        ids=[m.joint(n).id for n in self.names]
        self.qa=m.jnt_qposadr[ids];self.va=m.jnt_dofadr[ids]
        self.act=[int(np.flatnonzero(m.actuator_trnid[:,0]==i)[0]) for i in ids]
        self.limits=m.jnt_range[ids].T
    def run(self,cmd,stop=lambda:False):
        def pulse():
            end=140
            for k in range(225):
                if stop():end=min(end,k)
                if k>=end+85:break
                yield cmd if 45<=k<end else (0.,0.,0.)
        yield from self.stream(pulse())

    def standing_reach(self,side="right",angle=.38):
        """Zero locomotion request. Shoulder and elbow blend while the policy balances."""
        if side not in ("left","right") or not 0 < angle <= .5:
            raise ValueError("invalid standing reach")
        indices=[self.names.index(side+"_"+name+"_joint") for name in ("shoulder_pitch","elbow")]
        def reach(k,target):
            u=np.clip(min((k-60)/85,(270-k)/85),0.,1.)
            blend=u**3*(10-15*u+6*u*u)
            target[indices]=(1-blend)*target[indices]+blend*(self.default[indices]-np.array([angle,.18]))
        yield from self.stream([(0.,0.,0.)]*340,standing_arm=reach)

    def stream(self,commands,*,standing_arm=None):
        """One uninterrupted MuJoCo state and policy history, one command per 20 ms."""
        m=self.m;d=mj.MjData(m)
        mj.mj_resetData(m,d)
        d.qpos[:2]=0;d.qpos[3:7]=[1,0,0,0];d.qpos[self.qa]=self.default
        mj.mj_forward(m,d)
        feet=[m.body(s+'_ankle_roll_link').id for s in ('left','right')]
        sole=np.isin(m.geom_bodyid,feet)&(m.geom_type==mj.mjtGeom.mjGEOM_SPHERE)
        d.qpos[2]+=.001-np.min(d.geom_xpos[sole,2]-m.geom_size[sole,0])
        mj.mj_forward(m,d)
        history=None;action=np.zeros(29)
        for k,v in enumerate(commands):
            parts=[np.r_[float(any(v)),v],-d.xmat[1].reshape(3,3)[2],d.qvel[3:6],d.qpos[self.qa]-self.default,d.qvel[self.va],action]
            if history is None:history=[np.tile(x,(8,1)) for x in parts]
            for h,x in zip(history,parts):h[:-1]=h[1:];h[-1]=x
            obs=np.concatenate([h.ravel() for h in history]).astype('f')[None,:]
            action=self.session.run(None,{'obs':obs})[0][0]
            target=np.clip(self.default+action*self.scale,*self.limits)
            if standing_arm is not None:
                if any(v) or d.xmat[1,8]<np.cos(.16):
                    raise ValueError("standing balance lost or gait requested")
                standing_arm(k,target)
                target=np.clip(target,*self.limits)
            for _ in range(10):
                d.ctrl[self.act]=self.kp*(target-d.qpos[self.qa])-self.kd*d.qvel[self.va]
                mj.mj_step(m,d)
            if d.qpos[2]<.52 or d.xmat[1,8]<.68 or not np.isfinite(d.qpos).all():raise ValueError(f'unstable {k}')
            yield d.qpos[:7].copy(),d.qpos[self.qa].copy()
if __name__=='__main__':
    g=Gait()
    for v in [(0,0,0),(.25,0,0),(-.25,0,0),(0,0,.4)]:
        a=np.array([q for q,j in g.run(v)])
        print(v,a[-1].round(3),a[:,2].min(),np.linalg.norm(a[-1,:2]-a[-21,:2]))



