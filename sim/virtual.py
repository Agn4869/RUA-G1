import json, time, threading
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import mujoco as mj
import sdk_step

ROOT=Path(__file__).resolve().parent
XML=ROOT.parent/'assets/g1/g1_29dof.xml'
START=np.array(json.loads((XML.parent/'pose.json').read_text()))
def build(augment=None,initial=None):
    tree=ET.parse(XML)
    tree.find('compiler').set('meshdir',str(XML.parent)+'/')
    world=tree.find('worldbody')
    base=world.find('body')
    base.remove(base.find('freejoint'))
    # Bake recorded non-arm joint transforms into their parent frames.
    full=mj.MjModel.from_xml_path(str(XML))
    d=mj.MjData(full);d.qpos[-29:]=START if initial is None else initial;mj.mj_forward(full,d)
    for b in world.iter('body'):
        j=b.find('joint')
        if j is None or full.joint(j.get('name')).id>15:continue
        i=full.body(b.get('name')).id;p=full.body_parentid[i]
        R=d.xmat[p].reshape(3,3).T
        quat=np.zeros(4);mj.mju_mat2Quat(quat,(R@d.xmat[i].reshape(3,3)).ravel())
        b.set('pos',' '.join(map(str,R@(d.xpos[i]-d.xpos[p]))))
        b.set('quat',' '.join(map(str,quat)));b.remove(j)
    ET.SubElement(tree.getroot(),'option',timestep='.001',integrator='implicitfast')
    # The proxy penetrates the wrist at rest. Keep the detailed hand shell.
    left=world.find(".//geom[@name='puppet_collision_left_hand']")
    left.set('contype','0');left.set('conaffinity','0')
    proxy=world.find(".//geom[@name='puppet_collision_right_hand']")
    proxy.set('contype','0');proxy.set('conaffinity','0')
    for joint in world.iter('joint'):joint.set('armature','.01')
    vis=ET.SubElement(tree.getroot(),'visual')
    ET.SubElement(vis,'global',offwidth='1200',offheight='1000')
    ET.SubElement(vis,'headlight',ambient='.46 .46 .48',diffuse='.65 .65 .65')
    ET.SubElement(vis,'rgba',fog='.29 .37 .44 1')
    asset=tree.find('asset')
    ET.SubElement(asset,'texture',type='skybox',builtin='gradient',rgb1='.10 .16 .22',rgb2='.29 .37 .44',width='256',height='1536')
    ET.SubElement(asset,'texture',type='2d',name='grid',builtin='checker',rgb1='.20 .26 .32',rgb2='.22 .28 .34',width='128',height='128')
    ET.SubElement(asset,'material',name='tiles',texture='grid',texrepeat='2 2',texuniform='true')
    ET.SubElement(world,'geom',type='plane',pos='0 0 -.805',size='0 0 .1',material='tiles',group='2',contype='0',conaffinity='0')
    if augment is not None:
        augment(tree.getroot())
        return mj.MjModel.from_xml_string(ET.tostring(tree.getroot(),encoding='unicode'))
    m=mj.MjModel.from_xml_string(ET.tostring(tree.getroot(),encoding='unicode'))
    assert m.nq==14 and all(m.joint(i).name==full.joint(i+16).name for i in range(14))
    test=mj.MjData(m);test.qpos[:]=START[-14:];mj.mj_forward(m,test)
    assert np.allclose(test.xpos,d.xpos,atol=1e-6)
    return m

class Device:
    def __init__(self,m,realtime=True):
        self.m=m;self.live=realtime;self.back=threading.Event()
        self.d=mj.MjData(m);self.d.qpos[:]=START[-14:]
        self.ref=START[-14:].copy();self.w=0.;self.ms=0;self.rows=[]
        self.phase='ready';self.result=None
        self.view=(self.ref.copy(),self.ref.copy(),0.,0)
    def init(self):self.epoch=time.perf_counter()
    def monotonic(self):return self.ms/1000
    def sleep(self,t):
        for _ in range(round(t*1000)):
            d=self.d;m=self.m
            mj.mj_step1(m,d)
            goal=self.w*self.ref+(1-self.w)*START[-14:]
            d.qfrc_applied[:]=self.kp*(goal-d.qpos)-self.kd*d.qvel+d.qfrc_bias*(1-self.w+self.w*self.comp)
            mj.mj_step2(m,d)
            self.ms+=1
        self.view=(d.qpos.copy(),self.ref.copy(),self.w,d.ncon)
        if self.live:time.sleep(max(0,self.epoch+self.monotonic()-time.perf_counter()))
    def sample(self):
        return (self.ms,0,501,0,0,0,0,0,0,True,np.r_[START[:-14],self.d.qpos],np.r_[np.zeros(15),self.d.qvel],None)
    def xr_step(self,tick,q,delta):return bool(np.allclose(q,START[12:]))
    def write(self,q,dq,gains,w):
        assert len(q)==17 and np.allclose(q[:3],START[12:15]) and dq==sdk_step.ZERO and 0<=w<=1
        self.ref=np.array(q[-14:]);self.w=w
        self.kp,self.kd=np.array(gains[-14:]).T
        self.rows.append([self.ms,self.phase,w,*self.ref,*self.d.qpos,self.d.ncon])
        return True
    def finish(self):pass
    def run(self,delta,manual=False,comp=True):
        self.comp=float(comp)
        self.kp,self.kd=np.array(sdk_step.GAINS[-14:]).T
        self.phase='start'
        try:
            self.result=sdk_step.execute(dict(tick=0,delta=delta,manual=manual),self,
                lambda r,s:dict(status=s),self,self.back.is_set,lambda p:setattr(self,'phase',p))
        except Exception as e:self.result=dict(status=str(e))
        self.phase='done'


