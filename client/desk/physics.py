"""Local MuJoCo G1. No network. Model assets are read, never edited."""
import site,sys,time,math
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.optimize import least_squares
from vision import Frame
if site.getusersitepackages() not in sys.path:sys.path.append(site.getusersitepackages())
import mujoco as mj

ASSETS=Path(__file__).resolve().parents[2]/'assets/g1'
def model(present=True,mass=.25,friction=1.0,box_x=.39):
    root=ET.parse(ASSETS/'g1_29dof.xml').getroot()
    root.find('compiler').set('meshdir',ASSETS.as_posix())
    ET.SubElement(root,'option',timestep='.002',integrator='implicitfast',cone='elliptic',impratio='100',noslip_iterations='4')
    root.append(ET.fromstring('<visual><global offwidth="640" offheight="480"/><map znear=".01" zfar="6"/><headlight ambient=".48 .48 .48" diffuse=".43 .43 .43" specular=".05 .05 .05"/></visual>'))
    world=root.find('worldbody')
    pelvis=world.find('body')
    pelvis.remove(pelvis.find('freejoint'))
    for b in world.iter('body'):b.set('gravcomp','1')
    for g in world.iter('geom'):
        name=g.get('name','')
        if 'rubber_hand_shell' in name or 'wrist_yaw_link_shell' in name:
            g.attrib.update(contype='1',conaffinity='2',friction=f'{friction} 0.006 0.001',condim='4',solref='.008 1')
        else:
            g.attrib.update(contype='0',conaffinity='0')
        if g.get('group')!='1':g.set('group','3')
        if 'rubber_hand_visual' in name:g.set('rgba','.115 .16 .19 1')
    mount=world.find(".//body[@name='d435_link']")
    ET.SubElement(mount,'camera',name='head_rgbd',pos='0 0 0',
                  xyaxes='0 -1 0 0 0 1',
                  fovy=str(math.degrees(2*math.atan(240/604.0128784))))
    asset=root.find('asset')
    world.append(ET.fromstring('<geom name="wall" type="box" size=".02 4 2" pos="2.2 0 .7" rgba=".70 .80 .85 1"/>'))
    for name,y in [('side_marker',.82),('side_backstop',1.30)]:
        ET.SubElement(world,'geom',name=name,type='box',pos=f'0 {y} .22',size='.11 .07 .30',
                      contype='2',conaffinity='3',rgba='.31 .55 .58 1')
    asset.append(ET.fromstring('<texture name="tile" type="2d" builtin="checker" width="512" height="512" rgb1=".62 .71 .76" rgb2=".70 .78 .81"/>'))
    asset.append(ET.fromstring('<material name="tilemat" texture="tile" texrepeat="6 6" texuniform="true"/>'))
    world.append(ET.fromstring('<light pos="0 -1 1.6" dir=".1 .5 -1" diffuse=".4 .39 .35" specular=".03 .03 .03"/>'))
    world.append(ET.fromstring('<geom name="floor" type="plane" size="3 3 .1" pos="0 0 -.8" material="tilemat" contype="2" conaffinity="3"/>'))
    world.append(ET.fromstring('<geom name="table" type="box" size=".29 .50 .022" pos=".48 0 -.032" rgba=".68 .77 .79 1" contype="2" conaffinity="3"/>'))
    for x in (.24,.72):
        for y in (.46,-.46):
            ET.SubElement(world,'geom',type='box',pos=f'{x} {y} -.42',size='.023 .023 .36',rgba='.26 .32 .35 1')
    if present:
        box=ET.SubElement(world,'body',name='carton',pos=f'{box_x} 0 .091')
        ET.SubElement(box,'freejoint',name='carton_free')
        ET.SubElement(box,'geom',name='paper',type='box',size='.097 .123 .100',mass=str(mass),
                      friction=f'{friction} .006 .001',condim='4',rgba='.78 .484 .221 1',
                      contype='2',conaffinity='3',solref='.008 1')
        for pos,size,color in [('0 0 .1003','.097 .012 .00025','.86 .623 .32 1'),('-.0973 0 .071','.00025 .012 .029','.82 .56 .29 1'),('-.0973 .064 .026','.00025 .033 .021','.91 .91 .84 1')]:
            ET.SubElement(box,'geom',type='box',pos=pos,size=size,rgba=color,contype='0',conaffinity='0',mass='0')
        for k in range(10):
            ET.SubElement(box,'geom',type='box',pos=f'-.0977 {.04+.005*k} .029',size='.0001 .001 .011',rgba='.13 .16 .17 1',contype='0',conaffinity='0',mass='0')
    act=ET.SubElement(root,'actuator')
    for i,j in enumerate(world.iter('joint')):
        j.set('armature','.025')
        kp,kv=(650,36) if i<15 else ((140,8) if (i-15)%7<4 else (44,2.1))
        ET.SubElement(act,'position',joint=j.get('name'),kp=str(kp),kv=str(kv))
    from scene_style import style
    style(root)
    return mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))

class Physics:
    def __init__(self,present=True,mass=.25,friction=1.,box_x=.39):
        self.m=m=model(present,mass,friction,box_x)
        self.d=d=mj.MjData(m)
        self.present=present
        self.cam=m.camera('head_rgbd').id
        self.hands=[m.geom(s+'_rubber_hand_shell').id for s in ('left','right')]
        self.wrists=[m.geom(s+'_wrist_yaw_link_shell').id for s in ('left','right')]
        self.paper=m.geom('paper').id if present else -1
        self.table=m.geom('table').id
        self.boxbody=m.body('carton').id if present else -1
        self.opt=mj.MjvOption()
        self.opt.geomgroup[3]=0
        self.poses=[]
        for y,z in [(.185,.09),(.102,.09),(.102,.15)]:
            self.poses.append(self.pose(y,z))
        d.qpos[:29]=self.poses[0]
        d.ctrl[:]=self.poses[0]
        mj.mj_forward(m,d)
        mj.mj_step(m,d,nstep=80)
        self.base_z=self.height
        self.begin=0.
        self.action=''
        self.stable=0.
    def pose(self,y,z):
        m=self.m
        a=mj.MjData(m)
        for side,sgn,start in [('left',1,15),('right',-1,22)]:
            b=m.body(side+'_rubber_hand').id
            angle=.36*sgn
            rot=np.array([[np.cos(angle),-np.sin(angle),0],[np.sin(angle),np.cos(angle),0],[0,0,1]])
            def err(q):
                a.qpos[start:start+7]=q
                mj.mj_kinematics(m,a)
                at=a.xpos[b]+a.xmat[b].reshape(3,3)@np.array([.076,-.024*sgn,0])
                return np.r_[at-[.342,y*sgn,z],.07*(a.xmat[b]-rot.ravel()),.004*q]
            q=least_squares(err,np.zeros(7),bounds=m.jnt_range[start:start+7].T,max_nfev=50).x
            a.qpos[start:start+7]=q
        return a.qpos[:29].copy()
    @property
    def height(self):
        return float(self.d.xpos[self.boxbody,2]) if self.present else 0.
    def contacts(self):
        result=set()
        self.pressures=[{},{}]
        for i,c in enumerate(self.d.contact):
            if self.paper in c.geom:
                force=np.zeros(6)
                mj.mj_contactForce(self.m,self.d,i,force)
                if force[0]>.02:
                    result.update(c.geom)
                    for side,hand in enumerate(self.hands):
                        if hand in c.geom:
                            b=self.m.geom_bodyid[hand]
                            x=((c.pos-self.d.xpos[b])@self.d.xmat[b].reshape(3,3))[0]
                            zone='root' if x<.045 else ('tip' if x>.092 else 'mid')
                            a=self.pressures[side]
                            a[zone]=a.get(zone,0.)+float(force[0])
                        if self.wrists[side] in c.geom:
                            a=self.pressures[side]
                            a['wrist']=a.get('wrist',0.)+float(force[0])
        return tuple(int(i in result) for i in self.hands+[self.table])
    def start(self,action):
        self.action=action
        self.begin=self.d.time
        self.stable=0.
    def step(self,steps):
        m,d=self.m,self.d
        for i in range(steps):
            if self.action:
                t=min(1.,(d.time-self.begin)/1.9)
                if self.action=='drop': t=1-t
                k=int(t>=.5)
                v=t*2-k
                w=v*v*(3-2*v)
                d.ctrl[:]=(1-w)*self.poses[k]+w*self.poses[k+1]
            mj.mj_step(m,d)
            if self.present:
                contact=self.contacts()
                palms=all(a.get('root',0)>0 and not a.get('wrist',0) for a in self.pressures)
                self.stable=self.stable+.002 if contact==(1,1,0) and palms and self.height>self.base_z+.025 and abs(d.qvel[31])<.07 else 0.
        mj.mj_forward(m,d)
    def capture(self,seq,camera=True):
        m,d=self.m,self.d
        from lidar import scan
        cloud=scan(m,d)
        if not camera:
            return Frame(np.zeros((480,640,3),dtype='u1'),np.zeros((480,640),dtype='f'),
                         (604.,604.,319.5,239.5),seq,time.monotonic(),True,cloud,False)
        if not hasattr(self,'renderer'): self.renderer=mj.Renderer(m,480,640)
        r=self.renderer
        r.disable_depth_rendering()
        r.update_scene(d,camera='head_rgbd',scene_option=self.opt)
        rgb=r.render().copy()
        r.enable_depth_rendering()
        z=r.render().copy()
        z[(z>=m.stat.extent*m.vis.map.zfar*.99)|~np.isfinite(z)]=0
        f=240/math.tan(math.radians(m.cam_fovy[self.cam])*.5)
        return Frame(rgb,z,(f,f,319.5,239.5),seq,time.monotonic(),True,cloud)

    def close(self):
        if hasattr(self,'renderer'):
            self.renderer.close()
            del self.renderer

    def ray(self,f,target):
        fx,fy,cx,cy=f.k
        local=np.array([(target.u-cx)/fx,(cy-target.v)/fy,-1.])
        direction=self.d.cam_xmat[self.cam].reshape(3,3)@local
        geom=np.zeros(1,dtype=np.int32)
        distance=mj.mj_ray(self.m,self.d,self.d.cam_xpos[self.cam],direction/np.linalg.norm(direction),
                           self.opt.geomgroup,1,-1,geom)
        return float(distance),int(geom[0])
