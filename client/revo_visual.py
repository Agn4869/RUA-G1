"""Visual-only Revo 2 articulation shared by the two joint views."""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[1]
HAND=ROOT/'assets/office/deps/brain/revo2_system'
SIDES=('left','right')
AXES=('thumb_proximal','thumb_metacarpal','index_proximal','middle_proximal','ring_proximal','pinky_proximal')
OPEN=(400,400,50,50,50,50)

def attach(root):
    asset=root.find('asset')
    robot=ET.parse(ROOT/'tests/fixtures/smoke_assets/g1_29dof_mode_15_brainco_hand.urdf')
    for side in SIDES:
        path=HAND/'mjcf'/('revo2_'+side+'.xml')
        model=ET.parse(path)
        base=model.find('worldbody/body')
        offset=robot.find(f"joint[@name='{side}_base_joint']/origin")
        quat=Rotation.from_euler('xyz',np.fromstring(offset.get('rpy'),sep=' ')).as_quat()
        base.set('pos',offset.get('xyz'))
        base.set('quat',' '.join(map(str,np.roll(quat,1))))
        meshes=set()
        for body in base.iter('body'):
            for geom in body.findall('geom'):
                if geom.get('class')!='visual':
                    body.remove(geom)
                    continue
                geom.attrib.pop('class')
                meshes.add(geom.get('mesh'))
                dark='_touch_' in geom.get('name','')
                geom.attrib.update(group='5',type='mesh',mass='0',contype='0',conaffinity='0',
                    rgba='.19 .24 .30 1' if dark else '.76 .79 .83 1')
        for mesh in model.findall('asset/mesh'):
            if mesh.get('name') in meshes:
                mesh.set('file',str((path.parent/mesh.get('file').replace(chr(92),'/')).resolve()))
                asset.append(mesh)
        wrist=root.find(f".//body[@name='{side}_wrist_yaw_link']")
        # Flange spans the two mounting origins in the G1 Mode 15 URDF.
        flange=robot.find(f"joint[@name='{side}_base2_joint']/origin")
        ET.SubElement(wrist,'geom',type='cylinder',fromto=flange.get('xyz')+' '+offset.get('xyz'),
            size='.027',group='5',contype='0',conaffinity='0',mass='0',rgba='.39 .43 .47 1')
        wrist.append(base)

def mapping(model):
    bindings=[]
    for side in SIDES:
        ref=ET.parse(HAND/'urdf'/f'revo2_{side}.urdf')
        for i,axis in enumerate(AXES):
            name=f'{side}_{axis}_joint'
            j=model.joint(name)
            lo,hi=map(float,j.range)
            bindings.append((side,i,int(j.qposadr[0]),lo,hi))
            for node in ref.findall('joint'):
                mimic=node.find('mimic')
                if mimic is None or mimic.get('joint')!=name:continue
                dest=model.joint(node.get('name'))
                scale=float(mimic.get('multiplier','1'))
                shift=float(mimic.get('offset','0'))
                bindings.append((side,i,int(dest.qposadr[0]),lo*scale+shift,hi*scale+shift))
    return bindings

def apply(d,bindings,values):
    for side,i,adr,lo,hi in bindings:
        fraction=max(0,min(1000,values.get(side,OPEN)[i]))/1000
        d.qpos[adr]=lo+(hi-lo)*fraction


class TableView:
    # Separate renderer so the camera and contacts used by the policy stay unchanged.
    def __init__(self,a):
        import agent_sim as sim
        def augment(root):
            sim.scene(root,with_table=a.with_table)
            attach(root)
        self.m=sim.virtual.build(augment,a.initial_q)
        self.d=sim.mj.MjData(self.m)
        self.bindings=mapping(self.m)
        self.joints=[(self.d.joint(a.m.joint(i).name).qpos,i)
                     for i in range(a.m.njnt)]
        self.camera=sim.mj.MjvCamera()
        self.camera.lookat[:]=[.22,0,.245]
        self.camera.distance=1.52
        self.camera.azimuth=137
        self.camera.elevation=-22
        self.opt=sim.mj.MjvOption()
        self.opt.geomgroup[3]=0
        self.opt.geomgroup[4]=0
        self.renderer=sim.mj.Renderer(self.m,640,1088)

    def frame(self,a,cam,revo,values,contacts=False):
        import mujoco as mj
        for dst,i in self.joints:dst[:]=a.d.joint(i).qpos
        apply(self.d,self.bindings,values)
        self.opt.geomgroup[5]=int(revo)
        self.opt.geomgroup[4]=int(contacts)
        for side in SIDES:
            self.m.geom(side+'_rubber_hand_visual').rgba[3]=0 if revo else .06 if contacts else 1
        if contacts:
            hit={int(i) for c in a.d.contact for i in c.geom}
            for i in a.pads:
                self.m.geom(a.m.geom(i).name).rgba[:]=[1,.32,.04,1] if i in hit else [.05,.8,.74,.34]
        mj.mj_forward(self.m,self.d)
        self.renderer.update_scene(self.d,camera=cam,scene_option=self.opt)
        return self.renderer.render()
