"""Parametric room for an office drink retrieval trial, in SI units.

All camera and body names in this module describe the environment. No policy
can infer calibration or the robot's reach from this scene definition.
"""
import json
from collections import defaultdict
from itertools import pairwise
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from gala.simulation.office_materials import graphics

CONFIG=Path(__file__).resolve().parents[4]/'assets/office'/'assets/office/dimensions.json'
TAU=2*np.pi
WHITE=(.90,.90,.88)
IVORY=(.965,.944,.89)
TRIM=(.91,.79,.51)
STEEL=(.59,.61,.63)
INK=(.078,.087,.10)
CLEAR=(0,0,0,0)
LAYOUTS=('table','basket','fridge')


def fmt(x):
    if isinstance(x,(tuple,list,np.ndarray)):
        return " ".join(f"{v:.8g}" for v in np.ravel(x))
    if isinstance(x,(float,np.floating)):
        return f"{x:.9g}"
    return str(x)


def add(parent,tag,**attrs):
    return ET.SubElement(parent,tag,{k:fmt(v) for k,v in attrs.items() if v is not None})


def geom(parent,kind,pos,size,color,*,collide=True,**kw):
    if isinstance(color,str):
        kw.update(material=color)
    else:
        kw.update(rgba=(*color,1) if len(color)==3 else color)
    if not collide:
        kw.update(contype=0,conaffinity=0,mass=0,group=2)
    elif color==CLEAR:
        kw.update(group=3)
    return add(parent,"geom",type=kind,pos=pos,size=size,**kw)


def box(parent,center,dims,color,**kw):
    return geom(parent,'box',center,np.asarray(dims)/2,color,**kw)


def rod(parent,p,q,r,c,**kw):
    return geom(parent,'capsule',None,r,c,fromto=(*p,*q),**kw)


def quat(axis,deg):
    return np.roll(Rotation.from_euler(axis,deg,degrees=True).as_quat(),1)


def look(world,name,eye,target,fov):
    back=np.subtract(eye,target).astype(float)
    back/=np.linalg.norm(back)
    right=np.cross([0,0,1],back)
    right/=np.linalg.norm(right)
    add(world,"camera",name=name,pos=eye,xyaxes=(*right,*np.cross(back,right)),fovy=fov)


def load(path=CONFIG):
    raw=json.loads(Path(path).read_text())
    if raw['ruler_mm']!=300:raise ValueError('unexpected_ruler')
    def convert(k,v):
        if k.endswith('_g'): return v/1000.
        if k.endswith(('_kg','_Nm','_Nms','_deg','_ml')) or isinstance(v,bool):return v
        return np.asarray(v,dtype=float)/1000. if isinstance(v,list) else v/1000.
    cfg={k:{n:convert(n,v) for n,v in group.items()} for k,group in raw.items() if isinstance(group,dict)}
    t,b,c,f=(cfg[n] for n in ('table','basket','can','fridge'))
    if not (f["hinge_right"] and 0<f['slot_width']<f['door_thickness']-.012 and .02<f['slot_height']+f['slot_from_gap']<min(f["split"],f["height"]-f["split"])-.015 and f['split']+.075<f['shelf_z']<f['height']-.42 and f['depth']>.38):
        raise ValueError("invalid_fridge")
    if not (0<c['lid_diameter']<c['diameter']<b['base_short']<b['mouth_short']<b['mouth_long'] and b['base_long']<b['mouth_long'] and b['total_height']-b['rim_height']>b['arch_diameter']+.03 and t['height']>t['top']+.15):
        raise ValueError("invalid_dimensions")
    dims=np.array([t['width'],t['length']])
    if np.any(abs(b["offset_xy"])+np.array([b['mouth_long'],b['mouth_short']])/2 >dims/2+.0001) or np.any(abs(c["table_offset_xy"])+c['diameter']/2>dims/2):
        raise ValueError("outside_table")
    return cfg


class Office:
    def __init__(self,folder,config=CONFIG):
        self.folder=Path(folder)
        self.folder.mkdir(parents=True,exist_ok=True)
        self.config=Path(config)
        self.cfg=load(config)
        self.root=ET.Element('mujoco',model='Gala_office')
        add(self.root,'compiler',angle='radian',autolimits='true')
        add(self.root,'option',integrator='implicitfast',timestep=.002,cone='elliptic',iterations=65)
        add(self.root,'statistic',center=[2.75,-.9,1.2],extent=6.3)
        vis=add(self.root,'visual')
        add(vis,'global',offwidth=1600,offheight=1200,azimuth=96,elevation=-12)
        add(vis,'map',znear=.0025,zfar=8,shadowscale=1.2)
        add(vis,'quality',shadowsize=4096,offsamples=4,numslices=36,numstacks=15)
        add(vis,'headlight',ambient=[.50,.50,.51],diffuse=[.21,.21,.22],specular=[.22,.22,.22])
        self.assets=add(self.root,'asset')
        self.world=add(self.root,'worldbody')
        graphics(self.folder)
        for tex in ['carpet','oak','upper','lower','cola']:
            add(self.assets,'texture',type='2d',name=tex,file=tex+'.png')
            add(self.assets,'material',name=tex,texture=tex,texrepeat=[16,16] if tex=='carpet' else [1,1],specular=.04 if tex=='carpet' else .29,shininess=.4)
        for name,col,spec in [('brushed_steel',STEEL,.65),('aluminium',(.84,.85,.86),.85),('enamel',IVORY,.32),('edge',(.74,.56,.32),.18),('ruby',(.75,.018,.026),.5)]:
            add(self.assets,'material',name=name,rgba=(*col,1),specular=spec,shininess=.52)
        self.bodies={}
        self.pantry=add(self.world,'body',name="pantry",pos=(*self.cfg["office"]["pantry_xy"],0),quat=quat('z',90))
        self.room()
        self.table()
        self.basket()
        self.can()
        self.fridge()
        self.surroundings()
        self.cameras()

    def body(self,name,pos):
        parent=self.pantry if name in {"fridge_cabinet","fridge_door","freezer_door","tea_table","drink_cooler"} else self.world
        b=add(parent,'body',name=name,pos=pos)
        self.bodies[name]=b
        return b

    def mesh(self,parent,name,verts,faces,material,uv=None):
        # Visual meshes have no collision hull. Write explicit UVs in OBJ order.
        path=self.folder/(name+'.obj')
        with path.open('w') as stream:
            np.savetxt(stream,verts,fmt="v %.7f %.7f %.7f")
            if uv is not None:
                np.savetxt(stream,uv,fmt="vt %.7f %.7f")
                np.savetxt(stream,np.repeat(np.asarray(faces)+1,2,axis=1),fmt="f %d/%d %d/%d %d/%d")
            else:np.savetxt(stream,np.asarray(faces)+1,fmt="f %d %d %d")
        add(self.assets,'mesh',name=name,file=path.name,inertia="shell",smoothnormal='true')
        geom(parent,"mesh",None,None,material,mesh=name,name=name,collide=False)

    def sheet(self,parent,name,origin,x,y,material):
        o=np.array(origin)
        x,y=np.array(x),np.array(y)
        normal=np.cross(x,y)
        normal/=np.linalg.norm(normal)
        v=[o,o+x,o+x+y,o+y,o+(x+y)*.5+normal*.00008]
        self.mesh(parent,name,v,[[i,(i+1)%4,4] for i in range(4)],material,[[0,0],[1,0],[1,1],[0,1],[.5,.5]])

    def room(self):
        from gala.simulation.office_room import furnish
        world=self.world
        add(world,'light',name='ceiling',pos=[1.15,-3.15,3.18],dir=[.1,.35,-1],diffuse=[.41,.39,.36],ambient=[.043,.043,.05],specular=[.4,.4,.4],cutoff=62,exponent=1,attenuation=[1,0,0])
        add(world,'light',name='fill',pos=[5,-6,2.84],dir=[-.37,.58,-1],diffuse=[.23,.24,.27],specular=[.18,.18,.2],castshadow='false',attenuation=[1,0,0],cutoff=85)
        add(world,'light',name='kitchen',pos=[-1.65,-3.96,2.74],dir=[-.55,.25,-1],diffuse=[.28,.28,.26],specular=[.21,.2,.16],castshadow='false',attenuation=[1,.1,.01],cutoff=58)
        geom(world,'plane',[2.9,-4.15,0],[8,8,.05],'carpet',name='fetch_coke_floor',friction=[1,.005,.0001])
        furnish(self)

    def table(self):
        t=self.cfg['table']
        w,l,h,th=(t[k] for k in ('width','length','height','top'))
        tab=self.body('table',(*t['center_xy'],0))
        box(tab,[0,0,h-th/2],[w,l,th],'edge',name='top',friction=[.73,.005,.0001])
        self.sheet(tab,'grain_top',[-w/2,-l/2,h+.00004],[w,0,0],[0,l,0],'oak')
        for s in [-1,1]:
            y=(l/2-.085)*s
            box(tab,[0,y,h/2+.02],[.064,.082,h-.115],WHITE)
            box(tab,[0,y,h-th-.017],[w*.76,.056,.034],STEEL)
            box(tab,[0,y,.073],[.62*w,.055,.03],'brushed_steel')
            for side in [-1,1]:
                x=side*(w*.418-.01)
                rod(tab,(side*.096,y,.075),(x,y,.063),.016,'brushed_steel')
                box(tab,[x,y,.049],[.022,.033,.03],STEEL)
                for off in [-1,1]:
                    geom(tab,'cylinder',[x+off*.010,y,.023],[.023,.006],(.12,.12,.13),quat=quat("y",90))
                geom(tab,'cylinder',[x+side*.016,y,.023],[.014,.002],WHITE,quat=quat("y",90),collide=False)
        box(tab,[0,0,h-th-.021],[.078,l-.16,.041],(.78,.79,.79))

    def basket(self):
        b=self.cfg['basket']
        t=self.cfg['table']
        origin=t['center_xy']+b['offset_xy']
        basket=self.body('basket',(*origin,t['height']+.0001))
        add(basket,'freejoint',name='basket_free')
        strips=defaultdict(list)
        rng=np.random.default_rng(371)
        r=b['arch_diameter']/2
        h=b['rim_height']
        a0,b0=b['base_long']/2-.004,b['base_short']/2-.004
        a1,b1=b['mouth_long']/2-.004,b['mouth_short']/2-.004
        ztop=b['total_height']-r
        mass=b['mass_g']
        # Approximate rigid-body moments for a hollow basket with a light arch.
        inertia=mass*np.array([.44*b1**2+.075*ztop**2,.44*a1**2+.075*ztop**2,.47*(a1**2+b1**2)])
        add(basket,'inertial',mass=mass,pos=[0,0,.62*h],diaginertia=inertia)
        palette=[(.91,.774,.545),(.84,.693,.46),(.95,.844,.65),(.80,.646,.435),(.90,.753,.523),(.95,.813,.56)]
        def tube(points,normal,width,thick,color,n=6):
            points=np.asarray(points)
            tangent=np.gradient(points,axis=0)
            tangent/=np.linalg.norm(tangent,axis=1)[:,None]
            side=np.cross(tangent,normal)
            side/=np.maximum(1e-9,np.linalg.norm(side,axis=1)[:,None])
            out=np.cross(side,tangent)
            angle=np.arange(n)*TAU/n
            v=points[:,None,:]+side[:,None,:]*width*np.cos(angle)[None,:,None]+out[:,None,:]*thick*np.sin(angle)[None,:,None]
            i=np.arange((len(points)-1)*n)
            j=i+1-n*((i+1)%n==0)
            faces=np.concatenate([np.stack([i,i+n,j],1),np.stack([i+n,j+n,j],1)])
            strips[int(color)].append((v.reshape(-1,3),faces))
        def wall(theta,z,delta=0):
            phase=np.clip((z-.004)/(h-.004),0,1)
            shape=phase**.79
            return np.stack([(a0+(a1-a0)*shape+delta)*np.cos(theta),(b0+(b1-b0)*shape+delta)*np.sin(theta),np.broadcast_to(z,np.broadcast(theta,z).shape)],axis=-1)
        def hull(name,vs):
            add(self.assets,'mesh',name=name,vertex=vs)
            # Coarse reeds under a horizontal can add rolling resistance.
            base=name=='bottom'
            geom(basket,'mesh',None,None,CLEAR,name=name,mesh=name,condim=6 if base else 3,friction=[.92,.004,.004 if base else .0001])
        ang=np.linspace(0,TAU,29)
        hull("bottom",np.vstack([wall(ang[:-1],z) for z in [0,.009]]))
        for i,(a,bb) in enumerate(pairwise(ang)):
            hull(f'wall_{i}',[wall(t,z,dx) for t in (a,bb) for z in (.004,.5*h,h) for dx in (-.004,.004)])
        # Thin flattened willow strips, alternating over and under vertical stakes.
        u=np.linspace(0,TAU,281)
        norm=np.stack([np.cos(u),np.sin(u),np.zeros_like(u)],1)
        pitch=(h-.022)/12
        for i in range(13):
            phase=i*np.pi
            z=.013+i*pitch+.0015*np.sin(u*4+i*.72)+.001*np.sin(u*15+phase)
            tube(wall(u,z,.0025*np.cos(u*15+phase)),norm,.00348,.00118,rng.integers(6))
        for i in range(30):
            z=np.linspace(.0025,h-.004,64)
            theta=TAU*i/30+.009*np.sin(z*41+i)
            tube(wall(theta,z,-.0027*np.cos(np.pi*(z-.013)/pitch+i*np.pi)),np.stack([np.cos(theta),np.sin(theta),np.zeros_like(theta)],1),.0032,.00124,rng.integers(6))
        for z in [.0045,h-.004]:
            for j in range(3):
                q=30*u+TAU*j/3
                tube(wall(u,z+.0019*np.sin(q),.0019*np.cos(q)),norm,.00212,.0021,2*j)
        # Basket floor with crossing spokes in the middle and elliptical weave.
        for k in range(16):
            radius=(k+1)/16
            tube(np.stack([radius*a0*np.cos(u),radius*b0*np.sin(u),.0054+.0013*np.sin(12*u+k*np.pi)],1),[0,0,1],.0041,.00155,rng.integers(6))
        for k in range(12):
            q=k*np.pi/12
            radius=np.linspace(-1,1,82)
            tube(np.stack([radius*a0*np.cos(q),radius*b0*np.sin(q),.0042-.00145*np.sin(radius*16*np.pi+k*np.pi)],1),[0,0,1],.00255,.00125,rng.integers(6))
        # Arch runs across the short dimension, with bindings at both feet only.
        def arch(theta):
            return np.stack([0*theta,(b1-.003)*np.sin(theta),h-.017+(ztop-h+.017)*np.cos(theta)],1)
        path=arch(np.linspace(-np.pi/2,np.pi/2,39))
        for i,(p,q) in enumerate(pairwise(path)):
            rod(basket,p,q,r,CLEAR,name=f'arch_{i}',friction=[1,.005,.0001])
        u=np.linspace(-np.pi/2,np.pi/2,500)
        center=arch(u)
        tang=np.gradient(center,axis=0)
        tang/=np.linalg.norm(tang,axis=1)[:,None]
        outward=np.cross(tang,[1,0,0])
        for j in range(7):
            q=u*13+j*TAU/7
            tube(center+r*.66*(np.cos(q)[:,None]*outward+np.sin(q)[:,None]*[1,0,0]),outward,r*.34,r*.34,j%6)
        for s in (-1,1):
            u=np.linspace(0,TAU*8,165)
            tube(np.stack([.0101*np.cos(u),s*(b1-.003)+.0093*np.sin(u),h-.014+u*.00045],1),[0,0,1],.00149,.0013,3)
        for index,parts in strips.items():
            vs,fs=[],[]
            offset=0
            for v,f in parts:
                vs.append(v)
                fs.append(f+offset)
                offset+=len(v)
            self.mesh(basket,f"reed_{index}",np.vstack(vs),np.vstack(fs),palette[index])

    def can(self):
        c=self.cfg['can']
        t=self.cfg['table']
        r=c['diameter']/2
        lip=c['lid_diameter']/2
        h=c['height']/2
        z=h-.009
        can=self.body('bottle',(*(t['center_xy']+c['table_offset_xy']),t['height']+h+.0002))
        add(can,'freejoint',name='bottle_free')
        geom(can,'cylinder',[0,0,0],[r,h],CLEAR,mass=c['mass_g'],name='can_collision',condim=6,friction=[1.05,.004,.0006])
        # Red printed aluminium side with a reduced neck. Top lip and tab are visual.
        n=124
        u=np.linspace(0,1,n+1)
        theta=u*TAU-np.pi
        levels=[(-h+.002,lip),(-z-.004,r-.002),(-z,r),(z,r),(z+.002,r-.0006),(h-.002,lip)]
        v=np.vstack([np.stack([radius*np.cos(theta),radius*np.sin(theta),0*u+level],1) for level,radius in levels])
        uv=np.vstack([np.stack([u,0*u+np.clip((level+z)/(2*z),.001,.999)],1) for level,_ in levels])
        a=np.concatenate([np.arange(n)+(n+1)*i for i in range(len(levels)-1)])
        faces=np.vstack([np.stack([a,a+1,a+n+1],1),np.stack([a+1,a+n+2,a+n+1],1)])
        self.mesh(can,'can_label',v,faces,'cola',uv)
        for sign in [-1,1]:
            for rz,offset,hh,col in [(lip,h-.0011,.0011,'aluminium'),(lip-.00125,h-.00088,.00098,STEEL),(lip-.0024,h-.00072,.00091,'aluminium')]:
                geom(can,'cylinder',[0,0,sign*offset],[rz,hh],col,collide=False)
        geom(can,'ellipsoid',[0,-.010,h+.0002],[.009,.007,.00032],(.18,.18,.18),collide=False)
        geom(can,'ellipsoid',[0,.0055,h+.0008],[.0075,.013,.00076],'brushed_steel',collide=False)
        geom(can,'ellipsoid',[0,.010,h+.00155],[.0045,.0045,.00022],(.29,.28,.28),collide=False)
        geom(can,'cylinder',[0,0,h+.0016],[.0022,.00043],'aluminium',collide=False)

    def fridge(self):
        f=self.cfg['fridge']
        w,d,h,g,split,depth=(f[k] for k in ('width','depth','height','gap','split','door_thickness'))
        cab=self.body('fridge_cabinet',[0,0,0])
        front=depth+.006
        mid=(front+d)/2
        for s in [-1,1]:
            box(cab,[s*(w/2-.018),mid,h/2],[.036,d-front,h],WHITE,name='fridge_left' if s<0 else 'fridge_right')
        box(cab,[0,d-.021,h/2],[w-.07,.042,h],IVORY,name='fridge_back')
        for z,name in [(.028,'base'),(split,'partition'),(h-.024,'top')]:
            box(cab,[0,mid,z],[w-.071,d-front,.046],'enamel',name='fridge_'+name)
        for i,s in enumerate([.17,split*.52,split*.765,f['shelf_z'],f["shelf_z"]+.214,h-.224]):
            box(cab,[0,mid,s-.006],[w-.076,d-front-.105,.012],(.78,.86,.87),name='fridge_shelf' if i==3 else f'tray_{i}',friction=[.65,.003,.0001])
            box(cab,[0,front+.048,s-.008],[w-.075,.012,.016],IVORY)
        box(cab,[0,d-.045,h-.098],[.19,.015,.035],(.87,.9,.91))
        # Keep the inner arc of either door clear. +Y runs from the front towards the wall.
        pivot_x=w/2-.007
        pivot_y=.010
        for upper in (True,False):
            tag='fridge_door' if upper else 'freezer_door'
            bottom,top=(split+g/2,h) if upper else (.016,split-g/2)
            height=top-bottom
            door=self.body(tag,(pivot_x,pivot_y,bottom))
            add(door,'joint',name=tag+'_hinge',type='hinge',axis=[0,0,1],range=[0,np.deg2rad(f['max_open_deg'])],damping=f['damping_Nms'],frictionloss=f['friction_torque_Nm'],armature=.004)
            left=-w/2-pivot_x
            right=w/2-pivot_x
            mass=f['door_masses_kg'][0 if upper else 1]
            add(door,'inertial',mass=mass,pos=[-pivot_x,depth/2-pivot_y,height/2],diaginertia=mass/12*np.array([height**2+depth**2,height**2+w**2,w**2+depth**2]))
            def block(name,x0,x1,y0,y1,z0,z1,col):
                box(door,[(x0+x1)/2,(y0+y1)/2-pivot_y,(z0+z1)/2],[x1-x0,y1-y0,z1-z0],col,name=tag+'_'+name,friction=[.67,.003,.0001])
            s0=f['slot_from_gap'] if upper else height-f['slot_from_gap']-f['slot_height']
            s1=s0+f['slot_height']
            y0=(depth-f['slot_width'])/2
            y1=depth-y0
            edge=left+f['slot_reach']
            # True open negative space on the left. The front lip can be hooked
            # from behind. There is no protruding bar or invisible full-width box.
            block('core',edge+.002,right,0,depth,0,height,'enamel')
            block('below',left,edge+.002,0,depth,0,s0,'enamel')
            block('above',left,edge+.002,0,depth,s1,height,'enamel')
            block('lip',left,edge+.002,0,y0,s0,s1,IVORY)
            block('rear',left,edge+.002,y1,depth,s0,s1,IVORY)
            block('slot_back',edge,edge+.002,y0,y1,s0,s1,(.83,.674,.345))
            box(door,[-pivot_x,.5*depth-pivot_y,.0028],[w+.001,depth+.001,.0056],TRIM,collide=False)
            box(door,[-pivot_x,.5*depth-pivot_y,height-.0028],[w+.001,depth+.001,.0056],TRIM,collide=False)
            # Recessed seal and edge strips, with no hidden contact geometry.
            box(door,[-pivot_x,depth+.001-pivot_y,height/2],[w-.012,.002,height-.023],(.56,.55,.54),collide=False)
            self.sheet(door,tag+'_art',[left+.002,-pivot_y-.00035,.006],[w-.004,0,0],[0,0,height-.012],"upper" if upper else "lower")
            for z in [s0,s1]:
                rod(door,(left-.00025,y0-pivot_y,z),(left-.00025,y1-pivot_y,z),.0019,TRIM,collide=False)
            for y in [y0,y1]:
                rod(door,(left-.0002,y-pivot_y,s0),(left-.0002,y-pivot_y,s1),.0019,TRIM,collide=False)

    def surroundings(self):
        f=self.cfg['fridge']
        nb=self.cfg['neighbors']
        hw=f['width']/2
        front=nb['tea_table_front_y']
        top=nb['tea_table_height']
        desk=self.body('tea_table',(-hw-nb["tea_table_gap"]-.85,front,0))
        box(desk,[0,.309,top-.017],[1.70,.618,.034],(.48,.22,.13),name="tea_top")
        for x in (-.82,.82):
            for y in (.036,.585):
                box(desk,[x,y,(top-.034)/2],[.042,.042,top-.034],INK)
        for k in (-.554,-.005):
            box(desk,[k,.295,top+.144],[.527,.395,.288],IVORY)
            box(desk,[k-.045,.094,top+.143],[.418,.011,.235],INK if k<-.1 else STEEL)
            for z in (.092,.197):
                geom(desk,'cylinder',[k+.209,.085,top+z],[.031,.013],STEEL,quat=quat('x',90))
        desk=add(desk,"body",pos=[.424,0,0])
        # Kettle, filter pitcher, cups and a small appliance on the fridge.
        geom(desk,"cylinder",[.272,.295,top+.014],[.094,.014],INK)
        geom(desk,"cylinder",[.272,.295,top+.129],[.083,.104],"brushed_steel")
        geom(desk,"ellipsoid",[.272,.295,top+.225],[.083,.083,.032],"brushed_steel")
        geom(desk,"cylinder",[.272,.295,top+.251],[.046,.006],INK)
        for p,q in [((.272,.23,top+.221),(.272,.176,top+.212)),((.272,.176,top+.212),(.272,.167,top+.046)),((.272,.167,top+.046),(.272,.226,top+.033))]:
            rod(desk,p,q,.013,INK)
        geom(desk,'cylinder',[.113,.42,top+.131],[.095,.131],(.65,.71,.76))
        geom(desk,'ellipsoid',[.113,.42,top+.26],[.097,.096,.023],(.1,.15,.25))
        for j in range(4):
            geom(desk,'cylinder',[-.08+.09*j,.189,top+.053],[.037,.053],IVORY)
            geom(desk,'cylinder',[-.08+.09*j,.189,top+.106],[.032,.0015],(.56,.52,.48),collide=False)
        cab=self.bodies["fridge_cabinet"]
        box(cab,[-.112,.35,f["height"]+.088],[.189,.22,.176],INK)
        for j in range(4):
            box(cab,[-.159+.034*j,.236,f["height"]+.088],[.029,.009,.158],(.145,.16,.185),collide=False)
        # Glass-front beverage cabinet, providing a real clearance limit on the right.
        unit=self.body("drink_cooler",[hw+nb["cooler_gap"]+.302,nb["cooler_front_y"],0])
        box(unit,[0,.336,.977],[.604,.672,1.954],CLEAR,name="cooler_envelope")
        printer=add(self.pantry,'body',name='printer',pos=[hw+nb["cooler_gap"]+.966,.30,0])
        box(printer,[0,0,.46],[.574,.594,.91],WHITE)
        box(printer,[0,0,.81],[.584,.621,.105],INK)
        box(printer,[0,.06,.976],[.54,.444,.114],IVORY)
        for z in (.245,.528):
            box(printer,[0,-.302,z],[.48,.02,.01],STEEL,collide=False)
        def facade(p,dim,col):
            box(unit,p,dim,col,collide=False)
        facade([0,.635,.989],[.596,.022,1.86],(.71,.73,.74))
        facade([0,.329,.092],[.604,.656,.184],INK)
        facade([0,.329,1.84],[.604,.656,.228],INK)
        for s in (-1,1):
            facade([s*.285,.33,.943],[.034,.66,1.55],INK)
            facade([s*.257,.06,.943],[.009,.014,1.54],(.97,.98,.96))
        colors=[(.78,.19,.12),(.23,.49,.68),(.92,.63,.18),(.21,.57,.29),(.77,.80,.79)]
        for j in range(6):
            z=.211+j*.245
            facade([0,.32,z],[.542,.51,.014],WHITE)
            for k in range(6):
                x=-.211+.0835*k
                col=colors[(k+2*j)%5]
                geom(unit,'cylinder',[x,.168,z+.085],[.034,.078],col,collide=False)
                geom(unit,'cylinder',[x,.168,z+.164],[.030,.0016],STEEL,collide=False)
                geom(unit,'cylinder',[x,.168,z+.1],[.0343,.012],IVORY,collide=False)
        facade([0,.021,.95],[.524,.008,1.535],(.73,.91,.97,.15))
        for j in range(8):facade([0,-.001,.031+j*.015],[.55,.003,.006],(.14,.15,.16))

    def cameras(self):
        t=self.cfg["table"]
        x,y=t['center_xy']
        h=t['height']
        u,v=t["center_xy"]+self.cfg["basket"]["offset_xy"]
        f=self.cfg['fridge']
        # Camera estimates fitted to the common landmarks of the three wide photos.
        for name,eye,yaw,pitch,focal in [
            ("overview",[3.44,-5.68,1.152],-8.9,-4.51,833),
            ("both",[3.19,-5.57,1.249],-38.18,-4.83,825),
            ("gantry",[3.44,-5.51,1.188],18.13,-6.10,810),
            ("workstations",[4.14,-2.66,1.37],-141,-6,809),
            ("return_view",[3.65,-1.98,1.47],-113,-7,830),
            ("glass_office",[3.44,-5.34,1.13],81,-5,865),
            ("junction",[1.25,-4.21,1.29],-70,-6,920),
            ("blocked",[2.45,-2.38,1.26],-97,-6,920)]:
            th,el=np.deg2rad([yaw,pitch])
            look(self.world,name,eye,eye+np.array([np.sin(th),np.cos(th),np.tan(el)]),np.rad2deg(2*np.arctan(640/focal)))
        look(self.world,"plan",[2.85,-4.38,13.6],[2.85,-4.37,0],43)
        look(self.world,"scale",[x+1.87,y-2.88,1.60],[x-.18,y-.60,.71],40)
        cx,cy=t["center_xy"]+self.cfg["can"]["table_offset_xy"]
        look(self.world,"can_view",[cx-.089,cy-.30,h+.177],[cx,cy,h+.062],31)
        look(self.world,"table_view",[x-.025,y-1.13,h+.79],[x,y,h+.087],41)
        look(self.world,"basket_view",[u+.348,v-.56,h+.464],[u+.012,v,h+.129],33)
        look(self.world,"weave",[u+.052,v-.16,h+.593],[u,v,h+.05],39)
        look(self.pantry,"fridge_view",[-.76,-2.12,1.41],[0,.18,f['height']*.54],51)
        look(self.pantry,"fridge_side",[-1.17,-.70,1.51],[-.14,.169,f['split']+.19],57)
        look(self.pantry,"inside",[-1.03,-1.65,1.32],[.02,0,f['shelf_z']],45)
        look(self.pantry,"recess",[-.59,-.14,f["split"]+.155],[-f["width"]/2,.03,f["split"]+.089],41)

    def place(self,layout):
        t,b,c,f=[self.cfg[name] for name in ("table","basket","can","fridge")]
        can=self.bodies["bottle"]
        if layout=='table':
            pos=(*(t['center_xy']+c['table_offset_xy']),t['height']+c['height']/2+.0001)
            rot=quat('z',-20)
        elif layout=='basket':
            pos=(*(t['center_xy']+b['offset_xy']+np.array([.014,-.007])),t['height']+.009+c['diameter']/2+.0004)
            rot=(Rotation.from_euler("z",-2.60)*Rotation.from_euler("y",np.pi/2)*Rotation.from_euler("z",-np.pi/2)).as_quat()
            rot=np.roll(rot,1)
        elif layout=='fridge':
            pos=(*(self.cfg['office']['pantry_xy']+[-.213,-.087]),f['shelf_z']+c['height']/2+.0002)
            rot=quat("z",82)
        else:raise ValueError("invalid_layout")
        can.set("pos",fmt(pos))
        can.set("quat",fmt(rot))

    def write(self,layout):
        self.place(layout)
        path=self.folder/(layout+".xml")
        ET.indent(self.root)
        ET.ElementTree(self.root).write(path,encoding="unicode")
        return path
