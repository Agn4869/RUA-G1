"""Render reconstructed contacts from local feedback only. No hardware transport."""
import csv, json, sys
from pathlib import Path
import numpy as np
import mujoco as mj
import matplotlib
matplotlib.use("Agg")
from matplotlib import pyplot as plt
from matplotlib.font_manager import FontProperties
from matplotlib.patches import Circle
root=Path(__file__).resolve().parents[1]
sys.path[:0]=[str(root),str(root/'sim'),str(root/'client')]
from agent.live_agent import step_model
out=root/'audit/reports/contact-replay'
out.mkdir(parents=True,exist_ok=True)
def reconstruct(code):
    alt=code.startswith('114')
    base=json.loads(next((root/'audit/reports/G1-20261223-1506').glob('tracking-179800965*.json')).read_text())['post_release']['samples'][-1]['q29_rad'] if alt else json.loads((root/'audit/idle_g1.json').read_text())['q']
    path=next((root/'audit/feedback').glob('20261223-'+code+'*.csv'))
    groups={}
    for row in csv.DictReader(path.open(encoding='utf-8-sig')):
        groups.setdefault(float(row['elapsed_s']),{})[int(row['joint'])]=float(row['actual_deg'])
    times=list(groups)
    arms=np.radians([[a[i] for i in range(15,29)] for a in groups.values()])
    m,d,*_=step_model({},np.r_[base[:15],arms[0]])
    names=('right_hip_yaw_link_shell','right_rubber_part45') if alt else ('puppet_collision_right_thigh','right_rubber_part43')
    ids=[m.geom(x).id for x in names]
    peak=None
    for i,(a,b) in enumerate(zip(arms,arms[1:])):
        n=max(1,int(np.ceil(max(abs(b-a))/.01)))
        for k,q in enumerate(np.linspace(a,b,n+1)):
            d.qpos[:]=q
            mj.mj_forward(m,d)
            for c in d.contact:
                if set(c.geom)==set(ids) and (peak is None or c.dist<peak[0]):
                    peak=(c.dist,c.pos.copy(),q.copy(),times[i]+(times[i+1]-times[i])*k/n,k not in (0,n))
    dist,pos,q,sec,interp=peak
    d.qpos[:]=q
    mj.mj_forward(m,d)
    print(code,dist* -1000,pos,sec,interp,flush=True)
    (out/(code+'.json')).write_text(json.dumps(dict(csv=path.name,seconds=sec,interpolated=interp,reference='post_release' if alt else 'idle_g1',q_rad=base[:15]+q.tolist(),names=names,depth_mm=-1000*dist,point_m=pos.tolist()),indent=2))
    return m,d,pos,-1000*dist,sec,names,ids,alt

def render(code):
    m,d,pos,depth,sec,names,ids,alt=reconstruct(code)
    m.vis.map.znear=.001
    m.vis.headlight.ambient[:]=.68
    m.vis.headlight.diffuse[:]=.56
    # Render-only group changes, after contact search. Never change model assets.
    m.geom_group[ids]=[5,4]
    m.geom_group[(m.geom_group==4)&(np.arange(m.ngeom)!=ids[1])]=3
    m.geom_rgba[ids,3]=1
    def picture(dist,az,el,overlay):
        cam=mj.MjvCamera()
        cam.lookat[:]=pos
        cam.distance=dist
        cam.azimuth=az
        cam.elevation=el
        opt=mj.MjvOption()
        def draw(group):
            opt.geomgroup[:]=0
            opt.geomgroup[group]=1
            opt.flags[mj.mjtVisFlag.mjVIS_CONVEXHULL]=int(group!=1)
            renderer.update_scene(d,camera=cam,scene_option=opt)
            sc=renderer.scene
            for flag in ('mjRND_SKYBOX','mjRND_SHADOW','mjRND_REFLECTION','mjRND_FOG'):
                sc.flags[getattr(mj.mjtRndFlag,flag)]=0
            return renderer.render().astype(float)/255
        rgb=draw(1)
        rgb[rgb.max(axis=2)==0]=[.085,.123,.18]
        if overlay:
            mask=draw(5)
            alpha=(mask.max(axis=2)>0)[:,:,None]*.56
            rgb=rgb*(1-alpha)+alpha*np.array([1,.09,.15])
            finger=(draw(4).max(axis=2)>0)[:,:,None]*.82
            rgb=rgb*(1-finger)+finger*np.array([1,.015,.02])
        return rgb
    fig=plt.figure(figsize=(15,7.4),facecolor='#f1f5fa')
    def txt(x,y,s,size=12,col='#122c45',bold=False):
        fig.text(x,y,s,va='center',fontproperties=FontProperties(fname='C:/Windows/Fonts/msyh'+('bd' if bold else '')+'.ttc'),fontsize=size,color=col)
    tag=code[:2]+':'+code[2:4]+':'+code[4:]
    txt(.03,.937,tag+'    /    右手与右'+('髋部' if alt else '大腿')+'   ·   模拟接触',21,bold=True)
    txt(.03,.876,'G1   /   MuJoCo 离线重建      反馈记录开始后 %.3f 秒     ·     最大穿透采样点'%sec)
    txt(.77,.933,'%.3f mm'%depth,23,'#c12335',True)
    txt(.77,.877,'模型穿透深度',11)
    with mj.Renderer(m,height=780,width=780) as renderer:
        for i,(title,dist,az,el) in enumerate([('01    外观网格',.92,155,-8),('02    同视角 · 碰撞体叠加',.92,155,-8),('03    放大 · '+('髋关节凸包' if alt else '大腿圆柱')+'与手指凸包',.245,177,-4)]):
            x=.03+i*.318
            ax=fig.add_axes([x,.195,.303,.614])
            ax.imshow(picture(dist,az,el,i>0));ax.set_axis_off()
            for r,c,w in [(14,'#132431',3),(13,'white',1.5),(3,'#ffcf47',2)]:
                ax.add_patch(Circle((389.5,389.5),r,fill=r==3,color=c,lw=w))
            txt(x,.161,title,12,bold=True)
    txt(.03,.097,'红色透视叠加    '+names[0]+'    ×    '+names[1]+'      /      黄点为模拟接触中心',12,'#a82234',True)
    txt(.03,.043,'双臂取自实测反馈，腰腿使用'+('释放后参考站姿 B' if alt else '静止参考站姿 A')+'。红色覆盖包括被外壳遮挡的部分，不能据此认定真机发生碰撞或量出外壳偏差。',10,'#52687f')
    fig.savefig(out/(code+'.png'),dpi=150)
    fig.savefig(out/(code+'-small.png'),dpi=55)
    plt.close(fig)
if __name__=='__main__':
    for code in sys.argv[1:] or ['112906','112919','114056','114110']:render(code)

