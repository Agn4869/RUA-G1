"""Local RGB-D observations. No persistence, cloud or control dependencies."""
from dataclasses import dataclass
import time
import numpy as np
from scipy import ndimage as nd

@dataclass
class Frame:
    rgb: np.ndarray
    z: np.ndarray
    k: tuple
    seq: int
    stamp: float
    demo: bool = False
    cloud: object = None
    camera_ok: bool = True

    def fresh(self, now=None):
        age=(time.monotonic() if now is None else now)-self.stamp
        return 0 <= age <= 8

@dataclass
class Target:
    box: tuple
    u: int
    v: int
    xyz: tuple
    @property
    def distance(self):
        return float(np.linalg.norm(self.xyz))

def decode(raw, started):
    header,_,data=raw.partition(b'\n')
    h=header.split()
    if h==[b'NO_CAMERA']: raise ValueError('开发板没有识别到 D435i，已停止刷新。')
    if h==[b'MULTIPLE_CAMERAS']: raise ValueError('发现多台相机，无法确认哪台是头部相机。')
    if len(h)!=9 or h[0]!=b'FRAME' or h[2:4]!=[b'640',b'480'] or len(data)!=640*480*5:
        raise ValueError('没有取得完整的配准画面，已停止刷新。')
    fx,fy,cx,cy,unit=map(float,h[4:])
    if not (100<fx<2000 and 100<fy<2000 and 0<cx<640 and 0<cy<480 and 0<unit<0.1):
        raise ValueError('镜头参数异常，不能测距。')
    z=np.frombuffer(data,'<u2',307200).reshape(480,640).astype('f')*unit
    rgb=np.frombuffer(data,'u1',offset=614400).reshape(480,640,3)
    f=Frame(rgb,z,(fx,fy,cx,cy),int(h[1]),started)
    if not f.fresh(): raise ValueError('取景耗时太长，画面已过期。')
    return f

def valid(z):
    return np.isfinite(z)&(z>=.25)&(z<=6.)

def sample(f,u,v,box):
    if not f.fresh() or not valid(f.z[v,u]): return None
    a=f.z[max(0,v-4):v+5,max(0,u-4):u+5]
    vals=a[valid(a)]
    if vals.size<a.size*.75: return None
    lo,z,hi=np.percentile(vals,[10,50,90])
    if hi-lo>max(.03,z*.045) or abs(f.z[v,u]-z)>max(.03,z*.045): return None
    fx,fy,cx,cy=f.k
    return Target(box,u,v,((u-cx)*z/fx,(v-cy)*z/fy,z))

def boxes(f):
    # Conservative kraft-paper colour + rectangular, depth-consistent region.
    # A proposal is never a certified grasp or a semantic object label.
    if not f.fresh(): return []
    r,g,b=np.moveaxis(f.rgb.astype('f'),2,0)
    brown=(r>88)&(g>53)&(r>g*1.09)&(g>b*1.14)&(b>25)&(r<2*g)&(g<2.6*b)
    labels,n=nd.label(nd.binary_closing(brown[::2,::2],iterations=3))
    results=[]
    for label,slices in enumerate(nd.find_objects(labels),1):
        sy,sx=slices
        x,y=sx.start*2,sy.start*2
        w,h=2*(sx.stop-sx.start),2*(sy.stop-sy.start)
        if w<44 or h<40 or not .48<w/h<3.2 or w*h>164000: continue
        region=labels[slices]==label
        if region.mean()<.56: continue
        zz=f.z[y:y+h:2,x:x+w:2][region]
        d=zz[valid(zz)]
        if d.size < .68*zz.size: continue
        low,mid,high=np.percentile(d,[15,50,85])
        if high-low>max(.22,mid*.18): continue
        for du,dv in ((.5,.58),(.4,.58),(.6,.58),(.5,.68),(.5,.43)):
            u,v=x+int(w*du),y+int(h*dv)
            if not brown[v,u]: continue
            p=sample(f,u,v,(x,y,w,h))
            if p and abs(p.xyz[2]-mid)<max(.12,.1*mid):
                results.append(p)
                break
    return sorted(results,key=lambda p:p.u)

def center(f):
    return sample(f,320,240,(299,219,42,42))

def choose(f,kind,found):
    if not f.fresh(): return None,'画面已过期，请重新观察。'
    if kind=='center':
        p=center(f)
        return (p,'中央表面') if p else (None,'中央深度缺失或跨越了前后两个表面。')
    if not found:
        return None,'没有找到深度可靠的牛皮色纸箱候选。请让箱面完整入镜，或说“测正前方”。'
    if len(found)>1:
        if kind=='left': return found[0],'最左侧纸箱候选'
        if kind=='right': return found[-1],'最右侧纸箱候选'
        return None,'画面里有多个纸箱候选。要看最左侧还是最右侧？'
    if kind in ('left','right') and ((kind=='left') != (found[0].u<320)):
        return None,'指定一侧没有可靠的候选，已停止选择。'
    return found[0],'纸箱候选'
