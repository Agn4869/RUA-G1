"""Conservative cues for Gala Office's 640×480 rendered head RGB-D pair.

Input only: RGB pixels and registered metric Z. No masks from the renderer,
object IDs, world coordinates, motion state, side camera or network. A matching
label is visual evidence, not proof of mobility, reachability or a grasp.
"""
import numpy as np
from scipy import ndimage as nd


class Observations(dict):
    """Only textual labels are serialized. Surface samples stay on this host."""
    def __init__(self):
        super().__init__()
        self.points={}

def _surface(caption,z,region,valid):
    # Pick a real inlying pixel on the detected surface, near its median depth.
    patch=z[region]
    ys,xs=np.where(valid)
    if not len(xs):return
    median=np.median(patch[valid])
    stable=valid & (np.abs(patch-median)<.025)
    interior=nd.binary_erosion(stable,iterations=1)
    ys,xs=np.where(interior)
    if not len(xs):return caption,None
    i=np.argmin(np.abs(patch[ys,xs]-median)+.00005*(np.abs(xs-np.median(xs))+np.abs(ys-np.median(ys))))
    u,v=int(xs[i]+region[1].start),int(ys[i]+region[0].start)
    return caption,(u,v,float(z[v,u]))

def _regions(mask):
    lab,n=nd.label(mask,structure=np.ones((3,3),np.uint8))
    if n>2400:  # noisy segmentation, no reliable isolated match
        return
    for i,(ys,xs) in enumerate(nd.find_objects(lab),1):
        yield ys,xs,lab[ys,xs]==i


def _basket(r,g,b,z,ok):
    # Look for densely interleaved strands and gaps in both directions. The
    # flat wood grain and shadows on the table have no matching depth gaps.
    straw=(r>68)&(r>1.09*g)&(g>1.16*b)&(b>20)&(r<1.61*g)&ok&(z<.79)
    if straw.sum()<12000:return
    far=nd.maximum_filter(z,3)
    near=nd.minimum_filter(z,3)
    edge=straw&(near>.0)&(far-z>.04)
    if edge.sum()<2700:return
    # The depth discontinuities must coincide with visible strand edges.
    contrast=nd.maximum_filter(g,3)-nd.minimum_filter(g,3)
    if np.mean(contrast[edge]>22)<.63:return
    dense=nd.uniform_filter(edge.astype('f'),25)>.075
    matches=[]
    for ys,xs,region in _regions(dense):
        h,w=region.shape
        if not (120<=w<=340 and 145<=h<=410 and .37<w/h<1.55):continue
        if region.sum()<15000 or region.mean()<.32:continue
        m=straw[ys,xs]&region
        if m.sum()<.68*region.sum():continue
        weave=edge[ys,xs]&region
        if any((np.diff(weave,axis=ax).sum(axis=ax)>14).sum()<70 for ax in (0,1)):continue
        if np.mean(((far-near)[ys,xs][m]<.02))<.37:continue
        low,mid,high=np.percentile(z[ys,xs][m],[10,50,90])
        if .085<high-low<.32:
            matches.append(_surface(f'藤色交织纹与网孔深度起伏，纹理区中位深度 {mid:.2f} 米',z,(ys,xs),m))
    if len(matches)==1:return matches[0]


def _door(r,g,b,z,ok):
    # Two aligned narrow gold outlines on a light panel, separated by a
    # horizontal seam. A single visible strip (including an open door) fails.
    gold=(r>b*1.20)&(g>b*1.12)&(r<1.22*g)&(b>45)
    if gold.sum()<1100:return
    pale=(r>126)&(np.maximum.reduce((r,g,b))-np.minimum.reduce((r,g,b))<30)&ok
    handles=[]
    seams=[]
    for ys,xs,region in _regions(gold):
        h,w=region.shape
        if h<25 or w<12:continue
        if w>1.45*h and w>63 and region.sum()>400:
            seams.append((xs.start,ys.start,ys.stop))
            continue
        if not (58<h<170 and 2.2<h/w<4.4 and .11<region.mean()<.4):continue
        if pale[ys,xs].mean()<.6 or ok[ys,xs][region].mean()<.94:continue
        y,x=np.where(region&ok[ys,xs])
        depth=z[ys,xs][y,x]
        if np.ptp(depth)<.04 or np.ptp(depth)>.2:continue
        if np.corrcoef(x,y)[0,1]>-.8 or np.corrcoef(y,depth)[0,1]<.7:continue
        handles.append((xs,ys,float(np.median(depth))))
    if len(handles)!=2:return
    (x1,y1,d1),(x2,y2,d2)=sorted(handles,key=lambda p:p[1].start)
    if not (0<=y2.start-y1.stop<=30 and abs(x1.start-x2.stop)<18 and .05<d2-d1<.21):return
    if not any(abs(x1.start-a)<22 and b<=y2.start<=c for a,b,c in seams):return
    # Use actual adjacent panel pixels, not the fixture or the handle trim.
    strip=(y1,slice(x1.stop,x1.stop+25))
    m=pale[strip]&(~gold[strip])
    if m.size<700 or m.mean()<.75:return
    depths=z[strip][m]
    if not .06<np.ptp(depths)<.25 or abs(np.median(depths)-d1)>.07:return
    return _surface(f'浅色门板、双段金边与横缝，门面中位深度 {np.median(depths):.2f} 米',z,strip,m)


def _box(r,g,b,z,ok):
    # Require the particular shipping sticker: ten evenly spaced dark bars on
    # a light patch. Other brown cartons in this office are not interchangeable.
    dark=(r+g+b<144)&ok&(z<.65)
    if dark.sum()<260 or dark.sum()>36000:return
    bars=[]
    for ys,xs,region in _regions(dark):
        h,w=region.shape
        if not (13<=h<=36 and 2<=w<=12 and h>2.3*w and .24<region.mean()<.93):continue
        bars.append(((xs.start+xs.stop)//2,(ys.start+ys.stop)//2,h))
    if len(bars)!=10:return
    x,y,heights=np.array(sorted(bars)).T
    pitch=float(np.median(np.diff(x)))
    if not (5<=pitch<=13 and np.ptp(heights)<4 and np.ptp(y)<6):return
    if np.max(np.abs(np.diff(x)-pitch))>2:return
    u,v=int(np.median(x)),int(np.median(y))
    unit=int(np.median(heights))
    if not (v>=8*unit and v+unit<480 and u>=3*unit and u+10*unit<640):return
    tag=(slice(v-unit//2,v+unit//2),slice(x[0]-4,x[-1]+4))
    light=(r>88)&(np.abs(r-g)<15)&(np.abs(g-b)<23)
    if light[tag].mean()<.45 or ok[tag].mean()<.98:return
    if np.ptp(z[tag])>.036:return
    # Check the two visible faces: approaching depth on the lid, then
    # increasing depth on the front wall, with a coherent fold across columns.
    carton=(r>74)&(r>1.45*g)&(r<1.86*g)&(g>1.8*b)&(b>15)
    tape=(r>80)&(r>1.26*g)&(r<1.54*g)&(g>1.58*b)&(b>26)
    face=(slice(v-8*unit,v+unit),slice(u-2*unit,u+10*unit))
    if ok[face].mean()<.96 or carton[face].mean()<.58:return
    seal=tape[face][:5*unit].mean(axis=0)>.74
    if not (.05<seal.mean()<.27):return
    if np.ptp(np.flatnonzero(seal))>3*unit:return
    profile=np.median(z[face],axis=1)
    fold=int(np.argmin(profile))
    if not 2*unit<fold<6*unit:return
    if min(profile[0],profile[-1])-profile[fold]<.032:return
    if np.mean(np.diff(profile[:fold])<0)<.90 or np.mean(np.diff(profile[fold:])>0)<.90:return
    if np.percentile(np.std(z[face],axis=1),95)>.006:return
    # On both sides of the label the cardboard silhouette must end at a
    # measured depth discontinuity. Reject swapped/misaligned depth frames.
    ys=slice(v-unit,v+unit)
    surface=carton[ys]&ok[ys]
    left=surface.argmax(axis=1)
    right=surface.shape[1]-1-surface[:,::-1].argmax(axis=1)
    rows=np.arange(left.size)
    if np.mean((left>4)&(right<635)&(left<u-unit)&(right>u+6*unit))<.85:return
    l,r0=left.clip(4,635),right.clip(4,635)
    depth=z[ys]
    if np.mean((depth[rows,l-4]-depth[rows,l+4]>.04)&
               (depth[rows,r0+4]-depth[rows,r0-4]>.04))<.8:return
    return _surface(f'牛皮纸箱、十条竖码贴签和封箱带，标签中位深度 {np.median(z[tag]):.2f} 米',z,tag,ok[tag])


def detect(rgb,z):
    """Return only independently visible candidates for this sensor profile."""
    if (not isinstance(rgb,np.ndarray) or rgb.shape!=(480,640,3) or rgb.dtype!=np.uint8
            or not isinstance(z,np.ndarray) or z.shape!=(480,640) or z.dtype.kind!='f'):
        return {}
    ok=np.isfinite(z)&(z>=.25)&(z<=4.)
    if ok.sum()<3000:return {}
    depth=np.where(ok,z,0).astype(np.float32,copy=False)
    r,g,b=np.moveaxis(rgb.astype(np.float32),2,0)
    hits=Observations()
    for name,check in (('basket',_basket),('fridge_door',_door),('box',_box)):
        evidence=check(r,g,b,depth,ok)
        if evidence:
            caption,point=evidence
            hits[name]=caption
            if point is not None:hits.points[name]=point
    return hits
