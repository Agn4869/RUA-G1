"""Single-frame head RGB-D evidence for the local Gala Office simulation.

The caller owns timestamp checks and before/after comparisons. Nothing here
reads simulator state. Missing keys mean insufficient evidence. Z distances
are optical depths in metres. Basket clearance is a local point-to-plane
estimate and does not imply contact, secure grasp, or successful release.
"""
import numpy as np
from scipy import ndimage as nd

# Intrinsics of the 640x480 OfficeSession head render. No camera extrinsics.
_F=604.0128784
_CX,_CY=319.5,239.5


def _point(seen,key,z):
    if key not in seen:return
    sample=getattr(seen,'points',{}).get(key)
    if type(sample) not in (tuple,list) or len(sample)!=3:return
    u,v,d=sample
    if type(u) is not int or type(v) is not int or not (0<=u<640 and 0<=v<480):return
    if type(d) is not float or not .25<=d<=4 or abs(d-z[v,u])>.00001:return
    return u,v,round(d,4)


def _wood_plane(g,straw,z):
    # Smooth, golden wood rather than a corrugated weave or a dark counter.
    # Fit inverse depth as a linear function of normalized image coordinates.
    # Require the plane to occupy a broad patch, not one small wood-coloured prop.
    contrast=nd.maximum_filter(g,5)-nd.minimum_filter(g,5)
    mask=straw&(z<1.20)&(contrast<18)&((nd.maximum_filter(z,5)-nd.minimum_filter(z,5))<.012)
    y,x=np.where(mask[::5,::5])
    if len(x)<2200 or np.ptp(x)<60 or np.ptp(y)<32:return
    y,x=y*5,x*5
    u=(x-_CX)/_F
    v=(y-_CY)/_F
    inv=1/z[y,x]
    A=np.column_stack((u,v,np.ones_like(u)))
    keep=np.ones(len(x),bool)
    for _ in range(3):
        coeff,_,rank,_=np.linalg.lstsq(A[keep],inv[keep],rcond=None)
        if rank!=3:return
        error=np.abs(A@coeff-inv)
        keep=error<np.percentile(error,60)+.003
    a,b,c=coeff
    length=np.linalg.norm(coeff)
    # Rule out a distant surface or a vertical panel. The check is relative
    # to the camera frame, not a presumed table height in the world.
    if not (.9<length<3.1 and .45<b/length<.84 and abs(a/length)<.12 and .9<c<2.2):return
    good=error<.006
    if good.mean()<.8 or good.sum()<2100 or np.ptp(y[good])<160:return
    # Require nonuniform wood texture. A solid-colour plane is ambiguous.
    if np.median(contrast[y[good],x[good]])<2:return
    return coeff,length,contrast


def _clearance(point,plane,straw,z):
    # Recover the connected textured area containing the reported basket
    # sample. Exclude flat table pixels that show through the gaps.
    (a,b,c),length,contrast=plane
    u,v,_=point
    edges=straw&(z<.79)&(nd.minimum_filter(z,3)>.0)&(nd.maximum_filter(z,3)-z>.04)
    dense=nd.uniform_filter(edges.astype('f'),25)>.075
    if not dense[v,u]:return
    lab,_=nd.label(dense,np.ones((3,3)))
    woven=(lab==lab[v,u])&straw&(z<.79)&(contrast>20)
    y,x=np.where(woven)
    if len(x)<8500 or np.ptp(y)<120 or np.ptp(x)<100:return
    heights=(1-z[y,x]*(a*(x-_CX)/_F+b*(y-_CY)/_F+c))/length
    visible=heights[(heights>.003)&(heights<.45)]
    if len(visible)<.66*len(x):return
    bottom,top=np.percentile(visible,[2,92])
    # Reject a very narrow visible band of the rim, or sparse outlier pixels.
    if not .075<top-bottom<.26 or bottom>.29:return
    low=(heights>bottom-.004)&(heights<bottom+.010)
    if low.sum()<450 or np.ptp(x[low])<38:return
    return round(float(bottom),4)


def _face_normal(y,x,z):
    # Inverse Z is affine on a planar surface. Its coefficients in the
    # normalized image frame are proportional to the 3-D plane normal.
    y,x=y.ravel(),x.ravel()
    d=z[y,x]
    if not np.all(d>0):return
    points=np.column_stack(((x-_CX)/_F,(y-_CY)/_F,np.ones_like(d)))
    n,_,rank,_=np.linalg.lstsq(points,1/d,rcond=None)
    if rank!=3 or np.percentile(abs(points@n-1/d),99)>.009:return
    return n/np.linalg.norm(n)


def _open_leaf(r,g,b,z,gold,pale):
    # After turning, look for the dark inner panel meeting the gold sill.
    # Its bottom trim must have a co-located depth break. The panel, the
    # lower cabinet front and the exposed shelf must be mutually orthogonal.
    # This supports *trying* the local push fixture, not inferring contact.
    grey=(r>76)&(r<126)&(np.maximum.reduce((r,g,b))-np.minimum.reduce((r,g,b))<9)
    lab,count=nd.label(grey&(z>.3)&(z<.95))
    if not 0<count<1500:return
    ids=np.flatnonzero(np.bincount(lab.ravel())[1:]>18500)+1
    if len(ids)!=1:return
    panel=lab==ids[0]
    y,x=np.where(panel)
    w,h=int(np.ptp(x))+1,int(np.ptp(y))+1
    if not (140<=w<=230 and 170<=h<=260 and .65<len(x)/(w*h)<.8):return
    cols=np.arange(x.min(),x.max()+1)
    edge=479-panel[::-1,cols].argmax(axis=0)
    if edge.max()+16>=480 or not .48<(edge[-1]-edge[0])/w<.82:return
    if np.corrcoef(cols,edge)[0,1]<.998 or np.max(np.abs(np.diff(edge)))>2:return
    if gold[edge+5,cols].mean()<.94:return
    # Reject significant holes, e.g. the operator's view is obstructed.
    starts=panel[:,cols].argmax(axis=0)
    if np.sum(edge-starts+1)-len(x)>.01*len(x):return
    front=z[edge,cols]
    behind=z[edge+15,cols]
    if np.mean((behind-front>.09)&(behind<2.5))<.73:return
    u,v=int(cols[0]),int(edge[0])
    left,right=u-round(1.50*w),u-round(.80*w)
    if left<0 or v-round(.38*h)<0 or v+round(1.4*h)>480:return
    shelf=np.mgrid[v-round(.38*h):v+round(.06*h),left:right]
    cabinet=np.mgrid[v+round(.95*h):v+round(1.4*h),left:right]
    if min(pale[tuple(shelf)].mean(),pale[tuple(cabinet)].mean())<.98:return
    # The gold cabinet lintel slopes in the opposite direction to the leaf.
    band=gold[v:v+round(.85*h),left:right]
    if np.mean(band.any(axis=0))<.95:return
    if np.corrcoef(np.arange(band.shape[1]),band.argmax(axis=0))[0,1]>-.93:return
    normals=(_face_normal(y,x,z),_face_normal(*shelf,z),_face_normal(*cabinet,z))
    if any(n is None for n in normals):return
    n=np.array(normals)
    if not (n[0,0]>.6 and n[1,1]>.55 and n[2,0]<-.4):return
    if np.max(abs(n@n.T-np.eye(3)))>.08:return
    return dict(door='open',can_close=True,door_z_m=round(float(np.median(z[y,x])),4),
                recess_z_m=round(float(np.median(z[tuple(shelf)])),4))


def _opening(r,g,b,z):
    # A lower gold handle and the horizontal sill identify the cabinet. The
    # exposed white recess above it has a long slanted edge, with a measured
    # step into its interior. A missing upper handle alone is never sufficient.
    gold=(r>b*1.20)&(g>b*1.12)&(r<1.22*g)&(b>45)&(z>.28)&(z<1.1)
    if gold.sum()<2000:return
    pale=(r>130)&(np.maximum.reduce((r,g,b))-np.minimum.reduce((r,g,b))<27)&(z>.28)&(z<1.1)
    leaf=_open_leaf(r,g,b,z,gold,pale)
    if leaf:return leaf
    lab,count=nd.label(gold,np.ones((3,3)))
    if count>2400:return
    handles=[]
    seams=[]
    for i,(ys,xs) in enumerate(nd.find_objects(lab),1):
        h,w=ys.stop-ys.start,xs.stop-xs.start
        if h<25 or w<12:continue
        m=lab[ys,xs]==i
        if w>1.45*h and w>63 and m.sum()>1300 and m.mean()>.36:
            seams.append((xs.start,ys.start,ys.stop))
        if not (58<h<170 and 2.2<h/w<4.4 and .11<m.mean()<.4):continue
        if pale[ys,xs].mean()<.6:continue
        yy,xx=np.where(m)
        depth=z[ys,xs][m]
        if not .04<np.ptp(depth)<.2:continue
        if np.corrcoef(xx,yy)[0,1]<-.8 and np.corrcoef(yy,depth)[0,1]>.7:
            handles.append((xs.stop,ys.start,h))
    if len(handles)!=1:return
    end,top,h=handles[0]
    seams=[(x,y) for x,y,bottom in seams if abs(end-x)<22 and y<=top<=bottom]
    if len(seams)!=1:return
    x0,y0=seams[0]
    roi=(slice(max(0,y0-2*h),y0-h//3),slice(x0,min(640,x0+2*h)))
    d,m=z[roi],pale[roi]
    if d.size<4000 or m.mean()<.85:return
    delta=np.diff(d,axis=1)
    yy,xx=np.where((delta>.055)&(delta<.42)&m[:,1:]&m[:,:-1])
    if len(xx)<55 or np.ptp(yy)<.75*h or np.ptp(xx)<24:return
    rise=delta[yy,xx]
    if np.corrcoef(yy,xx)[0,1]>-.97 or np.corrcoef(yy,rise)[0,1]>-.92:return
    if np.ptp(rise)<.1:return
    return {'door':'open','recess_z_m':round(float(np.median(d[yy,xx+1])),4),
            'recess_step_m':round(float(np.median(rise)),4),'can_close':False}


def cues(rgb,z,seen):
    """On-device evidence only. No implied success and no state from other frames.

    table_z_m is the fitted surface at the optical axis. basket_gap_m is
    clearance of a low quantile of the visible weave from that same plane.
    door_z_m denotes a measured panel depth, while recess_z_m refers only to
    the exposed interior. The latter alone is never a close target.
    """
    if (not isinstance(seen,dict) or not isinstance(rgb,np.ndarray)
            or rgb.shape!=(480,640,3) or rgb.dtype!=np.uint8
            or not isinstance(z,np.ndarray) or z.shape!=rgb.shape[:2] or z.dtype.kind!='f'):
        return {}
    valid=np.isfinite(z)&(z>=.25)&(z<=4.)
    if valid.sum()<3000:return {}
    z=np.where(valid,z,0.).astype(np.float32,copy=False)
    r,g,b=np.moveaxis(rgb.astype('f'),-1,0)
    straw=(r>68)&(r>1.09*g)&(g>1.16*b)&(b>20)&(r<1.61*g)&valid
    out={}
    door=_point(seen,'fridge_door',z)
    if door:
        u,v,d=door
        patch=rgb[max(0,v-5):v+6,max(0,u-5):u+6]
        if patch.shape==(11,11,3) and np.mean((patch.min(2)>112)&(np.ptp(patch,axis=2)<32))>.85:
            out.update(door='closed',door_z_m=d,can_close=False)
    elif 'fridge_door' not in seen:
        out.update(_opening(r,g,b,z) or {})
    basket=_point(seen,'basket',z)
    if basket and not straw[basket[1],basket[0]]:basket=None
    if basket:out['basket_z_m']=basket[2]
    if straw.sum()>55000:
        plane=_wood_plane(g,straw,z)
        if plane is not None:
            out.update(table_visible=True,table_z_m=round(float(1/plane[0][2]),4))
            if basket:
                gap=_clearance(basket,plane,straw,z)
                if gap is not None:out['basket_gap_m']=gap
    return out
