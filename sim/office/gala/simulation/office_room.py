"""Fixed office obstacles and visual detail. Origin at the left end of the filing cabinets."""
import numpy as np
from gala.simulation.office import add, box, geom, quat, rod, WHITE, STEEL, INK, IVORY
from gala.simulation.office_materials import file_doors

CARTON=(.72,.52,.3)
SILVER=(.65,.66,.65)
DARK=(.14,.15,.17)
FRAME=(.24,.24,.24)
BLUE=(.12,.23,.45)


def detail(b,p,size,color,**kw):
    return box(b,p,size,color,collide=False,**kw)


def furnishings(s):
    cfg=s.cfg['office']
    w,h=cfg['locker_width'],cfg['locker_height']
    rng=np.random.default_rng(5981)
    case=s.body('filing_cabinets',[0,0,0])
    for i in range(7):
        x=(i+.5)*w
        box(case,[x,.211,h/2],[w-.003,.422,h],(.66,.665,.642))
        s.sheet(case,'doors_'+str(i),[i*w+.003,-.001,0],[w-.006,0,0],[0,0,h],'locker_'+str([0,1,1,2,2,0,0][i]))
        for sign in (-1,1):
            for z in (.58,1.43):
                box(case,[x+.047*sign,-.015,z],[.019,.029,.109],FRAME)
        for k in range(4):
            xx=x+(k-1.5)*w/4
            dz=rng.uniform(.36,.465)
            box(case,[xx,.19,h+dz/2],[w/4-.01,.351,dz],INK if rng.random()>.25 else DARK)
            detail(case,[xx,.012,h+dz/2],[.164,.009,dz-.062],(.105,.104,.13))
            detail(case,[xx,-.002,h+.114],[.081,.006,.036],IVORY)
            geom(case,'cylinder',[xx,.004,h+dz*.78],[.036,.004],FRAME,quat=quat("x",90),collide=False)
    # The travelling case, its castors and the small carton are three distinct
    # silhouettes in the frontal reference. Keep the small carton collidable.
    flight=s.body('flight_case',(*cfg['case_front_xy'],0))
    box(flight,[0,.311,.70],[.895,.622,1.258],(.13,.135,.155),name="equipment_case")
    for a in (-1,1):
        for y in (0,.622):
            detail(flight,[a*.442,y,.70],[.029,.028,1.26],'brushed_steel')
            for z in (.078,1.312):
                detail(flight,[a*.431,y,z],[.058,.052,.066],IVORY)
            geom(flight,'sphere',[a*.40,y+.025 if y==0 else y-.025,.04],.04,DARK)
        for z in (.08,1.322):
            detail(flight,[0,.311,z],[.902,.645,.023],SILVER)
            detail(flight,[a*.45,.31,z],[.014,.63,.023],WHITE)
        detail(flight,[a*.45,.31,.65],[.014,.125,.105],STEEL)
        detail(flight,[a*.46,.31,.645],[.012,.100,.063],DARK)
        detail(flight,[a*.056,-.005,.714],[.033,.012,.14],BLUE,quat=quat('y',14))
        detail(flight,[0,-.006,.714+a*.072],[.145,.012,.021],BLUE)
    detail(flight,[.16,-.004,1.22],[.093,.012,.079],IVORY)
    box(flight,[-.23,.354,1.386],[.32,.231,.105],CARTON)
    parcel=s.body('parcel',(*cfg['parcel_xy'],0))
    box(parcel,[0,0,.226],[.228,.188,.452],CARTON,name='aisle_carton')
    detail(parcel,[0,0,.451],[.038,.189,.005],(.84,.67,.43))
    detail(parcel,[.04,-.095,.351],[.073,.004,.062],(.3,.21,.12))
    stack=s.body('storage_stack',[0,0,0])
    box(stack,[.34,-1.11,.075],[.704,1.64,.15],(.80,.677,.498))
    for j,y in enumerate([-.545,-1.09,-1.635,-2.20]):
        base=.15 if j<3 else 0
        for k in range(2):
            dz=.639 if k==0 else (.485+.037*j)
            x=(.157 if j==3 else .35) if k==0 else .235
            col=[WHITE,IVORY,STEEL,FRAME][j] if not k else [INK,CARTON,DARK,INK][j]
            box(stack,[x,y,base+dz/2],[.61 if not k else .54,.53,dz],col)
            detail(stack,[x+.308 if not k else x+.273,y,base+dz*.62],[.008,.19,.053],WHITE)
            detail(stack,[x,y-.268,base+dz*.6],[.208,.008,.033],SILVER)
            base+=dz
        box(stack,[.285,y,base+.035],[.53,.46,.07],DARK if j%2 else CARTON,quat=quat('x',j*3))
    box(stack,[.26,-2.776,.331],[.349,.451,.662],CARTON)
    for z in (.34,.65):
        detail(stack,[.26,-3.004,z],[.35,.008,.021],(.55,.37,.17))
    box(stack,[.691,-2.32,.387],[.447,.572,.774],INK)
    for x in (.488,.893):
        detail(stack,[x,-2.613,.383],[.016,.016,.721],DARK)
    detail(stack,[.69,-2.611,.674],[.105,.013,.054],WHITE)


def equipment(s):
    cfg=s.cfg['office']
    mobile=s.body("parked_mobile_robot",(*cfg['mobile_xy'],0))
    box(mobile,[0,0,.113],[.558,.658,.226],INK)
    box(mobile,[0,0,.214],[.502,.61,.114],'brushed_steel')
    for side in (-1,1):
        for y in (-.2,.2):
            geom(mobile,'cylinder',[.251*side,y,.087],[.087,.033],DARK,quat=quat("y",90))
    # Folded lift and two arms of the wheeled unit at the left of the table.
    rod(mobile,[-.135,0,.275],[.165,0,.546],.078,STEEL)
    rod(mobile,[.165,0,.546],[-.17,0,.73],.083,'brushed_steel')
    for x,z in ((-.135,.275),(.165,.546),(-.17,.73)):
        geom(mobile,'cylinder',[x,0,z],[.081,.105],INK,quat=quat("x",90))
        geom(mobile,'cylinder',[x,-.11,z],[.057,.009],SILVER,quat=quat('x',90),collide=False)
    geom(mobile,'ellipsoid',[-.16,0,.913],[.116,.168,.231],(.51,.51,.50))
    geom(mobile,'ellipsoid',[-.136,0,1.105],[.114,.178,.064],INK)
    rod(mobile,[-.136,0,1.11],[-.073,0,1.208],.053,INK)
    geom(mobile,'ellipsoid',[-.064,0,1.21],[.104,.139,.07],INK,quat=quat('y',13))
    rod(mobile,[-.114,-.139,1.236],[.007,-.139,1.205],.018,WHITE)
    for sign in (-1,1):
        y=sign*.197
        pts=[[-.166,y,1.039],[-.206,y,.786],[-.164,y,.513],[-.14,y,.398]]
        for a,b in zip(pts,pts[1:]):
            rod(mobile,a,b,.046,'brushed_steel')
            geom(mobile,'sphere',a,.06,INK)
        for dx in (-.038,.038):
            box(mobile,[-.145+dx,y,.355],[.018,.064,.11],INK)
    hoist=s.body('hoist',(*cfg['hoist_xy'],0))
    for side in (-1,1):
        box(hoist,[side*.601,0,.116],[.053,1.241,.051],INK)
        box(hoist,[0,side*.60,.116],[1.2,.053,.051],INK)
        for y in (-.571,.571):
            geom(hoist,'sphere',[side*.578,y,.054],.054,STEEL)
    box(hoist,[0,0,.131],[.671,.787,.039],DARK)
    box(hoist,[.395,0,1.046],[.092,.084,1.839],INK)
    rod(hoist,[.395,0,1.785],[0,0,2.228],.038,INK)
    rod(hoist,[0,0,2.228],[0,0,1.538],.009,DARK)
    geom(hoist,'cylinder',[.43,-.082,1.793],[.098,.092],(.89,.56,.12),quat=quat('x',90))
    box(hoist,[.488,-.094,1.586],[.035,.039,.27],(.69,.42,.13))
    # A static outline on the stand, independent of the optional active G1 model.
    dummy=s.body('suspended_unit',(*cfg['hoist_xy'],.205))
    geom(dummy,'ellipsoid',[0,0,1.255],[.096,.105,.111],INK)
    geom(dummy,'ellipsoid',[0,-.011,1.079],[.144,.099,.154],SILVER)
    geom(dummy,'ellipsoid',[0,0,.90],[.124,.083,.122],INK)
    box(dummy,[0,0,.79],[.22,.161,.112],STEEL)
    for sign in (-1,1):
        points=[[.163*sign,0,1.115],[.213*sign,0,.879],[.222*sign,-.058,.656],
                [.095*sign,0,.749],[.112*sign,-.031,.42],[.125*sign,0,.071]]
        for i,p in enumerate(points):
            geom(dummy,'sphere',p,.059 if i<3 else .074,INK)
            if i in (0,1,3,4):
                a,b=np.array(p),np.array(points[i+1])
                rod(dummy,a*.70+b*.30,a*.30+b*.70,.047 if i<2 else .058,SILVER)
        box(dummy,[sign*.125,-.035,.042],[.097,.192,.054],INK)
        box(dummy,[sign*.216,-.053,.592],[.063,.094,.121],DARK)


def seat(s,name,x,y,angle,swivel=False):
    seat=s.body(name,[x,y,0])
    seat.set('quat',' '.join(map(str,quat('z',angle))))
    box(seat,[0,0,.47],[.505,.49,.094],INK)
    box(seat,[0,.229,.721],[.504,.063,.56],DARK,quat=quat('x',-10))
    for a in (-1,1):
        rod(seat,[a*.262,-.2,.64],[a*.262,.206,.64],.021,INK)
        rod(seat,[a*.254,-.20,.45],[a*.262,-.20,.64],.013,FRAME)
        if not swivel:
            rod(seat,[a*.232,-.204,.02],[a*.232,.261,.02],.018,STEEL)
            rod(seat,[a*.232,-.204,.02],[a*.232,-.187,.451],.018,STEEL)
    if swivel:
        rod(seat,[0,0,.151],[0,0,.458],.04,FRAME)
        for angle in np.arange(5)*np.pi*.4:
            point=[np.cos(angle)*.334,np.sin(angle)*.334,.076]
            rod(seat,[0,0,.149],point,.023,'brushed_steel')
            geom(seat,'sphere',[*point[:2],.044],.044,INK)


def workspaces(s):
    cfg=s.cfg['office']
    seat(s,"swivel",*cfg["chair_xy"],-41,True)
    for i in range(3):
        seat(s,'visitor_'+str(i),6.58+i*.682,-3.619,-8)
    for i,centre in enumerate(cfg['bench_centres_xy']):
        w,l=cfg['bench_size']
        b=s.body(f'desks_{i}',(*centre,0))
        box(b,[0,0,.723],[w,l,.051],IVORY)
        for a in (-1,1):
            for y in (-l/2+.068,0,l/2-.068):
                box(b,[a*(w/2-.049),y,.35],[.065,.068,.70],WHITE)
            for j in range(3):
                y=(j-1)*l/3+.054*a
                box(b,[a*.133,y,.857],[.041,.034,.232],DARK)
                box(b,[a*.133,y,1.044],[.052,.55,.317],DARK)
                detail(b,[a*.162,y,1.044],[.012,.528,.297],(.18,.24,.29))
                detail(b,[a*.478,y,.761],[.17,.418,.022],DARK)
                geom(b,'cylinder',[a*.504,y+.342,.814],[.038,.067],IVORY if j==1 else BLUE)
                seat(s,f'desk_seat_{i}_{a}_{j}',centre[0]+a*(w/2+.315),centre[1]+y,-a*90+7*j)
    b=s.body('side_office',[7.59,-1.379,0])
    box(b,[0,0,.706],[1.375,.86,.071],FRAME)
    box(b,[.5,0,.361],[.366,.81,.722],DARK)
    box(b,[-.42,0,.336],[.051,.81,.672],FRAME)
    box(b,[.082,0,1.02],[.068,.519,.404],DARK)
    seat(s,'side_seat',8.58,-1.38,-90)
    # White side desk and far glazing beyond the tea counter.
    side=s.body("window_desk",[-2.61,-7.29,0])
    box(side,[0,0,.735],[1.36,1.29,.042],IVORY)
    for dx in (-.604,.604):
        for dy in (-.558,.558):
            box(side,[dx,dy,.353],[.049,.049,.707],WHITE)
    box(side,[0,.216,.851],[.03,.04,.21],DARK)
    box(side,[0,.216,1.054],[.05,.469,.292],INK)
    box(side,[-.857,.015,1.379],[.04,1.107,2.443],(.63,.69,.72))
    for yy in (-.55,.58):
        box(side,[-.841,yy,1.379],[.052,.047,2.51],FRAME)
    geom(side,"cylinder",[-.114,1.162,.162],[.148,.162],(.87,.38,.099))
    sofa=s.body('sofa',[8.697,-6.322,0])
    box(sofa,[0,0,.265],[.781,2.14,.529],DARK)
    box(sofa,[.291,0,.612],[.198,2.14,.618],DARK)


def structure(s):
    cfg=s.cfg['office']
    wall=s.body('architecture',[0,0,0])
    end=cfg["partition_tip_y"]
    # Rear filing wall, partition next to the stacks and perpendicular tea wall.
    for p,sz in [([2.909,.49],[6.788,.094]),([-.208,(end+.45)/2],[.163,.45-end]),
                 ([-3.544,-4.43],[.106,9.84]),([-1.869,.49],[3.365,.094]),
                 ([6.208,-3.047],[.126,.206]),
                 ([-1.89,-1.231],[3.25,.117])]:
        box(wall,[*p,1.586],[*sz,3.172],(.907,.914,.899))
        box(wall,[*p,.034],[sz[0]+.018,sz[1]+.019,.068],DARK)
    # Glazed openings. Use collision panes and visible mullions, leaving the doorway open.
    graph=[([6.208,-.696,1.285],[.128,1.584,2.144]),([7.746,-3.079,1.285],[2.676,.14,2.144])]
    # Frame the glass with piers and spandrels.
    for centre,dims in graph:
        axis=0 if dims[0]<dims[1] else 1
        along=1-axis
        full=2.348 if axis==0 else 3.09
        width=dims[along]
        plinth=dims.copy()
        plinth[along]=full
        plinth[2]=.068
        box(wall,[*centre[:2],.034],plinth,DARK)
        for a in (-1,1):
            p=centre.copy();p[along]+=a*(width+full)/4;p[2]=1.586
            sz=dims.copy();sz[along]=(full-width)/2;sz[2]=3.172
            box(wall,p,sz,WHITE)
            p[along]=centre[along]+a*width/2;p[2]=centre[2]
            sz[axis]+=.012;sz[along]=.043;sz[2]=dims[2]
            box(wall,p,sz,FRAME)
        for a in (-1,1):
            p=centre.copy()
            p[2]+=a*dims[2]/2
            sz=dims.copy();sz[axis]+=.024;sz[2]=.041
            box(wall,p,sz,FRAME)
            z2=3.172 if a>0 else 0
            sz[axis]-=.03;sz[2]=abs(p[2]-z2);p[2]=(p[2]+z2)/2
            box(wall,p,sz,WHITE)
        dims[axis]=.021
        box(wall,centre,dims,(.63,.75,.85,.18))
    for y in [-1.856,-2.959]:
        box(wall,[6.21,y,1.13],[.158,.057,2.262],DARK)
    box(wall,[6.21,-2.40,2.265],[.171,1.15,.072],DARK)
    box(wall,[6.21,-2.40,2.735],[.118,1.15,.87],WHITE)
    # Floor-to-ceiling windows along the desk area.
    for k in range(2):
        start,span=((-3.531,12.782) if k==0 else (-9.325,9.825))
        def at(u,v,z):
            return [u,-9.325+v,z] if k==0 else [9.251-v,u,z]
        def size(u,v,z):
            return [u,v,z] if k==0 else [v,u,z]
        mid=start+span/2
        box(wall,at(mid,0,1.545),size(span,.062,3.09),(.72,.815,.89))
        s.sheet(wall,f'view_{k}',at(start+span,.033,.036),[-span,0,0] if k==0 else [0,-span,0],[0,0,2.98],'outside')
        for x in np.arange(start,start+span,.997):
            detail(wall,at(x,.058,1.53),size(.061,.08,3.064),FRAME)
        for z in (.065,2.469,3.049):
            detail(wall,at(mid,.068,z),size(span,.08,.068),FRAME)


def ceiling(s):
    # Render-only ceiling, hidden in overhead plan mode.
    b=s.body("ceiling_features",[0,0,0])
    detail(b,[2.89,-4.426,3.375],[12.99,10.11,.053],(.098,.111,.144))
    for y in (.21,-9.103):
        detail(b,[2.87,y,3.04],[12.862,.52,.249],WHITE)
    for x in (-3.27,6.041):
        detail(b,[x,-1.39,3.04],[.397,3.644,.249],WHITE)
    for x in np.arange(-3,6,.991):
        geom(b,'cylinder',[x,.042,2.902],[.056,.014],"led",collide=False)
        detail(b,[x,-1.055,3.058],[.171,1.264,.039],"led")
    for y in np.arange(-8.72,.2,1.63):
        detail(b,[2.798,y,3.205],[12.716,.17,.182],DARK)
    for x in (-1.4,2,5.4):
        for sign in (-1,1):
            detail(b,[x+sign*.886,-6.85,2.994],[.071,1.796,.041],'led')
            detail(b,[x,-6.85+sign*.864,2.994],[1.792,.071,.042],'led')
    for g in b.iter("geom"):
        g.set("group","4")


def furnish(s):
    file_doors(s.folder)
    for name in ('locker_0','locker_1','locker_2','outside'):
        add(s.assets,'texture',name=name,type='2d',file=name+'.png')
        add(s.assets,'material',name=name,texture=name,specular=.04,emission=.48 if name=='outside' else .08)
    add(s.assets,'material',name='led',rgba=[.98,.97,.94,1],emission=.93)
    structure(s)
    ceiling(s)
    furnishings(s)
    equipment(s)
    workspaces(s)
