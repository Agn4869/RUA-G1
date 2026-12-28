from PyQt5.QtCore import Qt,QPointF,QRectF,QSize
from PyQt5.QtGui import QColor,QPainter,QFont,QPen,QImage,QPainterPath,QBrush,QLinearGradient,QPolygonF
from PyQt5.QtWidgets import QWidget,QPushButton
import numpy as np
from vision import valid
from symbols import glyph
import math

ink='#142f3c'
teal='#1268ce'
faint='#587381'
def font(sz,b=False):
    f=QFont('Microsoft YaHei UI')
    f.setPixelSize(sz)
    f.setStyleStrategy(QFont.PreferAntialias|QFont.NoSubpixelAntialias)
    f.setBold(b)
    return f

def rounded(p,r,c,rad=15):
    p.setPen(Qt.NoPen)
    p.setBrush(QColor(c))
    p.drawRoundedRect(r,rad,rad)

def label(p,box,t,size,color=ink,b=False,align=Qt.AlignCenter):
    p.setFont(font(size,b))
    p.setPen(QColor(color))
    p.drawText(box,align,t)

class Panel(QWidget):
    def __init__(self,radar=False):
        super().__init__()
        self.radar=radar
        if radar:self.setToolTip('相机光心为原点，向右为 X，向上为光轴 Z。圆弧量的是 XZ 投影距离，斜距还包含相机竖直方向的分量。此图不代表地面距离或激光雷达。')
        self.laser=radar
        self.cloud=None
        self.cloud_status='未接入激光点云'
        self.real=False
        if radar:
            self.layer=QPushButton('切换相机深度',self)
            self.layer.setStyleSheet('QPushButton {font-size:14px;color:#00685d;background:#ecf6f4;padding:7px 12px;border-radius:10px;} QPushButton:hover {background:#d8efea;}')
            self.layer.setCursor(Qt.PointingHandCursor)
            self.layer.clicked.connect(self.toggleLayer)
            self.layer.setFixedSize(119,34)
            self.toggleLayer(True)
        self.data=None
        self.message='等待画面'
        self.setMinimumSize(340,230)
    def resizeEvent(self,e):
        if self.radar:self.layer.move(self.width()-137,12)
        super().resizeEvent(e)
    def toggleLayer(self,initial=False):
        if not initial:self.laser=not self.laser
        self.layer.setText('相机深度  ⇄' if self.laser else '激光雷达  ⇄')
        self.setToolTip('水平俯视，以激光雷达为原点。圆点只表示回波，空白未知。' if self.laser else '箭头指向相机光轴。圆弧为 XZ 投影距离，左图数值为三维斜距。')
        self.update()
    def setData(self,u,message='等待画面'):
        self.data=u
        self.message=message
        self.update()
    def paintEvent(self,event):
        p=QPainter(self)
        p.setRenderHints(QPainter.Antialiasing|QPainter.SmoothPixmapTransform)
        w,h=self.width(),self.height()
        rounded(p,QRectF(0,0,w,h),'#e0e9ed',17)
        rounded(p,QRectF(1,1,w-2,h-2),'#ffffff',16)
        u=self.data
        r=QRectF(13,58,w-26,h-71)
        rounded(p,r,'#f2f7f8',13)
        glyph('scan' if self.radar else 'camera',teal,22).paint(p,19,18,22,22)
        label(p,QRectF(50,0,w-62,58),'激光雷达' if self.laser else '相机深度' if self.radar else '机器人视野',17,ink,True,Qt.AlignLeft|Qt.AlignVCenter)
        src='相机深度投影' if self.radar else '头部彩色画面'
        if u and u.f:src=('MuJoCo  ·  ' if u.f.demo else 'D435i  ·  ')+src
        if self.radar:
            if self.laser:
                src=('合成点云 · 测试' if getattr(self.cloud,'synthetic',False) else '本机点云 · 只读') if self.real else 'MID360 · 仿真近似' if u and u.f else ''
            if w>365:label(p,QRectF(130,0,w-270,58),src,14 if w>440 else 12,faint,False,Qt.AlignLeft|Qt.AlignVCenter)
        else:label(p,QRectF(0,0,w-22,58),('模拟头部相机  ·  RGB-D' if u and u.f and u.f.demo else src),14,faint,False,Qt.AlignRight|Qt.AlignVCenter)
        if self.laser and self.real:
            if self.cloud is None or not self.cloud.fresh(2.):label(p,r,self.cloud_status,15,faint)
            else:self.topview(p,r,self.cloud.xyz)
            return
        if not u or not u.f:
            label(p,r,self.message,17,faint)
            return
        path=QPainterPath()
        path.addRoundedRect(r,13,13)
        p.setClipPath(path)
        if self.laser:
            if u.f.cloud is None:label(p,r,'未接入激光点云',16,faint)
            else:self.topview(p,r,u.f.cloud)
        elif not u.f.camera_ok:label(p,r,'相机已关闭',16,faint)
        elif self.radar:self.map(p,r,u)
        else:self.photo(p,r,u)

    def photo(self,p,r,u):
        f=u.f
        height,width=f.rgb.shape[:2]
        scale=min(r.width()/width,r.height()/height)
        p.translate(r.center().x()-width/2*scale,r.center().y()-height/2*scale)
        p.scale(scale,scale)
        im=QImage(f.rgb.data,width,height,width*3,QImage.Format_RGB888)
        edge=QPainterPath()
        edge.addRoundedRect(QRectF(0,0,width,height),14/scale,14/scale)
        p.setClipPath(edge,Qt.IntersectClip)
        p.drawImage(0,0,im)
        if hasattr(f,'robot_uv'):
            x,y=f.robot_uv
            p.setBrush(Qt.NoBrush);p.setPen(QPen(QColor('#2182ff'),3))
            p.drawEllipse(QPointF(x,y),19,19)
            p.setPen(QPen(QColor('white'),1))
            p.drawEllipse(QPointF(x,y),21,21)
            rect=QRectF(x+20,y-38,43,25)
            rounded(p,rect,'#166bdf',9)
            label(p,rect,'G1',16,'white',True)
        if u.target:
            a=u.target
            x,y,w,h=a.box
            p.setPen(QPen(QColor('#1379e9'),5))
            for i in (0,1):
                for j in (0,1):
                    m,n=x+w*i,y+h*j
                    p.drawLine(m,n,m+22*(1-2*i),n)
                    p.drawLine(m,n,m,n+22*(1-2*j))
            p.setPen(QPen(Qt.white,3))
            p.setBrush(QColor('#e28031'))
            p.drawEllipse(QPointF(a.u+.5,a.v+.5),8,8)
            tag='斜距' if w==42 else ('箱面斜距' if f.demo else '候选斜距')
            box=QRectF(min(x,428),max(10,y-45),205,39)
            rounded(p,box,'#115fba',10)
            label(p,box,f'{tag}   {a.distance*100:.1f} 厘米' if f.demo else f'{tag}   {a.distance:.2f} 米',20,'white',True)
        elif not valid(f.z).any() and not getattr(f,"view",None):
            rounded(p,QRectF(16,425,146,40),'#963823')
            label(p,QRectF(16,425,146,40),'深度失效',19,'white',True)
    def map(self,p,r,u):
        f=u.f
        fx,fy,cx,cy=f.k
        cx0,cy0=r.center().x(),r.bottom()-48
        unit=.25 if f.demo else 1.
        radius=min((r.height()-70)/4,r.width()*.151)
        if radius<=0:return
        pos=lambda x,z:QPointF(cx0+x*radius,cy0-z*radius)
        # Only fill angular columns with sufficient real returns. Blank is unknown.
        z=f.z[::4,:]
        ok=valid(z)
        left,right=(-.5-cx)/fx,(639.5-cx)/fx
        ang=lambda slope:math.degrees(math.atan(slope))
        for a,b in [(left,right)]:
            path=QPainterPath(pos(0,0))
            path.arcTo(QRectF(cx0-4*radius,cy0-4*radius,8*radius,8*radius),90-ang(a),ang(a)-ang(b))
            path.closeSubpath()
            p.fillPath(path,QColor('#d7e2ec'))
        p.setPen(Qt.NoPen)
        for col in range(0,640,4):
            if ok[:,col:col+4].mean()<.1:continue
            l,m=(col-.5-cx)/fx,(col+3.5-cx)/fx
            wedge=QPolygonF([pos(0,0),pos(4*l/math.hypot(l,1),4/math.hypot(l,1)),pos(4*m/math.hypot(m,1),4/math.hypot(m,1))])
            p.setBrush(QColor('#deedff'))
            p.drawPolygon(wedge)
        p.setBrush(Qt.NoBrush)
        p.setPen(QPen(QColor('#c1d4d8'),1))
        for a in (ang(left),ang(left)/2,0,ang(right)/2,ang(right)):
            t=math.radians(a)
            p.drawLine(pos(0,0),pos(4*math.sin(t),4*math.cos(t)))
        for i in range(1,5):
            p.setPen(QPen(QColor('#b4cbd0'),1.15))
            ri=i*radius
            p.drawArc(QRectF(cx0-ri,cy0-ri,2*ri,2*ri),round((90-ang(right))*16),round((ang(right)-ang(left))*16))
            co=pos(i*left/math.hypot(left,1)-.08,i/math.hypot(left,1))
            label(p,QRectF(co.x()-53,co.y()-10,53,20),(f'{i*25} cm' if f.demo else str(i)+' m'),13,faint,True)
        # Scaled bins on the XZ plane. Never paint free space from missing pixels.
        yy,xx=np.where(ok[::2,::6])
        yy=yy*2
        xx=xx*6
        zs=z[yy,xx]
        zs=zs/unit
        xs=(xx-cx)*zs/fx
        good=xs*xs+zs*zs<=16
        idx=np.unique(np.round(zs[good]*16).astype(int)*1000+np.round(xs[good]*16).astype(int)+250)
        p.setPen(QPen(QColor('#558ec7'),3.1,Qt.SolidLine,Qt.RoundCap))
        if len(idx):p.drawPoints(QPolygonF([pos(x/16,zv/16) for x,zv in zip(idx%1000-250,idx//1000)]))
        if u.target:
            a=u.target
            x,_,z0=a.xyz
            x,z0=x/unit,z0/unit
            if math.hypot(x,z0)<=4:
                point=pos(x,z0)
                p.setPen(QPen(QColor(teal),2.4,Qt.DashLine))
                p.drawLine(pos(0,0),point)
                p.setPen(QPen(Qt.white,3))
                p.setBrush(QColor('#e28031'))
                p.drawEllipse(point,7,7)
            projected=math.hypot(x,z0)*unit
            detail=f'投影  {projected*100:.1f} 厘米' if f.demo else f'投影  {projected:.2f} 米'
            if math.hypot(x,z0)>4:detail+=' · 图外'
            rect=QRectF(r.right()-166,r.top()+9,158,36)
            rounded(p,rect,'#ffffff',11)
            label(p,rect,detail,16,teal,True)
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(ink))
        p.drawPolygon(QPolygonF([pos(0,.18),QPointF(cx0-10,cy0+8),QPointF(cx0,cy0+5),QPointF(cx0+10,cy0+8)]))
        label(p,QRectF(r.left(),r.bottom()-30,r.width(),23),'相机光心  ·  XZ 投影，非地面距离  ·  灰区未知' if ok.any() else '没有有效深度',13,faint)
    def topview(self,p,r,points):
        if not len(points):
            label(p,r,'没有有效回波',16,faint)
            return
        # Distances here are horizontal radii about the lidar, not camera ranges.
        size=min((r.height()-57)/2,(r.width()-112)/2)
        center=QPointF(r.center().x(),r.center().y()-10)
        outer=5. if getattr(self,"office",False) else 4. if self.real else 2.5
        scale=size/outer
        def pos(x,y):return center+QPointF(-y*scale,-x*scale)
        p.setPen(Qt.NoPen);p.setBrush(QColor('#f9fcfc'))
        p.drawEllipse(center,size,size)
        p.setBrush(Qt.NoBrush)
        for i in range(1,6):
            p.setPen(QPen(QColor('#d1deec'),1))
            p.drawEllipse(center,size*i/5,size*i/5)
        p.setPen(QPen(QColor('#d2e1e4'),1,Qt.DashLine))
        for i in range(0,180,45):
            t=math.radians(i)
            a,b=outer*math.cos(t),outer*math.sin(t)
            p.drawLine(pos(a,b),pos(-a,-b))
        x,y,z=points.T
        dist=np.hypot(x,y)
        keep=(dist<=outer)&(dist>.04)&np.isfinite(z)
        # Height bands keep low returns visible without painting solid surfaces.
        for band,col,diam in [(z<-.65,'#a7bdd5',2.3),(z>=-.65,'#2478c6',3.4)]:
            mask=keep&band
            if not mask.any():continue
            cells=np.rint(np.column_stack((-y[mask],-x[mask]))*(scale/5)).astype(int)
            idx=np.unique(cells[:,0]*10000+cells[:,1]+5000)
            p.setPen(QPen(QColor(col),diam,Qt.SolidLine,Qt.RoundCap))
            p.drawPoints(QPolygonF([center+QPointF(int(i//10000)*5,int(i%10000-5000)*5) for i in idx]))
        for i in (2,4,5):
            k=pos(-outer*i/5*.707,-outer*i/5*.707)
            rect=QRectF(k.x()-20,k.y()-9,44,18)
            if size>105 or i==2:
                rounded(p,rect,'#f2f7f8',4)
                label(p,rect,f'{outer*i/5:g} m',12,faint)
        for t,dx,dy in [('前',0,-size-10),('左',-size-16,0),('右',size+16,0),('后',0,size+10)]:
            label(p,QRectF(center.x()+dx-14,center.y()+dy-11,28,22),t,14,ink,True)
        side=np.where(keep&(np.abs(x)<y*.1763)&(np.abs(z)<.30)&(dist>.20))[0]
        interlock=None
        if getattr(self,'office',False) and not self.real:
            from navigation_guard import assess,RADIUS
            interlock=assess(points)
            if interlock.blocked:
                p.setPen(QPen(QColor('#c27628'),1.5,Qt.DashLine))
                p.setBrush(Qt.NoBrush)
                p.drawEllipse(center,scale*RADIUS,scale*RADIUS)
        if interlock and interlock.blocked:
            text='1 米禁行 · 缺测'
            if interlock.distance is not None:
                a=math.radians(interlock.angle)
                point=pos(interlock.distance*math.cos(a),interlock.distance*math.sin(a))
                p.setPen(Qt.NoPen);p.setBrush(QColor('#e78a3c'))
                p.drawEllipse(point,4.,4.)
                text=f'禁行 · {interlock.distance:.2f} 米'
            rect=QRectF(r.left()+6,r.top()+7,126,27)
            rounded(p,rect,'#ffffff',10)
            label(p,rect,text,13,'#995820',True)
        elif len(side):
            j=side[dist[side].argmin()]
            point=pos(x[j],y[j])
            p.setPen(QPen(QColor('#c27628'),1.7,Qt.DashLine))
            p.drawLine(center,point)
            p.setPen(QPen(Qt.white,2));p.setBrush(QColor('#e78a3c'))
            p.drawEllipse(point,5.5,5.5)
            if r.width()>360:
                rect=QRectF(r.left()+10,r.top()+10,145,32)
                rounded(p,rect,'#ffffff',10)
                label(p,rect,f'左侧回波  {dist[j]:.2f} m',14,'#995820',True)
        p.setPen(QPen(Qt.white,2));p.setBrush(QColor(ink))
        p.drawPolygon(QPolygonF([center+QPointF(0,-13),center+QPointF(-9,8),center+QPointF(0,5),center+QPointF(9,8)]))
        label(p,QRectF(r.left(),r.bottom()-21,r.width(),19),f'水平俯视  ·  显示半径 {outer:g} 米  ·  空白未知',13,faint)
