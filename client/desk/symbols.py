"""Scalable line icons shared by the workstation and preferences."""
from PyQt5.QtCore import Qt,QRectF,QPointF
from PyQt5.QtGui import QPainter,QPixmap,QIcon,QPen,QColor,QPainterPath

def glyph(name,color='#476174',size=20):
    img=QPixmap(size*3,size*3)
    img.fill(Qt.transparent)
    p=QPainter(img);p.setRenderHint(QPainter.Antialiasing)
    p.scale(size/8,size/8)
    weight=1.55 if name in ('lift','place','wave','navigate','open','close_door','carry_box','raise_right_arm','active') else 1.8
    p.setPen(QPen(QColor(color),weight,Qt.SolidLine,Qt.RoundCap,Qt.RoundJoin))
    def line(*xy):
        path=QPainterPath(QPointF(*xy[:2]))
        for i in range(2,len(xy),2):path.lineTo(*xy[i:i+2])
        p.drawPath(path)
    def circle(x,y,r):p.drawEllipse(QPointF(x,y),r,r)
    if name=='joint':
        line(3,21,13,21);circle(8,17,3);circle(15,6,3)
        line(9.5,14.4,13.5,8.6);line(18,6,21,6,21,11)
        line(18.5,13,21,11,23,13)
    elif name=='close':
        line(6,6,18,18);line(6,18,18,6)
    elif name=='lift':
        line(2,9,22,9);line(3.5,9,6,20,18,20,20.5,9)
        line(6,9,10,3);line(18,9,14,3);line(10,13,10,16);line(14,13,14,16)
    elif name=='place':
        line(12,2,12,10);line(8.5,6.5,12,10,15.5,6.5)
        line(3,12.5,21,12.5);line(4.5,12.5,6.5,18.5,17.5,18.5,19.5,12.5)
        line(2,22,22,22)
    elif name=='wave':
        # Tilted open hand and two motion arcs.
        p.save()
        p.translate(12,12);p.rotate(-24);p.translate(-12,-12)
        hand=QPainterPath(QPointF(7,13))
        hand.lineTo(7,6.5)
        hand.cubicTo(7,4.3,10,4.3,10,6.5);hand.lineTo(10,10)
        hand.lineTo(10,4.4);hand.cubicTo(10,2.2,13,2.2,13,4.4);hand.lineTo(13,10)
        hand.lineTo(13,5.2);hand.cubicTo(13,3,16,3,16,5.2);hand.lineTo(16,11)
        hand.lineTo(16,8);hand.cubicTo(16,5.9,19,5.9,19,8);hand.lineTo(19,14)
        hand.cubicTo(19,22.3,11.5,24,7.3,18.9);hand.lineTo(3.4,13.1)
        hand.cubicTo(2.2,11.3,4.2,9.9,5.6,11.4);hand.closeSubpath()
        p.drawPath(hand)
        p.restore()
        p.drawArc(QRectF(5,1.4,16,15),12*16,48*16)
        p.drawArc(QRectF(1.3,5,16,15),187*16,54*16)
    elif name=='active':
        circle(12,12,9);line(12,6.5,12,12,15.5,14.5)
    elif name=='navigate':
        circle(6,18,2.5);circle(18,6,2.5)
        a=QPainterPath(QPointF(8.5,18));a.lineTo(16,18);a.cubicTo(20,18,20,12,16,12)
        a.lineTo(8,12);a.cubicTo(4,12,4,6,8,6);a.lineTo(15.5,6);p.drawPath(a)
    elif name=='open':
        p.drawRoundedRect(QRectF(5,2,14,20),2,2)
        line(5,10,19,10);line(8,5.5,8,7.2);line(8,13.2,8,16.5)
    elif name=='close_door':
        p.drawRoundedRect(QRectF(9,2,12,20),2,2)
        line(9,10,21,10);line(12,5.5,12,7);line(12,13,12,16)
        line(1,12,6.5,12);line(3.5,9,6.5,12,3.5,15)
    elif name in ('carry_box','box'):
        line(12,2,21,7,21,17,12,22,3,17,3,7,12,2)
        line(3,7,12,12,21,7);line(12,12,12,22);line(7.5,4.5,16.5,9.5,16.5,13)
    elif name=='raise_right_arm':
        line(3,21,16,21);line(6,21,6,17,13,17,13,21);circle(9,6,3)
        line(6,16,6,7);line(12,7,11,16);line(12,5,18,9,17,12,11,10)
        line(17.5,11,21,12);line(22,10,21,12,20,14)
    elif name=='up':line(6,15,12,9,18,15)
    elif name=='settings':
        circle(12,12,3.2);circle(12,12,7.6)
        p.translate(12,12)
        for i in range(8):
            line(0,-8,0,-10);p.rotate(45)
    elif name=='skills':
        for x,y in [(3,3),(3,14),(14,14)]:p.drawRoundedRect(QRectF(x,y,7,7),2,2)
        line(14,6.5,21,6.5);line(17.5,3,17.5,10)
    elif name=='ledger':
        p.drawRoundedRect(QRectF(3,4,18,16),3,3)
        line(14,4,14,20);line(6,9,11,9);line(6,13,10,13)
    elif name=='sliders':
        for a,b in [(6,8),(12,16),(18,10)]:
            line(3,a,b-2,a);line(b+2,a,21,a);circle(b,a,2)
    elif name=='link':
        p.translate(12,12);p.rotate(-45)
        p.drawRoundedRect(QRectF(-11,-4,-0+10,8),4,4)
        p.drawRoundedRect(QRectF(1,-4,10,8),4,4)
        line(-5,0,5,0)
    elif name=='camera':
        line(7,7,9,4,15,4,17,7,21,7,21,20,3,20,3,7,7,7);circle(12,13,3.6)
    elif name=='scan':
        circle(12,12,9);circle(12,12,1)
        p.drawArc(QRectF(7,7,10,10),105*16,245*16)
        line(12,12,18,5)
    elif name=='chat':
        p.drawRoundedRect(QRectF(2.5,3.5,19,15),5,5)
        line(6,18,5,21,11,18);line(7,9,17,9);line(7,13,13,13)
    elif name=='spark':
        line(10,3,12.5,10,19,12,12.5,14.5,10,21,7.5,14.5,1,12,7.5,10,10,3)
        line(19,2,19,7);line(16.5,4.5,21.5,4.5)
    elif name=='send':
        line(12,20,12,4);line(5,11,12,4,19,11)
    elif name=='back':line(10,5,3,12,10,19);line(3,12,21,12)
    elif name=='check':line(4,12,10,18,20,6)
    elif name=='folder':
        line(2,19,2,5,9,5,12,8,22,8,22,19,2,19)
    elif name=='status':
        p.setPen(Qt.NoPen);p.setBrush(QColor(color));circle(12,12,5)
    elif name=='down':line(6,9,12,15,18,9)
    p.end()
    img.setDevicePixelRatio(3)
    return QIcon(img)
