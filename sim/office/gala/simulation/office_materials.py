"""Original procedural material maps for the measured office scene."""
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from pathlib import Path


def font(px):
    path=Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc")
    if path.exists():
        return ImageFont.truetype(str(path),px,index=2)
    return ImageFont.load_default(px)


def grain(folder):
    rng=np.random.default_rng(789)
    y,x=np.mgrid[:1024,:512]
    channel=x+np.sin(y*.003+x*.021)*1.7+0.5*np.sin(y*.02+x*.07)
    a=rng.normal(size=512)
    base=np.interp(channel,np.arange(512),a,period=512)*7+5*np.sin(channel*.24)+3*np.sin(channel*2)+6*np.sin(channel*.037)
    base+=rng.normal(size=x.shape)*3
    base+=3*np.sin(np.sqrt(((x-200)/9)**2+((y-740)/65)**2)*9)
    Image.fromarray(np.clip([201,162,103]+base[:,:,None],0,255).astype('uint8')).save(folder/'oak.png')
    y,x=np.mgrid[:512,:512]
    tile=(x//256+y//256)%2
    index=np.where(tile,x,y)
    value=rng.normal(0,10,size=x.shape)+rng.normal(0,8,size=512)[index]+np.sin(index*.27)*3.5
    value+=np.where(index%56<2,22,0)-np.where((x%256<2)|(y%256<2),25,0)
    Image.fromarray(np.clip([106,108,109]+value[:,:,None],0,255).astype('uint8')).save(folder/'carpet.png')


def graphics(folder):
    """Cylindrical wrap, energy label and simplified festive door decoration."""
    grain(folder)
    label=Image.new("RGB",(1280,640),"#c4071b")
    d=ImageDraw.Draw(label)
    for cx in (322,):
        d.text((cx,263),"可口可乐",font=font(143),anchor="mm",fill="#fffaf5",stroke_width=1)
        d.text((cx+243,168),"®",font=font(25),anchor="mm",fill="white")
        points=[(x,399+21*np.sin(x*.013-.8)) for x in range(35,610)]
        d.line(points,width=14,fill="#fff9ec")
        d.text((cx,484),"汽 水    /    330 mL",font=font(32),anchor="mm",fill="white")
    d.text((696,65),"Coke",font=font(48),fill="white")
    rng=np.random.default_rng(66)
    for i in range(14):
        y=155+i*18
        for x in range(703,1170,11):
            if rng.random()<.91:
                d.rectangle((x,y,x+7,y+rng.integers(3,10)),fill="#eeafb2")
    d.rectangle((985,432,1190,577),fill="white")
    for x in range(993,1180,4):
        d.line((x,444,x,561),fill="#302d30",width=int(rng.integers(1,4)))
    d.text((735,470),"330 mL",font=font(43),fill="white")
    label.save(folder/'cola.png')
    for upper in (True,False):
        h=1632 if upper else 1050
        panel=Image.new("RGB",(920,h),"#efede6")
        d=ImageDraw.Draw(panel)
        for j in range(11):
            cx=84+j*79
            cy=(965 if upper else 340)+76*np.sin(j*1.89)+85*np.cos(j*.92)
            rad=28+41*(1+np.cos(j*.75))*.5
            for i in range(7):
                rr=rad*(1-i*.127)
                p=[(cx+rr*(1+.06*np.cos(t*16))*np.cos(t),cy+rr*(1+.06*np.cos(t*16))*np.sin(t)) for t in np.linspace(0,np.pi*2,180)]
                d.line(p,fill="#c4dce1" if j%3 else "#d4e3e3",width=2)
        if upper:
            d.text((500,336),"美的   Midea",font=font(23),fill="#525555",anchor="mm")
            # Stylised red and gold paper ornament on the enamel face.
            ink="#452814";gold="#f5bc35";red="#b12114"
            def oval(x,y,w,h,c,o=ink,stroke=5):
                d.ellipse((x-w,y-h,x+w,y+h),fill=c,outline=o,width=stroke)
            for r,c in [(204,ink),(197,gold),(186,"#811810"),(173,red)]:
                d.regular_polygon((492,719,r),10,rotation=18,fill=c)
            for sign in [-1,1]:
                for i in range(36):
                    t=i/35
                    x=492+sign*(116+40*np.cos(t*7.1))
                    y=537+214*t
                    oval(x,y,28,24,gold,"#87380c",3)
                x=492+sign*137
                for dx in [-12,13,30]:
                    d.polygon([(x+dx,534),(x+dx+sign*16,476),(x+dx+sign*24,539)],fill=gold,outline=ink)
                oval(x,551,45,39,gold)
                oval(x-sign*12,546,12,13,"white")
                oval(x-sign*14,546,5,7,ink)
                oval(x-sign*24,576,32,14,red)
            oval(492,578,65,81,"#d2301f")
            oval(492,463,84,97,"#211915")
            oval(492,477,70,75,"#ffebbd")
            for s in (-1,1):
                oval(492+s*21,454,15,27,"white")
                oval(492+s*19,459,7,15,"#1d1714")
                oval(492+s*48,482,9,9,"#ec5a3d","#ec5a3d")
            oval(492,504,21,22,"#b9201a")
            oval(492,617,42,48,gold)
            d.text((492,609),"福",font=font(51),anchor="mm",fill="#af110f")
            d.rounded_rectangle((312,708,676,824),radius=42,fill=red,outline=ink,width=9)
            d.text((494,759),"大家旺",anchor="mm",font=font(87),fill=gold,stroke_fill="#7b3000",stroke_width=3)
            d.rectangle((735,8,900,337),fill="#07619c")
            d.text((816,29),"中国能效标识",font=font(20),anchor="mm",fill="white")
            d.rectangle((744,84,892,308),fill="#f4ede0")
            for i in range(4):
                d.rectangle((749,96+19*i,785+i*15,110+19*i),fill="#2578ac")
                d.text((767,102+19*i),str(i+1),anchor="mm",font=font(10),fill="white")
            d.text((870,106),"1",font=font(34),anchor="mm",fill="#176aa6")
            for y in range(187,292,24):
                d.line((744,y,892,y),width=2,fill="#47718b")
                d.line((756,y+12,823,y+12),width=3,fill="#625f50")
        panel.save(folder/("upper.png" if upper else "lower.png"))


def file_doors(folder):
    """The seven steel cupboards share three types of glazed doors."""
    rng = np.random.default_rng(459)
    for i in range(3):
        im=Image.new("RGB",(540,1120),["#aaa9a3","#a9abad","#bab9aa"][i])
        d=ImageDraw.Draw(im)
        for sx in (7,272):
            for y0,y1 in [(10,492),(494,594),(600,1110)]:
                d.rectangle((sx,y0,sx+259,y1),outline="#696863",width=2)
                d.line((sx+1,y0+1,sx+257,y0+1),fill="#c9c7c3",width=2)
            d.rectangle((sx+40,64,sx+215,452),fill="#393832",outline="#88867d",width=6)
            for y in (253,443):
                x=sx+51
                for k in range(6):
                    if i==1:
                        for m in range(23):
                            shade=int(rng.integers(157,205))
                            d.rectangle((x+rng.integers(-6,5),y-m*7,x+rng.integers(139,153),y-m*7+6), fill=(shade,shade,shade+1))
                    else:
                        h=rng.integers(117,171)
                        base="#354771" if i==2 else ["#5e2730","#a19770","#b6b9b6","#877f53","#667588","#4e545c"][k]
                        d.rectangle((x,y-h,x+21,y),fill=base)
                        d.rectangle((x+2,y-h+13,x+19,y-40),fill="#c4c6c4")
                        d.rectangle((x+9,y-h+27,x+12,y-58),fill="#848684")
                        d.ellipse((x+6,y-22,x+14,y-13),fill="#333942")
                        x+=26
                d.line((sx+45,y+1,sx+210,y+1),fill="#7f8078",width=5)
            d.rounded_rectangle((sx+96,537,sx+168,558),radius=4,fill="#858481")
            d.rectangle((sx+99,537,sx+165,547),fill="#e6e6e5")
        im.save(folder/f"locker_{i}.png")
    im=Image.new("RGB",(2048,512),"#e0edfa")
    d=ImageDraw.Draw(im)
    for i in range(20):
        x=i*107-13
        y=int(rng.integers(28,230))
        d.rectangle((x,y,x+102,512),fill="#bcc9d0")
        for j in range(5):
            for t in range(y+8,500,19):
                d.rectangle((x+4+j*20,t,x+16+j*20,t+13),fill=rng.choice(["#899eae","#a4b3bf","#d3d9d9"]))
    im.save(folder/"outside.png")
