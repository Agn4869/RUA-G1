"""Local, display-only hypotheses for the red can and woven basket."""
import base64
import cv2
import numpy as np


def candidates(rgb):
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    h,s,v = cv2.split(hsv)
    gray = cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY)
    edges = cv2.Canny(gray,45,110)
    red = ((h<10)|(h>170)) & (s>105) & (v>65)
    straw = (h>=14)&(h<36)&(s>28)&(s<145)&(v>200)
    # Wicker has many edges inside the yellow-brown region, unlike a plain tabletop.
    texture = cv2.boxFilter(edges, -1, (13,13))
    wicker = straw & (texture>25)
    wicker &= cv2.boxFilter(wicker.astype(np.float32),-1,(15,15)) > .12
    # Under veiling glare, the bright woven rim loses its yellow hue.
    # Look for a bounded neutral opening separated by strong image edges.
    r,g,b = cv2.split(rgb.astype(np.int16))
    soft_edges = cv2.Canny(cv2.GaussianBlur(gray,(13,13),3),7,16)
    neutral = (abs(r-b)<18) & (abs(r-g)<12) & (r>115)
    opening = neutral & (cv2.dilate(soft_edges,np.ones((5,5),np.uint8))==0)
    opening = cv2.morphologyEx(opening.astype(np.uint8),cv2.MORPH_OPEN,np.ones((9,9),np.uint8))
    faded = (r>g+20) & (r>b+9) & (r>65)
    for kind,mask,k in [('罐',red,5),('篮',wicker,17)]:
        closed = cv2.morphologyEx(mask.astype(np.uint8), cv2.MORPH_CLOSE,
                                 cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(k,k)))
        boxes = []
        for c in cv2.findContours(closed,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0]:
            x,y,w,height = cv2.boundingRect(c)
            area = w*height
            if area<mask.size*(.0015 if kind=='罐' else .009) or area>mask.size*.55:
                continue
            aspect = w/height
            inside = mask[y:y+height,x:x+w]
            if kind=='罐':
                if not .3<aspect<1.25 or inside.mean()<.32:
                    continue
            elif not .48<aspect<2.8 or inside.mean()<.06:
                continue
            boxes.append(((x,y,w,height), inside))
        if len(boxes)==1:
            yield kind, *boxes[0]
        elif not boxes:
            if kind=='罐':
                binary = cv2.morphologyEx(faded.astype(np.uint8),cv2.MORPH_OPEN,np.ones((5,5),np.uint8))
                binary = cv2.morphologyEx(binary,cv2.MORPH_CLOSE,np.ones((13,13),np.uint8))
            else:
                binary = opening
            for c in cv2.findContours(binary,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0]:
                x,y,w,height = cv2.boundingRect(c)
                if min(x,y) < 2 or x+w>=gray.shape[1]-1 or y+height>=gray.shape[0]-1:
                    continue
                roi = np.s_[y:y+height,x:x+w]
                aspect = w/height
                fraction = w*height/mask.size
                if kind=='罐':
                    if not (.002<fraction<.10 and .35<aspect<1.2):
                        continue
                    pixels = faded[roi]
                    if pixels.mean()<.36 or np.median((r[roi]/(g[roi]+1))[pixels])<1.31:
                        continue
                else:
                    if not (.02<fraction<.26 and 1.05<aspect<2.65):
                        continue
                    pixels = binary[roi].astype(bool)
                    if pixels.mean()<.39 or cv2.contourArea(c)/(w*height)<.48:
                        continue
                boxes.append(((x,y,w,height),pixels))
            if len(boxes)==1:
                yield kind, *boxes[0]


def registered_depth(frame, shape):
    # The split VideoHub and D435 images have no common pixel coordinates.
    if frame.get("registered") is False or frame.get("clock") == "split":
        return None
    if frame.get("rectification") not in ("native","opencv_brown") or "K" not in frame:
        return None
    if not abs(frame.get("depth_stamp", -1) - frame.get("stamp", 1)) <= .04:
        return None
    if list(shape)!=frame.get("shape") or not frame.get("depth_f32le_m"):
        return None
    return np.frombuffer(base64.b64decode(frame["depth_f32le_m"],validate=True),"<f4").reshape(shape)


def inspect_frame(frame):
    buf = np.frombuffer(base64.b64decode(frame["rgb_jpeg"],validate=True),np.uint8)
    rgb = cv2.cvtColor(cv2.imdecode(buf,cv2.IMREAD_COLOR),cv2.COLOR_BGR2RGB)
    depth = registered_depth(frame, rgb.shape[:2])
    scale = max(1., rgb.shape[1]/720)
    small = cv2.resize(rgb,None,fx=1/scale,fy=1/scale,interpolation=cv2.INTER_AREA)
    report = []
    for kind,(x,y,w,h),mask in candidates(small):
        x0,y0,x1,y1 = [round(n*scale) for n in (x,y,x+w,y+h)]
        color = (255,54,84) if kind=='罐' else (0,222,239)
        cv2.rectangle(rgb,(x0,y0),(x1,y1),color,max(2,round(2*scale)))
        msg = ('红罐' if kind=='罐' else '果篮') + f'候选 ({(x0+x1)//2}, {(y0+y1)//2})'
        if depth is not None:
            crop = depth[y0:y1,x0:x1]
            use = cv2.resize(mask.astype(np.uint8),crop.shape[::-1],interpolation=cv2.INTER_NEAREST)>0
            values = crop[use & np.isfinite(crop) & (crop>.12) & (crop<4)]
            if len(values)>max(30,use.sum()*.5) and np.ptp(np.percentile(values,[20,80]))<.18:
                msg += f'  表面深度 {np.median(values):.2f} m'
        report.append(msg)
    if not report:
        report.append('未找到明确的红罐或果篮候选')
    report.append('仅图像定位 · 无可用配准深度' if depth is None else '深度仅供观察 · 非抓取坐标')
    return rgb, '\n'.join(report)
