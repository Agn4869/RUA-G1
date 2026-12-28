"""Paired RGB and native depth for the model. Keep metric pixels local."""
import base64
import time
import cv2
import numpy as np

from .spatial import ORIGIN, R

# Map [right, down, forward] optical coordinates to the nominal D435 link.
OPTICAL = R @ np.array([[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.]])
NEAR, FAR = .2, 3.
MAX_POINTS = 12


def _color(z):
    t = np.log(np.clip(np.nan_to_num(z),NEAR,FAR)/NEAR)/np.log(FAR/NEAR)
    image = cv2.applyColorMap(np.rint((1-t)*255).astype(np.uint8), cv2.COLORMAP_TURBO)
    image[~np.isfinite(z) | (z<=0)] = 0
    return image


def with_phone(pair, phone, scene):
    """Append independent context without changing either metric grid."""
    if not phone or "_measure" not in scene:
        return pair
    import io
    from PIL import Image, ImageDraw
    from agent.task_video import caption_font, fit
    try:
        with Image.open(io.BytesIO(pair)) as head:
            w,h = head.size
            canvas = Image.new("RGB", (w,h+646), (19,27,36))
            canvas.paste(head)
        if not fit(canvas, phone, (64,h+52,w-128,576)):
            return pair
        draw = ImageDraw.Draw(canvas)
        font = caption_font(22)
        for y, title in [(10,"头部彩色"), (80+scene["_rgb_panel_height"],"头部深度"), (h+10,"第三视角")]:
            draw.text((w-410,y),title,font=font,fill="white")
        out = io.BytesIO()
        canvas.save(out, format="JPEG", quality=92)
        return out.getvalue()
    except (KeyError, OSError, ValueError, Image.DecompressionBombError):
        return pair


def comparison(bgr, depth):
    width, margin = 900, 64
    heights = [round(width*x.shape[0]/x.shape[1]) for x in (bgr,depth)]
    canvas = np.full((sum(heights)+266,width+margin*2,3),(36,27,19),np.uint8)

    def label(s,x,y,scale=.56):
        cv2.putText(canvas,s,(x,y),cv2.FONT_HERSHEY_SIMPLEX,scale,
                    (248,244,236),1,cv2.LINE_AA)

    top = 68
    for title, source, h in zip(("RGB    /    visual reference","DEPTH    /    measure points here"),
                                (bgr,_color(depth)),heights):
        label(title,margin,top-40,.74)
        label("u ->     v down",width-112,top-40)
        panel = canvas[top:top+h,margin:margin+width]
        panel[:] = cv2.resize(source,(width,h),interpolation=(
            cv2.INTER_AREA if source is bgr else cv2.INTER_NEAREST))
        overlay = panel.copy()
        for i in range(11):
            x,y = round((width-1)*i/10),round((h-1)*i/10)
            label(str(i*100),margin+x-15,top-10)
            label(str(i*100),9,top+y+5)
            overlay[:,x] = 245
            overlay[y,:] = 245
        cv2.addWeighted(overlay,.24,panel,.76,0,panel)
        top += h+70
    y = top-39
    canvas[y:y+22,margin:margin+width] = _color(np.geomspace(NEAR,FAR,width)[None,:])
    for v in (.2,.3,.4,.5,.6,.8,1.,1.5,2.,2.5,3.):
        x = margin+round((width-1)*np.log(v/NEAR)/np.log(FAR/NEAR))
        label(f"{v:.1f}",x-13,y+47)
        canvas[y+22:y+28,x] = 255
    label("Depth Z (m, log scale)    /    colors clipped at limits    /    black = no depth",margin,y+83,.65)
    ok,jpeg = cv2.imencode(".jpg",canvas,[cv2.IMWRITE_JPEG_QUALITY,92])
    if not ok:
        raise ValueError("RGB-D 对照图编码失败")
    return jpeg.tobytes()


def paired_scene(bgr, depth, K, origin=ORIGIN, rotation=OPTICAL, *, source="nominal_urdf"):
    depth = np.asarray(depth)
    k = np.asarray(K,dtype=float)
    if (bgr is None or depth.ndim!=2 or min(depth.shape)<2 or k.shape!=(3,3)
            or not np.isfinite(k).all() or min(k[0,0],k[1,1])<=0):
        raise ValueError("RGB-D 图像或内参无效")
    return dict(rgb_available=True, frame="torso_link", geometry=source,
                _rgb_panel_height=round(900*bgr.shape[0]/bgr.shape[1]),
                _measure=(depth.copy(),k.copy(),origin.copy(),rotation.copy())), comparison(bgr,depth)


def observe_rgbd(read_frame, *, on_image, attempts=5):
    for attempt in range(attempts):
        if attempt:
            time.sleep(.06)
        f = read_frame()
        if not f.get("rgb_jpeg") or not f.get("depth_f32le_m"):
            continue
        rgb_id = f.get("rgb_stamp",f.get("raw"))
        depth_id = f.get("depth_stamp",f.get("stamp"))
        if rgb_id is None or depth_id is None:
            continue
        if "rgb_stamp" in f and "depth_stamp" in f and not abs(rgb_id-depth_id)<=.10:
            continue
        bgr = cv2.imdecode(np.frombuffer(base64.b64decode(f["rgb_jpeg"],validate=True),np.uint8),
                           cv2.IMREAD_COLOR)
        z = np.frombuffer(base64.b64decode(f["depth_f32le_m"],validate=True),"<f4").reshape(f["shape"])
        scene,jpeg = paired_scene(bgr,z,f.get("depth_K"))
        scene.update(rgb_id=rgb_id,depth_id=depth_id,registered=bool(f.get("registered")))
        on_image(jpeg)
        return scene
    return dict(rgb_available=False)


def measure(scene, points_uv):
    """Read only the supplied depth snapshot. Reject holes and mixed surfaces."""
    if not isinstance(points_uv,list) or not 1<=len(points_uv)<=MAX_POINTS:
        raise ValueError("measure 需要 1 至 12 个点")
    if "_measure" not in scene:
        raise ValueError("当前帧缺少深度信息")
    depth,k,origin,rotation = scene["_measure"]
    h,w = depth.shape
    result = []
    for uv in points_uv:
        if not isinstance(uv,list) or len(uv)!=2 or not all(
                type(t) in (int,float) and 0<=t<=1000 for t in uv):
            raise ValueError("深度图坐标须为 0 至 1000 的 [u,v]")
        x,y = round(uv[0]*(w-1)/1000),round(uv[1]*(h-1)/1000)
        p = dict(uv=uv,pixel=[x,y])
        result.append(p)
        z = float(depth[y,x])
        patch = depth[max(0,y-2):y+3,max(0,x-2):x+3]
        valid = patch[np.isfinite(patch)&(patch>0)]
        if (not np.isfinite(z) or z<=0 or len(valid)<max(3,patch.size//2)
                or np.count_nonzero(abs(valid-z)<=max(.015,z*.025)) < .7*len(valid)):
            p["error"] = "深度空洞或边缘混杂，请改测附近同一表面内部"
            continue
        ray = np.array([(x-k[0,2])/k[0,0],(y-k[1,2])/k[1,1],1.])
        xyz = origin + rotation @ (ray*z)
        p.update(xyz_mm=np.round(xyz*1000,1).tolist(),depth_mm=round(z*1000,1))
    return result
