"""Read-only MID-360 returns. Not a count of physical objects or clearance."""
import cv2
import numpy as np


def clusters(xyz):
    """Aligned static scan, x forward, y left, metres relative to the lidar."""
    x,y,z=xyz.T
    r=np.hypot(x,y)
    valid=(np.isfinite(xyz).all(axis=1)&(r>.35)&(r<=3)&(x>=np.abs(y))
           &(z>-1.26+.075)&(z<.75))
    x,y,r=x[valid],y[valid],r[valid]
    mask=np.zeros((125,65),np.uint8)
    i,j=np.floor(x/.05).astype(int)+2,np.floor((y+3)/.05).astype(int)+2
    mask[j,i]=1
    count,labels=cv2.connectedComponents(cv2.dilate(mask,np.ones((3,3),np.uint8)))
    at=labels[j,i]
    regions=[]
    for k in range(1,count):
        use=at==k
        if use.sum()<6 or np.unique(i[use]+65*j[use]).size<3:
            continue
        regions.append(dict(nearest_m=round(float(r[use].min()),2),
                            left_m=round(float(np.median(y[use])),2),points=int(use.sum())))
    regions.sort(key=lambda v:v["nearest_m"])
    return dict(valid_returns=len(r),candidate_regions=len(regions) if regions else None,regions=regions[:8],
                nearest_return_m=round(float(r.min()),2) if len(r) else None,
                sector="±45 deg, 0.35–3 m",physical_object_count=None,
                clearance="unknown",alignment="static nominal mount")


def question(text):
    import re
    return bool(re.search("前面|前方|正前",text) and re.search("障碍|有几个|多少个|有东西|多远",text)
                and not re.search("前进|往前走|急停|停止|取消|暂停|走到",text))


def describe_front(result):
    if not result or not result.get("candidate_regions"):
        return "前方观测不足，无法判断障碍数量或是否畅通。"
    return (f"最近一次雷达快照中，前方 3 米内有 {result['candidate_regions']} 个候选区域，"
            f"最近回波约 {result['nearest_return_m']:.2f} 米。区域数不等于物体数，未确认可通行。")
