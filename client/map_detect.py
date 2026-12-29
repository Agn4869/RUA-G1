"""One-shot local detection worker. Pixels arrive via stdin, never in process arguments."""
import os
from pathlib import Path
import sys
import json

if __name__=="__main__":
    work=Path(sys.argv[1])
    os.environ.update(YOLO_OFFLINE="true",YOLO_AUTOINSTALL="false",YOLO_CONFIG_DIR=str(work/"yolo"),
                      OMP_NUM_THREADS="3",MKL_NUM_THREADS="3")
    sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
    import cv2
    import numpy as np
    from agent.vision_adapter import detector
    image=cv2.imdecode(np.frombuffer(sys.stdin.buffer.read(8000000),np.uint8),1)
    h,w=image.shape[:2]
    model=detector(work/"upstream",work/"models")
    results=model.process_image(image,w,h,conf=.7)
    objects=[]
    for d in results.detections:
        obj=dict(label=str(d.class_name),score=float(d.confidence),bbox=list(map(int,d.bbox)))
        if d.mask is not None and d.mask.shape==(h,w):
            polygons,_=cv2.findContours(d.mask.astype(np.uint8),cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
            if polygons:
                obj["polygon"]=cv2.approxPolyDP(max(polygons,key=cv2.contourArea),2,True).reshape(-1,2).tolist()
        objects.append(obj)
    print("OBJECTS "+json.dumps(objects))
