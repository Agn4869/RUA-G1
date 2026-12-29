"""Camera and map inspection tools, mounted only inside MapPage."""
from datetime import datetime
import base64
import json
import os
from pathlib import Path
import subprocess
import threading
import time

import cv2
import numpy as np
from PyQt5.QtCore import Qt, QObject, QTimer, pyqtSignal
from PyQt5.QtGui import QImage, QPixmap
from PyQt5.QtWidgets import (QWidget,QVBoxLayout,QHBoxLayout,QLabel,QPushButton,
                             QSizePolicy,QComboBox,QStackedWidget,QFileDialog,QMessageBox)

from client.map_fusion import fuse,local_map
from client.map_camera import frames,decode,depth_image,geometry
from client.map_products import write_ply,occupancy,save_grid,export_model,semantic,validate_grid
from client.map_data import default_root
from client.map_level import attitude,coordinates,horizon,point_at,position_text


class Picture(QLabel):
    clicked=pyqtSignal()
    pixel=pyqtSignal(float,float)

    def __init__(self, placeholder):
        super().__init__()
        self.placeholder=placeholder
        self.image=None
        self.setSizePolicy(QSizePolicy.Ignored,QSizePolicy.Ignored)
        self.setAlignment(Qt.AlignCenter)
        self.setStyleSheet("background:#101f32;color:#bcd0e1;border-radius:6px;font-size:13px")
        self.setText(placeholder)

    def mousePressEvent(self,event):
        self.clicked.emit()
        if self.image is not None and self.pixmap() and self.pixmap().width()>0:
            w,h=self.pixmap().width(),self.pixmap().height()
            x=(event.x()-(self.width()-w)/2)/w
            y=(event.y()-(self.height()-h)/2)/h
            if 0<=x<1 and 0<=y<1:
                self.pixel.emit(x*self.image.width(),y*self.image.height())

    def display(self, bgr=None):
        if bgr is None:
            self.image=None
            self.setText(self.placeholder)
            return
        a=np.ascontiguousarray(bgr[:,:,::-1])
        h,w=a.shape[:2]
        self.image=QPixmap.fromImage(QImage(a.data,w,h,w*3,QImage.Format_RGB888))
        self.fit()

    def fit(self):
        if self.image is not None:
            self.setPixmap(self.image.scaled(self.size(),Qt.KeepAspectRatio,Qt.SmoothTransformation))

    def resizeEvent(self,e):
        self.fit()


def detect(jpeg):
    # Explicit existing P0 environment, kept separate from the desktop interpreter.
    config=default_root()/"vision-path.txt"
    if not config.is_file():
        raise ValueError("未配置本机视觉环境")
    work=Path(config.read_text(encoding="utf-8-sig").strip())
    python=work/"vision/Scripts/python.exe"
    if not python.is_file() or not work.is_absolute():
        raise ValueError("未找到本机视觉环境")
    worker=Path(__file__).with_name("map_detect.py")
    r=subprocess.run([str(python),"-B",str(worker),str(work)],cwd=work,
                     input=base64.b64decode(jpeg,validate=True),capture_output=True,
                     creationflags=subprocess.CREATE_NO_WINDOW,timeout=90,check=True)
    return json.loads(next(line[8:] for line in r.stdout.splitlines() if line.startswith(b"OBJECTS ")))


class Views(QObject):
    validated=pyqtSignal(str,bool)
    calibration_event=pyqtSignal(object,object)
    detected=pyqtSignal(int,object)
    camera_error=pyqtSignal(int)

    def __init__(self,page,scene_type,left,bar,side):
        super().__init__(page)
        self.page=page
        self.autofit=True
        self.epoch=0
        self.stop=None
        self.packet=self.current=self.grid=None
        self.objects=[]
        self.last_grid=self.last_frame=0.
        self.frozen=self.busy=False
        self.selector=QComboBox()
        self.selector.addItems(["雷达地图","二维栅格","彩色画面","深度画面","相机三维","水平校正","调平点云","融合预览"])
        bar.insertWidget(0,self.selector)
        self.stack=QStackedWidget()
        left.addWidget(self.stack,1)
        self.stack.addWidget(page.scene)
        self.pictures=[Picture(t) for t in ("等待地图","请连接相机","等待深度")]
        for image in self.pictures:
            self.stack.addWidget(image)
        self.local=scene_type()
        self.local.camera=True
        self.local.reset()
        self.stack.addWidget(self.local)
        self.horizontal=Picture("等待有效 IMU 与相机标定")
        self.flat=scene_type()
        self.flat.camera=True
        self.flat.leveled=True
        self.stack.addWidget(self.horizontal)
        self.stack.addWidget(self.flat)
        self.fused=scene_type()
        self.fused.camera=self.fused.leveled=self.fused.fusion=True
        self.fused.reset()
        self.stack.addWidget(self.fused)
        self.last_fusion=0.
        self.fit_flat=True
        self.stack.setMinimumHeight(210)
        self.calibration_stop=None
        self.pictures[1].pixel.connect(self.pick)
        self.pictures[1].setCursor(Qt.CrossCursor)
        self.pictures[2].pixel.connect(self.pick)
        self.pictures[2].setCursor(Qt.CrossCursor)
        self.strip=QWidget()
        self.strip.setFixedHeight(126)
        strip=QHBoxLayout(self.strip)
        strip.setContentsMargins(0,0,0,0)
        self.thumbs=[]
        for title,idx in (("RGB  ·  彩色",2),("DEPTH  ·  近暖远冷",3),("GRID  ·  二维栅格",1)):
            col=QVBoxLayout()
            col.setSpacing(3)
            caption=QLabel(title)
            caption.setFixedHeight(21)
            col.addWidget(caption)
            pic=Picture("等待数据")
            pic.setFixedHeight(96)
            pic.setCursor(Qt.PointingHandCursor)
            pic.clicked.connect(lambda i=idx:self.selector.setCurrentIndex(i))
            col.addWidget(pic)
            self.thumbs.append(pic)
            strip.addLayout(col,1)
        left.addWidget(self.strip)
        self.tools=QWidget()
        pane=QVBoxLayout(self.tools)
        pane.setContentsMargins(0,0,0,0)
        pane.setSpacing(6)
        row=QHBoxLayout()
        pane.addLayout(row)
        def action(text,fn):
            b=QPushButton(text)
            b.clicked.connect(fn)
            row.addWidget(b)
            return b
        self.cam=action("连接相机",self.toggle)
        self.snap=action("识别一帧",self.inspect)
        self.info=QLabel()
        self.info.setTextFormat(Qt.PlainText)
        self.info.setObjectName("sub")
        self.info.setWordWrap(True)
        self.info.setMinimumHeight(40)
        pane.addWidget(self.info)
        self.export=QPushButton("导出彩色模型")
        self.export.setToolTip("保存当前单帧 RGB 纹理、相机局部点云、网格和本帧识别结果")
        self.export.clicked.connect(self.export_camera)
        row=QHBoxLayout()
        pane.addLayout(row)
        row.addWidget(self.export)
        self.calibrate=action("联合标定",self.start_calibration)
        self.calibrate.setToolTip("静止采集 8 组雷达与深度帧，生成候选外参，不自动应用")
        self.calibration_event.connect(self.on_calibration)
        side.addWidget(self.tools)
        self.validated.connect(self.validation_done)
        self.validating=False
        self.grid_btn=QPushButton("导出并验证 Nav2 栅格")
        self.grid_btn.clicked.connect(self.export_grid)
        side.addWidget(self.grid_btn)
        self.selector.currentIndexChanged.connect(self.select)
        self.detected.connect(self.finish_detection)
        self.camera_error.connect(self.disconnected)
        self.timer=QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(160)

    def select(self,index):
        self.stack.setCurrentIndex(index)
        self.page.density.setVisible(index==0 and self.page.source.currentIndex()!=1)
        self.page.cut.setVisible(index==0 and self.page.source.currentIndex()==2)
        for i,check in enumerate(self.page.checks):
            check.setVisible(index==0 and (i==0 or self.page.source.currentIndex()==0 or
                                          (i==1 and self.page.source.currentIndex()==2)))
        self.page.arrow.setVisible(index==0 and self.page.source.currentIndex()!=1)
        for btn in self.page.orbit_buttons:
            btn.setEnabled(index in (0,4,6,7))
        if index>=2 and self.page.source.currentIndex() and not self.stop:
            self.toggle()
        if index in (5,6,7):
            self.page.note.setText("以躯干原点为参考，按重力调平。暗色为视野外。仅静稳时有效。")
            if self.current:
                self.update_level(self.current)
        if index in (2,3):
            self.page.note.setText("点击画面测量前后、左右及相对高度。原点为躯干中心，结果仅供参考。")
        if index==1:
            self.update_grid()
            self.page.note.setText("青色为观测到的地面，橙色为障碍候选，深色为未知。仅供检查，未验证通行条件。")
        elif index==4:
            self.page.note.setText("相机局部坐标，未与雷达地图融合。分路时间仅供估计，不可用于控制。")
        elif index==0 and self.grid is not None:
            self.page.note.setText("蓝色箭头表示朝向。两条轨迹的三维差不代表绝对精度。")

    def change_source(self,source):
        self.shutdown()
        self.grid=None
        self.pictures[0].display()
        self.thumbs[2].display()
        self.selector.setCurrentIndex(0)
        self.tools.setVisible(source>0)
        self.strip.setVisible(source>0)
        self.grid_btn.setVisible(source!=1)
        for i in range(2,self.selector.count()):
            self.selector.model().item(i).setEnabled(source>0)
        self.selector.model().item(1).setEnabled(source!=1)

    def shutdown(self):
        if self.calibration_stop:
            self.calibration_stop.set()
            self.calibration_stop=None
            self.calibrate.setText("联合标定")
            self.calibrate.setEnabled(True)
        self.epoch+=1
        if self.stop:
            self.stop.set()
        self.stop=None
        self.frozen=False
        self.autofit=True
        self.cam.setText("连接相机")
        self.cam.setEnabled(True)
        self.snap.setText("识别一帧")
        self.info.setText("相机未连接 · 只读 SSH G1")
        self.clear()

    def clear(self):
        self.fit_flat=True
        self.horizontal.display()
        self.fused.cloud=self.fused.rgb=None
        self.last_fusion=0.
        self.fused.invalidate()
        self.flat.cloud=self.flat.rgb=None
        self.flat.invalidate()
        self.current=self.packet=None
        self.objects=[]
        self.snap.setEnabled(False)
        self.export.setEnabled(False)
        for pic in self.thumbs[:2]+self.pictures[1:]:
            pic.display()
        self.local.cloud=self.local.rgb=None
        self.local.invalidate()

    def toggle(self):
        if self.stop:
            self.shutdown()
            return
        self.epoch+=1
        epoch=self.epoch
        self.stop=stop=threading.Event()
        self.cam.setText("断开相机")
        self.info.setText("正在读取 G1 相机…")
        self.last_frame=time.monotonic()
        def read():
            try:
                for f in frames(stop,calibration=True):
                    if stop.is_set():
                        break
                    if not f:
                        continue
                    try:
                        a,b=decode(f)
                        g=geometry(f,a,b)
                        if a is None and b is None:
                            continue
                        session=self.page.session
                        if (epoch==self.epoch and session and not session.stop.is_set()
                                and getattr(session,"recorder",None) and g and g["color"] is not None
                                and g["colored"].any()):
                            session.recorder.submit("frame",f)
                        if epoch==self.epoch and not self.frozen:
                            self.packet=(epoch,time.monotonic(),f,a,b,g)
                    except (ValueError,KeyError,TypeError,cv2.error):
                        continue
            except OSError:
                pass
            finally:
                try:
                    self.camera_error.emit(epoch)
                except RuntimeError:
                    pass
        threading.Thread(target=read,daemon=True).start()

    def disconnected(self,epoch):
        if epoch==self.epoch:
            self.shutdown()
            self.info.setText("相机断开 · 检查 G1 与只读服务")

    def refresh(self):
        if not self.page.isVisible():
            return
        now=time.monotonic()
        if now-self.last_grid>1 and (self.selector.currentIndex()==1 or self.strip.isVisible()):
            self.update_grid()
        if not self.stop or self.frozen:
            return
        packet=self.packet
        if packet and packet[0]==self.epoch and packet[1]>self.last_frame and now-packet[1]<1.2:
            self.last_frame=packet[1]
            self.present(packet)
        elif now-self.last_frame>2:
            self.clear()
            self.info.setText("等待新帧 · 已清除旧画面")

    def present(self,packet):
        self.current=packet
        _,_,f,bgr,d,g=packet
        self.objects=[]
        self.update_level(packet)
        for i,im in enumerate((bgr,depth_image(d) if d is not None else None)):
            self.thumbs[i].display(im)
            self.pictures[i+1].display(im)
        self.snap.setEnabled(bgr is not None and not self.busy)
        self.export.setEnabled(bool(g and g["color"] is not None and g["colored"].any()))
        if g is None:
            self.local.cloud=self.local.rgb=None
            self.local.invalidate()
            self.info.setText("等待有效深度与内参")
            return
        mask=g["colored"] if self.export.isEnabled() else g["valid"]
        xyz=g["xyz"][mask]
        self.local.cloud=xyz[:,[0,2,1]]*np.array([1,1,-1])
        self.local.rgb=g["color"][mask] if self.export.isEnabled() else None
        if self.autofit and self.local.rgb is not None:
            self.local.reset()
            self.autofit=False
        self.local.invalidate()
        delta="—" if g["dt"] is None else f"{g['dt']*1000:.0f} ms"
        self.info.setText(f"{g['reason']}\n帧差 {delta}   ·   {len(xyz):,} 点")

    def update_grid(self):
        self.last_grid=time.monotonic()
        scene=self.page.scene
        self.grid=None
        if scene.record and scene.cloud is not None:
            try:
                grid,meta,floor=occupancy(scene.cloud)
                self.grid=grid,meta,floor
            except ValueError:
                pass
        self.grid_btn.setEnabled(not self.validating and self.grid is not None and self.page.session is None)
        if self.grid is None:
            self.pictures[0].display()
            self.thumbs[2].display()
            return
        img=np.full((*grid.shape,3),(49,32,17),np.uint8)
        img[grid==254]=(170,177,56)
        img[grid==0]=(69,153,255)
        path=scene.record.mapping[:scene.record.indices(scene.elapsed)[0],1:3]
        px=np.floor((path-meta["origin"][:2])/meta["resolution"]).astype(np.int32)
        px[:,1]=len(grid)-1-px[:,1]
        if len(px):
            cv2.polylines(img,[px],False,(255,210,100),1)
            cv2.circle(img,tuple(px[-1]),2,(255,255,255),-1)
        for pic in (self.pictures[0],self.thumbs[2]):
            pic.display(img)
        self.grid_btn.setToolTip(f"地面估高 {floor:.2f} m，分辨率 0.10 m，未验证通行能力")

    def inspect(self):
        if self.frozen:
            self.frozen=False
            self.last_frame=time.monotonic()
            self.clear()
            self.snap.setText("识别一帧")
            self.info.setText("等待新帧")
            return
        if not self.current or self.busy:
            return
        self.frozen=self.busy=True
        self.snap.setEnabled(False)
        self.selector.setCurrentIndex(2)
        self.info.setText("已冻结当前帧 · 本机识别中…")
        epoch=self.epoch
        jpeg=self.current[2]["rgb_jpeg"]
        def run():
            try:
                objects=detect(jpeg)
            except Exception:
                objects=None
            try:
                self.detected.emit(epoch,objects)
            except RuntimeError:
                pass
        threading.Thread(target=run,daemon=True).start()

    def finish_detection(self,epoch,objects):
        self.busy=False
        if epoch!=self.epoch or not self.current:
            return
        self.snap.setEnabled(True)
        self.snap.setText("恢复实时")
        if objects is None:
            self.info.setText("已冻结 · 本机识别环境不可用")
            return
        self.objects=objects
        im=self.current[3].copy()
        for obj in objects:
            x,y,r,b=obj["bbox"]
            cv2.rectangle(im,(x,y),(r,b),(69,230,170),3)
            cv2.putText(im,f"{obj['label']} {obj['score']:.0%}",(x,max(y-6,18)),
                        cv2.FONT_HERSHEY_SIMPLEX,.65,(69,230,170),2,cv2.LINE_AA)
        self.pictures[1].display(im)
        self.thumbs[0].display(im)
        estimates=semantic(self.current[-1],objects)
        level=attitude(self.current[2])
        hits=[o for o in estimates if "camera_xyz_m" in o]
        if hits:
            obj=hits[0]
            torso,flat=coordinates(np.array(obj["camera_xyz_m"]),level)
            self.page.note.setText(obj["label"]+" · "+("调平" if level is not None else "躯干系")+"\n"+
                                   position_text(flat if flat is not None else torso))
        self.info.setText(f"冻结帧 · {len(objects)} 个候选\n相机坐标估计 {sum('camera_xyz_m' in x for x in estimates)} 个")

    def destination(self,name):
        root=QFileDialog.getExistingDirectory(self.page,"选择导出目录",str(default_root()))
        if root:
            return Path(root)/(name+datetime.now().strftime("_%Y%m%d_%H%M%S_%f"))

    def export_camera(self):
        if not self.current:
            return
        _,_,frame,bgr,_,g=self.current
        objects=self.objects
        fused=None
        if self.selector.currentIndex()==7:
            if self.fused.cloud is None or self.last_fusion<self.current[1]:
                self.page.note.setText("等待有效配对后再导出融合点云。")
                return
            fused=self.fused.cloud,self.fused.rgb
        dest=self.destination("Camera")
        if dest:
            try:
                export_model(dest,bgr,g,objects,frame)
                if fused:
                    write_ply(dest/"fusion_leveled_torso_m.ply",*fused)
                QMessageBox.information(self.page,"融合预览与相机模型" if fused else "相机单帧模型",str(dest))
            except (ValueError,OSError,cv2.error):
                QMessageBox.warning(self.page,"导出失败","检查目录和有效深度覆盖。")

    def export_grid(self):
        self.update_grid()
        if not self.grid or self.page.session:
            return
        grid=self.grid
        dest=self.destination("Nav2")
        if dest:
            try:
                save_grid(dest,*grid)
                self.validating=True
                self.grid_btn.setEnabled(False)
                self.grid_btn.setText("Nav2 正在回读…")
                def run():
                    try:
                        ok=validate_grid(dest/"map.yaml")
                    except (ValueError,OSError,subprocess.TimeoutExpired):
                        ok=False
                    try:
                        self.validated.emit(str(dest),ok)
                    except RuntimeError:
                        pass
                threading.Thread(target=run,daemon=True).start()
            except OSError:
                QMessageBox.warning(self.page,"写入失败","请检查目录权限。")

    def validation_done(self,path,ok):
        self.validating=False
        self.grid_btn.setText("导出并验证 Nav2 栅格")
        self.update_grid()
        result="Nav2 回读一致，仅供检查" if ok else "已导出，未通过 Nav2 回读验证"
        self.grid_btn.setToolTip(result+"\n"+path)
        if self.page.isVisible():
            QMessageBox.information(self.page,result,path)

    def update_level(self,packet):
        _,_,frame,bgr,depth,g=packet
        index=self.selector.currentIndex()
        if index==7:
            context=None
            if self.page.session and hasattr(self.page,"scan_history"):
                context=local_map(frame,self.page.scan_history,self.page.scene.cloud)
            try:
                xyz,rgb,n,total=fuse(frame,g,context)
            except ValueError as error:
                if time.monotonic()-self.last_fusion>1.2:
                    self.fused.cloud=self.fused.rgb=None
                    self.fused.invalidate()
                self.page.note.setText(str(error)+(" · 保留上一帧" if self.fused.cloud is not None else ""))
                return
            self.last_fusion=time.monotonic()
            self.fused.cloud,self.fused.rgb=xyz,rgb
            self.fused.invalidate()
            source="当前地图" if context is not None else "单帧雷达"
            self.page.note.setText(f"{source} · 着色 {n:,}/{total:,} 点\n蓝色为未着色雷达点，含相机三维。仅静态预览。")
            return
        if index not in (5,6):
            return
        level=attitude(frame)
        if index==5:
            self.horizontal.display(horizon(frame,bgr,level))
        elif index==6:
            if g is None or level is None:
                self.flat.cloud=self.flat.rgb=None
                self.flat.invalidate()
                self.page.note.setText("没有有效的静稳 IMU 或深度数据，已暂停调平。")
                return
            colored=g["color"] is not None and g["colored"].any()
            valid=g["colored"] if colored else g["valid"]
            _,points=coordinates(g["xyz"][valid],level)
            self.flat.cloud=points
            self.flat.rgb=g["color"][valid] if colored else None
            if self.fit_flat and len(points):
                self.flat.reset()
                self.fit_flat=False
            self.flat.invalidate()
        if level is not None:
            pitch=np.degrees(np.arcsin(-np.clip(level[2,0],-1,1)))
            roll=np.degrees(np.arctan2(level[2,1],level[2,2]))
            self.page.note.setText(f"安装俯角 47.6°（模型）\nIMU 横滚 {roll:+.1f}° · 俯仰 {pitch:+.1f}°\n暗色为未观测区域。")

    def pick(self,x,y):
        if not self.current:
            return
        _,_,frame,_,depth,g=self.current
        level=attitude(frame)
        point=None
        if self.selector.currentIndex()==2:
            point=point_at(g,(x,y),level)
        elif depth is not None and g is not None:
            u,v=int(x),int(y)
            z=depth[max(0,v-2):v+3,max(0,u-2):u+3]
            z=z[np.isfinite(z)&(z>=.2)&(z<=7.5)]
            if len(z)>=8 and np.ptp(z)<.1:
                k=np.asarray(frame.get("depth_K",frame.get("K")))
                point=coordinates(np.linalg.solve(k,[x,y,1.])*np.median(z),level)
        if point is None:
            self.page.note.setText("该处缺少可靠深度，请避开边缘或在深度图中选择。")
            return
        torso,flat=point
        self.page.note.setText("点击时刻 · 躯干原点（估计）\n机身 "+position_text(torso)+
                               ("\n调平 "+position_text(flat) if flat is not None else "\n无有效 IMU"))

    def start_calibration(self):
        if self.calibration_stop is not None:
            return
        from client.map_calibration import collect
        self.calibration_stop=stop=threading.Event()
        self.calibrate.setEnabled(False)
        self.calibrate.setText("静止采集 0/8")
        def run():
            try:
                folder,report=collect(default_root(),stop,lambda n:self.calibration_event.emit(stop,n))
                result=(folder,report)
            except Exception:
                result=None
            try:
                self.calibration_event.emit(stop,result)
            except RuntimeError:
                pass
        threading.Thread(target=run,daemon=True).start()

    def on_calibration(self,stop,result):
        if self.calibration_stop is not stop:
            return
        if isinstance(result,int):
            self.calibrate.setText(f"静止采集 {result}/8")
            return
        self.calibration_stop=None
        self.calibrate.setText("联合标定")
        self.calibrate.setEnabled(True)
        if not result:
            self.page.note.setText("配对或共同可见表面不足，请检查 IMU、雷达与深度数据。未修改外参。")
            return
        folder,report=result
        a,b=report["before"]["median_mm"],report["after"]["median_mm"]
        text=f"复核点面残差中位数 {a:.1f} → {b:.1f} mm。候选未应用。"
        self.page.note.setText(text)
        self.calibrate.setToolTip(text+"\n"+"\n".join(report["reasons"])+"\n"+str(folder))
        if self.page.isVisible():
            QMessageBox.information(self.page,"静止标定候选",text+"\n"+"\n".join(report["reasons"])+"\n"+str(folder))
