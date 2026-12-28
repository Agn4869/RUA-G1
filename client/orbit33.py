import numpy as np
import mujoco as mj
import xml.etree.ElementTree as ET
from pathlib import Path
def geometry():
    xml=Path(__file__).resolve().parents[1]/'assets/g1/g1_29dof.xml'
    tree=ET.parse(xml)
    tree.find('compiler').set('meshdir',str(xml.parent)+'/')
    world=tree.find('worldbody')
    display=ET.parse(Path(__file__).resolve().parents[1]/"assets/g1/head_visual.xml")
    tree.find("asset").extend(display.findall("mesh"))
    head=world.find(".//body[@name='head_link']")
    head.remove(head.find("geom[@name='head_link']"))
    for surface in display.findall("geom"):
        surface.attrib.update(group="1",contype="0",conaffinity="0",mass="0")
        head.append(surface)
    # The proxy penetrates the wrist at rest. Keep the detailed hand shell.
    proxy=world.find(".//geom[@name='puppet_collision_right_hand']")
    proxy.set('contype','0');proxy.set('conaffinity','0')
    for side in ('left','right'):
        world.find(f".//geom[@name='{side}_rubber_hand_visual']").set('rgba','.105 .115 .125 1')
    for joint in world.iter('joint'):joint.set('armature','.01')
    vis=ET.SubElement(tree.getroot(),'visual')
    ET.SubElement(vis,'global',offwidth='1200',offheight='1000')
    ET.SubElement(vis,'headlight',ambient='.46 .46 .48',diffuse='.65 .65 .65')
    ET.SubElement(vis,'rgba',fog='.29 .37 .44 1')
    asset=tree.find('asset')
    ET.SubElement(asset,'texture',type='skybox',builtin='gradient',rgb1='.10 .16 .22',rgb2='.29 .37 .44',width='256',height='1536')
    ET.SubElement(asset,'texture',type='2d',name='grid',builtin='checker',rgb1='.20 .26 .32',rgb2='.22 .28 .34',width='128',height='128')
    ET.SubElement(asset,'material',name='tiles',texture='grid',texrepeat='2 2',texuniform='true')
    ET.SubElement(world,'geom',type='plane',pos='0 0 -.805',size='0 0 .1',material='tiles',group='2',contype='0',conaffinity='0')
    return mj.MjModel.from_xml_string(ET.tostring(tree.getroot(),encoding='unicode'))

import sys,csv
from PyQt5.QtWidgets import *
from PyQt5.QtCore import Qt,QTimer,QProcess
from PyQt5.QtGui import QImage,QPixmap
class View(QLabel):
    def __init__(self,m):
        super().__init__()
        self.m=m;self.d=mj.MjData(m)
        self.r=mj.Renderer(m,height=800,width=960)
        self.opt=mj.MjvOption();self.opt.geomgroup[0]=0
        self.cam=mj.MjvCamera();self.preset(0)
        self.setMinimumSize(300,180);self.setScaledContents(True)
        self.setCursor(Qt.OpenHandCursor)
    def preset(self,i):
        cam=self.cam
        cam.lookat[:],cam.distance,cam.azimuth,cam.elevation=[
            ((0,-.07,.07),1.52,130,-12),((0,0,-.15),2.32,115,-9),
            ((.04,-.27,-.19),.64,112,-11),((0,.07,.07),1.52,50,-12),((.04,.27,-.19),.64,68,-11)][i]
        self.dirty=True
    def mousePressEvent(self,e):self.p=e.pos();self.setCursor(Qt.ClosedHandCursor)
    def mouseReleaseEvent(self,e):self.setCursor(Qt.OpenHandCursor)
    def mouseMoveEvent(self,e):
        off=e.pos()-self.p;self.p=e.pos()
        action=mj.mjtMouse.mjMOUSE_ROTATE_V if e.buttons()&Qt.LeftButton else mj.mjtMouse.mjMOUSE_MOVE_V
        mj.mjv_moveCamera(self.m,action,off.x()/self.height(),off.y()/self.height(),self.cam)
        self.dirty=True
    def wheelEvent(self,e):
        self.cam.distance=np.clip(self.cam.distance*np.exp(-e.angleDelta().y()/950),.18,8)
        self.dirty=True
    def resizeEvent(self,e):self.dirty=True
    def draw(self,q):
        if not self.dirty and np.array_equal(q,self.d.qpos[-29:]):return
        self.dirty=False;self.d.qpos[-29:][:]=q;mj.mj_forward(self.m,self.d)
        distance=self.cam.distance
        self.cam.distance*=max(1,self.width()/self.height()/1.2)
        self.r.update_scene(self.d,camera=self.cam,scene_option=self.opt)
        self.cam.distance=distance
        a=self.r.render()
        pic=QImage(a.data,960,800,2880,QImage.Format_RGB888)
        self.setPixmap(QPixmap.fromImage(pic.scaled(self.size(),Qt.KeepAspectRatioByExpanding,Qt.SmoothTransformation).copy(
            max(0,round((self.height()*1.2-self.width())/2)),max(0,round((self.width()/1.2-self.height())/2)),self.width(),self.height())))
