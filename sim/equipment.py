from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
root=Path(__file__).resolve().parents[1]
urdf=root/'assets/equipment/urdf/r1pro_2026.urdf'
def vec(v):return ' '.join(str(x) for x in v)
def origin(node):
    elem=node.find('origin')
    if elem is None:return {}
    rot=Rotation.from_euler('xyz',np.fromstring(elem.get('rpy','0 0 0'),sep=' '))
    return dict(pos=elem.get('xyz','0 0 0'),quat=vec(np.roll(rot.as_quat(),1)))
def install(tree):
    world=tree.find('worldbody')
    world.remove(world.find("body[@name='suspended_unit']"))
    old=world.find("body[@name='parked_mobile_robot']")
    pos=old.get('pos')
    world.remove(old)
    asset=tree.find('asset')
    r=ET.parse(urdf)
    links={l.get('name'):l for l in r.findall('link')}
    def add(body,n):
        for visual in links[n].findall('visual'):
            mesh=visual.find('geometry/mesh')
            path=urdf.parents[1]/'meshes'/Path(mesh.get('filename')).name
            assert path.is_file(),path
            name='r1pro_'+n
            ET.SubElement(asset,'mesh',file=str(path),name=name,inertia='shell')
            ET.SubElement(body,'geom',type='mesh',mesh=name,rgba=visual.find('material/color').get('rgba'),**origin(visual))
        for j in r.findall('joint'):
            if j.find('parent').get('link')==n:
                k=j.find('child').get('link')
                add(ET.SubElement(body,'body',name='r1pro_'+k,**origin(j)),k)
    add(ET.SubElement(world,'body',name='r1pro_base_link',pos='1.78 -1.15 0',quat='1 0 0 0',mocap='true'),'base_link')

