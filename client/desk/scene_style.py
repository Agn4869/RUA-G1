"""MuJoCo visual materials only. No writes to camera, collision or control state."""
from pathlib import Path
from xml.etree.ElementTree import SubElement

MATERIALS = Path(__file__).resolve().parent / 'materials'


def style(root):
    assets = root.find('asset')
    world = root.find('worldbody')
    if assets.find("texture[@name='kraft']") is not None:
        return

    def material(name, spec, shine, kind='cube', **kw):
        tex = dict(name=name, type=kind, file=(MATERIALS / (name + '.png')).as_posix())
        if name == 'kraft':
            tex.update(gridsize='6 1', gridlayout='RLFBUD')
        SubElement(assets, 'texture', **tex)
        SubElement(assets, 'material', name=name, texture=name,
                   specular=str(spec), shininess=str(shine), **kw)

    material('kraft', .02, .06)
    material('bench', .065, .15)
    material('tape', .20, .30)
    material('floor', .1, .11, '2d', texrepeat='1.8 1.8', texuniform='true')

    def coat(geom, name):
        geom.attrib.pop('rgba', None)
        geom.set('material', name)

    coat(world.find("geom[@name='floor']"), 'floor')
    coat(world.find("geom[@name='table']"), 'bench')
    carton = world.find("body[@name='carton']")
    if carton is not None:
        faces = carton.findall('geom')
        coat(faces[0], 'kraft')
        for tape in faces[1:3]:
            coat(tape, 'tape')

    # Specular trim and matte rubber use the existing render meshes.
    SubElement(assets, 'material', name='polymer', specular='.15', shininess='.42')
    SubElement(assets, 'material', name='rubber', specular='.10', shininess='.32')
    for part in world.find('body').iter('geom'):
        if part.get('group') == '1':
            if 'rubber_hand' in part.get('name', ''):
                part.attrib.update(material='rubber', rgba='.125 .151 .17 1')
            else:
                part.attrib.update(material='polymer', rgba='.75 .77 .79 1')

    # Matte white cabinets, continuous recessed handles, dark kick plates.
    # All background geometry belongs to the static world and never collides.
    def decor(x, y, z, a, b, c, color):
        SubElement(world, 'geom', type='box', pos=f'{x} {y} {z}', size=f'{a} {b} {c}',
                   rgba=color+' 1', group='2', contype='0', conaffinity='0', mass='0')
    white = '.82 .86 .88'
    edge = '.28 .35 .39'
    dark = '.125 .19 .24'
    decor(1.925, 0, -.38, .225, 2.8, .36, edge)
    decor(2., 0, -.74, .19, 2.8, .06, dark)
    for n in range(-4, 5):
        y = n * .6
        if n in (-2, 2):
            # Open shelf with instrument cases, finger lifts and inventory stickers.
            for z in (-.633,-.389,-.145):
                decor(1.625, y, z, .10, .258, .093, '.16 .40 .43')
                decor(1.62, y, z+.074, .12, .265, .018, '.12 .31 .35')
                decor(1.521, y, z+.012, .006, .082, .018, dark)
                decor(1.522, y+.168, z-.016, .006, .050, .023, white)
                decor(1.627, y, z-.103, .12, .299, .010, white)
            continue
        for z in (-.618, -.379, -.14):
            decor(1.69, y, z, .013, .297, .117, white)
            decor(1.675, y, z+.085, .003, .263, .012, dark)
            decor(1.667, y, z+.092, .007, .263, .005, '.65 .72 .74')
        decor(1.675, y-.206, -.659, .002, .052, .018, '.34 .61 .63')
    decor(1.911, 0, -.013, .28, 2.8, .02, white)
    decor(.199, 0, -.048, .011, .499, .005, edge)
    decor(.198, 0, -.031, .010, .499, .011, '.74 .79 .81')
    decor(.474, 0, -.073, .255, .48, .017, dark)

    head = root.find('visual/headlight')
    head.attrib.update(ambient='.45 .47 .51', diffuse='.34 .34 .34', specular='.04 .04 .04')
    world.find('light').attrib.update(pos='0 .85 1.65', dir='.32 -.85 -1.58',
                                      diffuse='.31 .30 .28', specular='.26 .25 .23',
                                      cutoff='52', exponent='1', castshadow='true')
    SubElement(world, 'light', pos='1.3 -.5 1.4', dir='-1 .5 -1.5',
               diffuse='.21 .24 .25', specular='.12 .14 .15', castshadow='false')
