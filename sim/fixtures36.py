"""Add visible test fixtures in memory, leaving the office MJCF untouched."""
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[1]/'assets/office'
TEAL = ".04 .75 .72 1"


def carton_station(world):
    # Same free paper carton, tape and label dimensions as RUA-Desk/physics.py.
    # Keep the photographed aisle parcel and storage stack untouched.
    bench = ET.SubElement(world, "body", name="carton_bench", pos="4.27 -2.92 0")
    ET.SubElement(bench, "geom", name="carton_top", type="box", pos="0 0 .808",
                  size=".26 .55 .022", rgba=".55 .38 .23 1")
    for x in (-.21, .21):
        for y in (-.50, .50):
            ET.SubElement(bench, "geom", type="box", pos=f"{x} {y} .393",
                          size=".023 .023 .393", rgba=".24 .28 .30 1")
    box = ET.SubElement(world, "body", name="carton", pos="4.2 -2.70 .9301")
    ET.SubElement(box, "freejoint", name="carton_free")
    ET.SubElement(box, "geom", name="paper", type="box", size=".097 .123 .100",
                  mass=".25", friction="1 .006 .001", condim="4", solref=".008 1",
                  solimp=".99 .99 .001", rgba=".78 .484 .221 1", conaffinity="5")
    for pos, size, color in [
        ("0 0 .1003", ".097 .012 .00025", ".86 .623 .32 1"),
        ("-.0973 0 .071", ".00025 .012 .029", ".82 .56 .29 1"),
        ("-.0973 .064 .026", ".00025 .033 .021", ".91 .91 .84 1"),
    ] + [(f"-.0977 {.04+.005*k} .029", ".0001 .001 .011", ".13 .16 .17 1") for k in range(10)]:
        ET.SubElement(box, "geom", type="box", pos=pos, size=size, rgba=color,
                      contype="0", conaffinity="0", mass="0")
    for side in ("left", "right"):
        palm = world.find(f".//body[@name='{side}_hand_base_link']")
        # Collision pads are rigidly part of the palm bases, never the carton.
        ET.SubElement(palm, "geom", name=f"{side}_palm_pad", type="box", pos=".026 0 .04",
                      size=".010 .029 .022", mass="0", rgba=TEAL, contype="4",
                      conaffinity="0", friction="1 .006 .001", condim="4",
                      solref=".008 1", solimp=".99 .99 .001")


def task_model():
    src = ROOT / "scene" / "g1_table.xml"
    root = ET.parse(src).getroot()
    world = root.find("worldbody")
    root.find("compiler").set("assetdir", str(src.parent))
    from equipment import install
    install(root)
    carton_station(world)
    # Small opposing jaws around the free handle. No constraint to the basket.
    for i, side in enumerate((-1, 1)):
        body = ET.SubElement(world, "body", name=f"guide_{i}",
                             pos=f"{2.354 + side*.08} -1.106 1.24")
        ET.SubElement(body, "freejoint", name=f"fork_{i}")
        ET.SubElement(body, "inertial", mass="1", pos="0 0 0", diaginertia=".02 .02 .02")
        for part, x, z, size in [
            ("lower", 0, -.015, ".014 .016 .005"),
            ("upper", 0, .017, ".014 .016 .004"),
            ("edge", side*.009, 0, ".004 .016 .014"),
        ]:
            ET.SubElement(body, "geom", name=f"jaw_{i}_{part}", type="box",
                          size=size, pos=f"{x} 0 {z}", rgba=TEAL, solref=".006 1")
    # Same two-axis contact fixture as experiments.check_office.pull_probe,
    # expressed in world axes so its joints are appended after the office props.
    probe = ET.SubElement(world, "body", name="probe", pos="-2.82 -3.3355 .87")
    for j, axis in enumerate(("0 1 0", "-1 0 0")):
        ET.SubElement(probe, "joint", name=f"axis{j}", type="slide", axis=axis, damping="5")
    ET.SubElement(probe, "geom", type="sphere", size=".007", mass=".05", name="ball",
                  rgba=TEAL, solref=".006 1")
    key = root.find("./keyframe/key[@name='scale_only']")
    key.set("qpos", key.get("qpos") + " 4.2 -2.70 .9301 1 0 0 0 2.274 -1.106 1.24 1 0 0 0 2.434 -1.106 1.24 1 0 0 0 0 0")
    # Render the actual fixed rubber hands. Keep legacy fixture frames for the office tasks.
    for side in ('left','right'):
        fingers=world.find(f".//body[@name='{side}_hand_base_link']")
        for geom in fingers.iter('geom'):
            geom.set('group','3');geom.set('rgba','0 0 0 0')
        mesh=ROOT.parent/'g1/meshes/articulated'/(side+'_rubber_hand.STL')
        ET.SubElement(root.find('asset'),'mesh',name=side+'_rubber',file=str(mesh))
        wrist=world.find(f".//body[@name='{side}_wrist_yaw_link']")
        ET.SubElement(wrist,'geom',name=side+'_fixed_palm',type='mesh',mesh=side+'_rubber',pos=f"0.0415 {0.003 if side=='left' else -0.003} 0",group='2',mass='0',contype='0',conaffinity='0',rgba='.105 .115 .125 1')
    for g in world.iter('geom'):
        if g.get('name','').startswith('jaw_') or g.get('name')=='ball':
            g.set('group','3');g.set('rgba','0 0 0 0')
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    # Only the cyan fixtures interact at the scripted hands. The G1 pose is
    # prescribed, not a force-controlled actor. Keep all scene contacts intact.
    for i in range(model.ngeom):
        if model.geom(i).name.endswith("_palm_pad"):
            continue
        name = model.body(model.geom_bodyid[i]).name
        if any(name.startswith(s) for s in ("left_", "right_")) and (
            "hand" in name or any(f in name for f in ("thumb", "index", "middle", "ring", "pinky"))
        ):
            model.geom_contype[i] = model.geom_conaffinity[i] = 0
    return model


def pull_target(t):
    """Original 14 mm probe stroke. The door receives collision forces only."""
    a = min(1., max(0., t / .28))
    b = min(1., max(0., (t - .36) / 3.8))
    theta = np.pi/2 * (3 - 2*b)*b*b
    c, s = np.cos(theta), np.sin(theta)
    return np.array([.033*a + .508*(1-c) - .020*s, -.508*s + .020*(c-1)])
