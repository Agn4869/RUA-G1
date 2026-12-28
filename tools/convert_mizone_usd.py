"""Convert OpenArm V2 USD triangle meshes to MuJoCo, with a separate movable cap.
Only rebuilding assets requires usd-core. Source commit and provenance in sim/REVO2.md.
"""

from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from pxr import Usd, UsdGeom

ROOT = Path(__file__).resolve().parents[1] / "assets/maidong"
OUT = ROOT / "openarm"


def convert():
    stage = Usd.Stage.Open(str(OUT / "blue_bottle_v2.usd"))
    root = ET.parse(ROOT / "bottle.xml").getroot()
    root.set("model", "Mizone_OpenArm_V2")
    assets = root.find("asset")
    for mesh in assets.findall("mesh"):
        assets.remove(mesh)
    assets.find("texture").set("file", "textures/mizone_label_360.png")
    ET.SubElement(
        assets, "texture", name="knurl", type="2d", file="textures/bottle_cap_knurl.png"
    )
    ET.SubElement(assets, "material", name="grip", texture="knurl", emission=".15")
    body = root.find("worldbody/body")
    cap = body.find("body")
    for parent in (body, cap):
        for geom in parent.findall("geom"):
            if geom.get("type") == "mesh":
                parent.remove(geom)
    for part, mat in [
        ("BodyPET", "blue_pet"),
        ("LabelSleeve", "sleeve"),
        ("WaterMeniscus", "blue_pet"),
        ("CapSide", "grip"),
        ("CapTop", "polymer"),
    ]:
        mesh = UsdGeom.Mesh.Get(stage, "/BlueBottle/Visuals/" + part)
        xyz = np.array(mesh.GetPointsAttr().Get())
        uv = np.array(UsdGeom.PrimvarsAPI(mesh).GetPrimvar("st").ComputeFlattened())
        idx = np.array(mesh.GetFaceVertexIndicesAttr().Get())
        if not np.all(np.array(mesh.GetFaceVertexCountsAttr().Get()) == 3) or len(
            idx
        ) != len(uv):
            raise ValueError(part)
        if part.startswith("Cap"):
            xyz[:, 2] -= 0.191
        with (OUT / (part + ".obj")).open("w", encoding="ascii") as f:
            np.savetxt(f, xyz, fmt="v %.9g %.9g %.9g")
            np.savetxt(f, uv, fmt="vt %.9g %.9g")
            for i in range(0, len(idx), 3):
                f.write(
                    "f " + " ".join(f"{idx[k]+1}/{k+1}" for k in range(i, i + 3)) + "\n"
                )
        ET.SubElement(assets, "mesh", name=part, file=part + ".obj", inertia="shell")
        ET.SubElement(
            cap if part.startswith("Cap") else body,
            "geom",
            type="mesh",
            mesh=part,
            material=mat,
            mass="0",
            contype="0",
            conaffinity="0",
            euler="0 0 3.15",
        )
    for key, r in zip(
        ("glass", "rib", "shoulder", "dome", "taper", "neck"),
        (0.0305, 0.028, 0.0304, 0.029, 0.026, 0.018),
    ):
        g = body.find(f"geom[@name='{key}']")
        g.set("size", f"{r} {g.get('size').split()[1]}")
    cap.find("geom[@name='lid']").set("size", ".0198 .013")
    cap.find("geom[@type='box']").set("pos", ".011 0 .0141")
    ET.indent(root)
    ET.ElementTree(root).write(OUT / "bottle.xml", encoding="unicode")


if __name__ == "__main__":
    convert()

