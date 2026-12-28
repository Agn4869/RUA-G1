"""Compose an external G1 MJCF with Gala's physical fridge geometry.

No third-party robot meshes or model weights are copied into Gala.
"""

from pathlib import Path
import xml.etree.ElementTree as ET


FRIDGE = Path(__file__).resolve().parents[4]/'assets/office' / "assets/fetch_coke/fridge.xml"


def _attach_revo2(robot: ET.Element, g1_xml: Path, mjcf_dir: Path) -> int:
    """Mount official converted Revo2 hands; retain its URDF mimic geometry."""
    world = robot.find("worldbody")
    assets = robot.find("asset")
    if any(body.get("name", "").startswith("right_hand_") for body in world.iter("body")):
        raise ValueError("G1 already has articulated hands; use Menagerie g1.xml")
    equality = robot.find("equality")
    if equality is None:
        equality = ET.SubElement(robot, "equality")
    actuators = robot.find("actuator")
    if actuators is None:
        actuators = ET.SubElement(robot, "actuator")
    joint_count = 0
    for side in ("left", "right"):
        hand_path = mjcf_dir / f"revo2_{side}.xml"
        urdf_path = mjcf_dir.parent / "urdf" / f"revo2_{side}.urdf"
        if not hand_path.is_file() or not urdf_path.is_file():
            raise FileNotFoundError(f"Revo2 MJCF and source URDF required: {hand_path}, {urdf_path}")
        hand = ET.parse(hand_path).getroot()
        urdf = ET.parse(urdf_path).getroot()
        for mesh in hand.findall("./asset/mesh"):
            mesh.set("file", str((hand_path.parent / mesh.get("file")).resolve()))
            assets.append(mesh)
        hand_body = hand.find("./worldbody/body")
        if hand_body is None:
            raise ValueError(f"Revo2 MJCF has no base body: {hand_path}")
        # G1 rubber-hand visual uses this origin. The +Z Revo2 palm axis is
        # provisionally aligned to the G1 wrist +X axis, with the thumb turned
        # away from the hip in the standing pose. Flange fit still needs CAD.
        hand_body.set("pos", f"0.0415 {0.003 if side == 'left' else -0.003} 0")
        hand_body.set("quat", "0 0.7071067811865476 0 0.7071067811865476")
        wrist = next((b for b in world.iter("body")
                      if b.get("name") == f"{side}_wrist_yaw_link"), None)
        if wrist is None:
            raise ValueError(f"G1 wrist missing: {side}")
        for geom in list(wrist.findall("geom")):
            if geom.get("mesh") == f"{side}_rubber_hand":
                wrist.remove(geom)
        for geom in hand_body.iter("geom"):
            visual = geom.attrib.pop("class", None) == "visual"
            geom.set("type", "mesh")
            geom.set("group", "2" if visual else "3")
            if visual:
                geom.set("contype", "0")
                geom.set("conaffinity", "0")
                geom.set("density", "0")
        wrist.append(hand_body)
        urdf_joints = {j.get("name"): j for j in urdf.findall("joint")}
        for joint in hand_body.iter("joint"):
            name = joint.get("name")
            joint_count += 1
            source = urdf_joints[name]
            mimic = source.find("mimic")
            if mimic is not None:
                ET.SubElement(equality, "joint", name=f"{name}_mimic",
                              joint1=name, joint2=mimic.get("joint"),
                              polycoef=f"{mimic.get('offset', '0')} {mimic.get('multiplier', '1')} 0 0 0")
            else:
                effort = float(source.find("limit").get("effort"))
                ET.SubElement(actuators, "position", name=name, joint=name,
                              kp="5", ctrlrange=joint.get("range"),
                              ctrllimited="true", forcerange=f"{-effort:g} {effort:g}",
                              forcelimited="true")
    return joint_count


def _insert_hand_positions(world, original_joints, qpos):
    """Preserve a floating base and scalar body joints when attaching the hands."""
    values = qpos.split()
    joints = [j for j in world.iter("joint") if j.get("type") != "free"]
    if len(values) != 7 + sum(j in original_joints for j in joints):
        raise ValueError("Unexpected G1 keyframe layout")
    angles = iter(values[7:])
    return " ".join(values[:7] + [next(angles) if j in original_joints else "0" for j in joints])


def compose_xml(g1_xml: Path, fridge_xml: Path = FRIDGE,
                revo2_mjcf_dir: Path | None = None,
                body_torque: bool = False,
                all_torque: bool = False) -> str:
    robot = ET.parse(g1_xml).getroot()
    fridge = ET.parse(fridge_xml).getroot()
    compiler = robot.find("compiler")
    if compiler is None:
        compiler = ET.SubElement(robot, "compiler")
    compiler.set("meshdir", str((g1_xml.parent / compiler.get("meshdir", "")).resolve()))
    world = robot.find("worldbody")
    if world is None:
        raise ValueError("G1 MJCF has no worldbody")
    assets = robot.find("asset")
    if assets is None:
        assets = ET.SubElement(robot, "asset")
    original_joints = set(world.iter("joint"))
    hand_joints = _attach_revo2(robot, g1_xml, revo2_mjcf_dir) if revo2_mjcf_dir else 0
    if hand_joints:
        # Tree order places the left fingers between the arms, unlike actuator order.
        for key in robot.findall("./keyframe/key[@qpos]"):
            key.set("qpos", _insert_hand_positions(world, original_joints, key.get("qpos")))
    if body_torque or all_torque:
        # HoloDeploy commands PD torque targets for the 29 body joints.
        actuator = robot.find("actuator")
        body_positions = [node for node in actuator if node.tag == "position"
                          and node.get("class") == "g1"]
        if len(body_positions) != 29:
            raise ValueError("expected 29 Menagerie G1 body position actuators")
        for node in body_positions:
            node.tag = "motor"
            node.attrib.pop("class", None)
            node.set("ctrlrange", node.get("forcerange"))
            node.set("ctrllimited", "true")
        if all_torque:
            for node in actuator:
                if node.tag != "position":
                    continue
                node.tag = "motor"
                node.attrib.pop("kp", None)
                node.attrib.pop("ctrlrange", None)
                node.attrib.pop("ctrllimited", None)
                node.set("ctrlrange", node.get("forcerange"))
                node.set("ctrllimited", "true")
    ET.SubElement(assets, "texture", name="fetch_coke_tiles", type="2d", builtin="checker",
                  width="128", height="128", rgb1="0.27 0.31 0.36", rgb2="0.38 0.43 0.48")
    ET.SubElement(assets, "material", name="fetch_coke_floor_material", texture="fetch_coke_tiles",
                  texrepeat="5 5", texuniform="true")
    ET.SubElement(world, "geom", name="fetch_coke_floor", type="plane", size="0 0 0.05",
                  friction="1 0.005 0.0001", material="fetch_coke_floor_material")
    ET.SubElement(world, "light", name="fetch_coke_light", pos="0 -2 4", dir="0 0 -1",
                  directional="true")
    for body in fridge.find("worldbody"):
        world.append(body)
    # G1's standing keyframe predates the added hinge and can freejoint.
    for key in robot.findall("./keyframe/key"):
        if key.get("qpos") is not None:
            key.set("qpos", key.get("qpos") + " 0 1.45 0 0.933 1 0 0 0")
    return ET.tostring(robot, encoding="unicode")


def load_model(g1_xml: Path, fridge_xml: Path = FRIDGE,
               revo2_mjcf_dir: Path | None = None,
               body_torque: bool = False,
               all_torque: bool = False):
    import mujoco

    return mujoco.MjModel.from_xml_string(
        compose_xml(g1_xml, fridge_xml, revo2_mjcf_dir, body_torque, all_torque))
