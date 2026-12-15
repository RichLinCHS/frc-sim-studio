"""Model packaging, editing, and headless physics checks for FRC Sim Studio."""
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZIP_DEFLATED, ZipFile
import math
import re
import shutil
import sys

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "FRC-MuJoCo/intake"))
from reduce import DEFAULT_TARGET, MAX_FACES, binary_face_count, reduce_bytes, reduce_file
INTAKE = HERE.parent / "FRC-MuJoCo/intake/Intake-CAD-drivetrain.xml"
PRESETS = {"Bunnybots intake": INTAKE, "Single roller": HERE / "starter.xml"}
KT = 7.09 / 366
INCH = .0254


def package_scene(source, folder):
    """Stage local MJCF and all referenced XML/asset files in a self-contained directory."""
    source = Path(source).resolve(strict=True)
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    root = ET.parse(source).getroot()
    includes = {}
    copied = {}
    paths = {"mesh": source.parent, "texture": source.parent}
    for compiler in root.iter("compiler"):
        for kind in paths:
            path = compiler.get(kind + "dir") or compiler.get("assetdir") or ""
            paths[kind] = source.parent / path

    def visit(element, origin):
        for node in element.iter():
            if node.tag == "compiler":
                for kind in ("meshdir", "texturedir", "assetdir"):
                    node.attrib.pop(kind, None)
            filename = node.get("file")
            if not filename:
                continue
            if node.tag == "include":
                original = (origin / filename).resolve()
                if original not in includes:
                    relative = f"include-{len(includes) + 1}.xml"
                    includes[original] = relative
                    content = ET.parse(original)
                    compiler = content.find("compiler")
                    if compiler is not None:
                        for kind in paths:
                            value = compiler.get(kind + "dir") or compiler.get("assetdir")
                            if value:
                                paths[kind] = original.parent / value
                    visit(content.getroot(), original.parent)
                    content.write(folder / relative, encoding="utf-8")
                node.set("file", includes[original])
                continue
            if node.tag not in {"mesh", "texture", "hfield", "skin"}:
                raise ValueError(f"External {node.tag} files are not supported by this packager")
            candidates = [origin / filename, paths.get(node.tag, paths["mesh"]) / filename,
                          source.parent / filename]
            original = next((candidate.resolve() for candidate in candidates if candidate.is_file()), None)
            if original is None:
                raise FileNotFoundError(filename)
            if original not in copied:
                relative = f"assets/{len(copied) + 1:03d}-{original.name}"
                (folder / "assets").mkdir(exist_ok=True)
                shutil.copyfile(original, folder / relative)
                copied[original] = relative
            if node.get("name") is None and node.tag in {"mesh", "texture", "hfield", "skin"}:
                node.set("name", Path(filename).stem)
            node.set("file", copied[original])

    visit(root, source.parent)
    scene = folder / "scene.xml"
    ET.ElementTree(root).write(scene, encoding="utf-8")
    return scene


def settings(scene):
    root = ET.parse(scene).getroot()
    foam = root.find(".//geom[@name='foam_cylinder']")
    if foam is None:
        return None
    radius, half_length = map(float, foam.get("size").split())
    drive = root.find("./equality/joint[@joint2='kraken_shaft']")
    voltage = root.find("./actuator/general[@name='Rollers_Kraken_3_V']")
    return {
        "Diameter (in)": 2 * radius / INCH,
        "Length (in)": 2 * half_length / INCH,
        "Foam mass (kg)": float(foam.get("mass")),
        "Motor limit (A)": float(voltage.get("forcerange").split()[1]) / KT,
        "Motor reduction": abs(1 / float(drive.get("polycoef").split()[1])) if drive is not None else 1,
    }


def configure(source, dest, values):
    tree = ET.parse(source)
    if values:
        if not all(math.isfinite(v) and v > 0 for v in values.values()):
            raise ValueError("Use positive, finite values for all settings.")
        if values["Motor limit (A)"] > 366:
            raise ValueError("The current limit must be 366 A or less.")
        diameter, length, mass, amps, reduction = values.values()
        foam = tree.find(".//geom[@name='foam_cylinder']")
        body = tree.find(".//body[@name='foam_piece']")
        shaft = tree.find("./equality/joint[@joint2='kraken_shaft']")
        if shaft is None and not math.isclose(reduction, 1):
            raise ValueError("The single roller starter is direct-drive. Keep its reduction at 1.")
        old_radius = float(foam.get("size").split()[0])
        radius = diameter * INCH / 2
        foam.set("size", f"{radius:.12g} {length * INCH / 2:.12g}")
        foam.set("mass", f"{mass:.12g}")
        x, y, z = map(float, body.get("pos").split())
        body.set("pos", f"{x:.12g} {y-radius+old_radius:.12g} {z+radius-old_radius:.12g}")
        motor = tree.find("./actuator/general[@name='Rollers_Kraken_3_V']")
        motor.set("forcerange", f"{-amps*KT:.12g} {amps*KT:.12g}")
        if shaft is not None:
            sign = math.copysign(1, float(shaft.get("polycoef").split()[1]))
            shaft.set("polycoef", f"0 {sign/reduction:.12g} 0 0 0")
    tree.write(dest, encoding="utf-8")
    return dest


def run_check(scene, test_voltage, drive="Rollers_Kraken_3_V", torque_constant=KT):
    model = mujoco.MjModel.from_xml_path(str(scene))
    data = mujoco.MjData(model)
    actuator = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, drive)
    foam = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "foam_piece")
    peak = rpm = contacts = 0.
    mujoco.mj_forward(model, data)
    start = data.xpos[foam].copy() if foam >= 0 else None
    if actuator >= 0:
        if model.actuator_ctrllimited[actuator] and not (model.actuator_ctrlrange[actuator, 0] <= test_voltage <= model.actuator_ctrlrange[actuator, 1]):
            raise ValueError(f"Voltage exceeds the control range for {drive}.")
        data.ctrl[actuator] = test_voltage
    for _ in range(math.ceil(3.5 / model.opt.timestep)):
        mujoco.mj_step(model, data)
        contacts = max(contacts, data.ncon)
        if actuator >= 0:
            peak = max(peak, abs(data.actuator_force[actuator]))
            rpm = max(rpm, abs(data.actuator_velocity[actuator]) * 60 / math.tau)
    warnings = sum(w.number for w in data.warning)
    if not np.isfinite(data.qpos).all() or warnings:
        raise ValueError(f"MuJoCo reported {warnings} simulation warnings. Review loose bodies and collisions.")
    result = [f"{model.nbody - 1} bodies, {model.njnt} joints, {model.nu} controls, {model.neq} constraints.",
              f"3.5 seconds simulated. Maximum simultaneous contacts: {int(contacts)}."]
    if actuator >= 0:
        current = f", {peak/torque_constant:.1f} A estimated" if torque_constant else ""
        result.append(f"Peak {drive}: {peak:.3f} N·m{current}, {rpm:,.0f} RPM.")
    if foam >= 0:
        end = data.body(foam).xpos
        result.append(f"Foam travel: {(end[1]-start[1])*1000:,.0f} mm along the intake direction.")
    return "\n".join(result)


def save_project(scene, destination):
    folder = scene.parent
    with ZipFile(destination, "w", ZIP_DEFLATED) as bundle:
        for item in sorted(folder.rglob("*")):
            if item.is_file() and (item == scene or item.name.startswith("include-") or "assets" in item.relative_to(folder).parts):
                name = "scene.xml" if item == scene else item.relative_to(folder).as_posix()
                bundle.write(item, name)
        bundle.writestr("README.txt", "Extract this ZIP and open scene.xml in MuJoCo 4.1.0.\n")




def editable_bodies(scene):
    """Return fixed and floating CAD bodies eligible for a first joint."""
    documents = [scene, *sorted(scene.parent.glob("include-*.xml"))]
    items = {}
    for path in documents:
        for body in ET.parse(path).iter("body"):
            name = body.get("name")
            if name and not body.findall("joint"):
                items[name] = path
    return items


def set_body_joint(scene, name, kind, axis, anchor, motor_limit):
    documents = editable_bodies(scene)
    if name not in documents:
        raise ValueError("Select a fixed or free body from the list.")
    path = documents[name]
    body_tree = ET.parse(path)
    root = body_tree.getroot()
    body = next(part for part in root.iter("body") if part.get("name") == name)
    free = body.find("freejoint")
    if free is not None:
        body.remove(free)
    if kind != "fixed":
        if not all(math.isfinite(v) for v in (*axis, *anchor, motor_limit)) or np.linalg.norm(axis) < 1e-9 or motor_limit < 0:
            raise ValueError("Provide a nonzero axis, finite anchor, and nonnegative drive limit.")
        joint_name = "studio_" + name
        ET.SubElement(body, "joint", name=joint_name, type=kind,
                      pos=" ".join(map(str, anchor)), axis=" ".join(map(str, axis)),
                      damping=".0001", frictionloss=".02")
        if motor_limit:
            actuators = root.find("actuator")
            if actuators is None:
                actuators = ET.SubElement(root, "actuator")
            ET.SubElement(actuators, "motor", name=joint_name + "_drive", joint=joint_name,
                          ctrllimited="true", ctrlrange=f"{-motor_limit} {motor_limit}")
    previous = path.read_bytes()
    try:
        body_tree.write(path, encoding="utf-8")
        mujoco.MjModel.from_xml_path(str(scene))
    except (OSError, ValueError):
        path.write_bytes(previous)
        raise

def import_model(source, folder):
    """Convert a URDF with authored joints, or make a rigid-body scene from one mesh."""
    source = Path(source).resolve()
    folder = Path(folder).resolve()
    folder.mkdir(parents=True, exist_ok=True)
    if source.suffix.lower() == ".urdf":
        authored = ET.parse(source)
        extension = authored.find("mujoco")
        if extension is None:
            extension = ET.SubElement(authored.getroot(), "mujoco")
        compiler = extension.find("compiler")
        if compiler is None:
            compiler = ET.SubElement(extension, "compiler")
        compiler.set("discardvisual", "false")
        compiler.set("strippath", "false")
        for mesh in authored.iter("mesh"):
            filename = mesh.get("filename", "")
            if "://" in filename:
                raise ValueError("Resolve URDF package:// meshes to local file paths before importing.")
            mesh.set("filename", str((source.parent / filename).resolve()))
        spec = mujoco.MjSpec.from_string(ET.tostring(authored.getroot(), encoding="unicode"))
        raw = folder / "normalized.xml"
        raw.write_text(spec.to_xml(), encoding="utf-8")
        return package_scene(raw, folder)
    if source.suffix.lower() in {".stl", ".obj"}:
        if source.suffix.lower() == ".stl":
            content = source.read_bytes()
            count = binary_face_count(content)
            if count is None or count > MAX_FACES:
                data, _ = reduce_bytes(content)
                source = folder / (source.stem + "-reduced.stl")
                source.write_bytes(data)
        scene = ET.Element("mujoco", model=source.stem)
        asset = ET.SubElement(scene, "asset")
        ET.SubElement(asset, "mesh", name="part", file=str(source))
        world = ET.SubElement(scene, "worldbody")
        body = ET.SubElement(world, "body", name="imported_part")
        ET.SubElement(body, "geom", type="mesh", mesh="part", mass="1",
                      contype="0", conaffinity="0")
        raw = folder / "mesh-import.xml"
        ET.ElementTree(scene).write(raw, encoding="utf-8")
        return package_scene(raw, folder)
    return package_scene(source, folder)


def hinge_names(scene):
    model = mujoco.MjModel.from_xml_path(str(scene))
    return [model.joint(n).name for n in range(model.njnt)
            if model.jnt_type[n] == mujoco.mjtJoint.mjJNT_HINGE and model.joint(n).name]


def add_motor_drive(scene, label, shaft, reduction, motor_specs, followers):
    """Drive a hinge through a motor reduction and optionally couple other hinges."""
    hinges = hinge_names(scene)
    if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", label):
        raise ValueError("Use a drive name with letters, numbers, and underscores.")
    if shaft not in hinges:
        raise ValueError("Select a source hinge.")
    if shaft in followers or any(name not in hinges for name in followers):
        raise ValueError("Each driven joint must be a different hinge.")
    voltage, rpm, stall_torque, stall_current, free_current, limit = motor_specs
    if (not all(math.isfinite(value) and value > 0 for value in (reduction, voltage, rpm, stall_torque, stall_current, limit))
            or not math.isfinite(free_current) or not 0 <= free_current < stall_current or limit > stall_current
            or any(not math.isfinite(value) or not value for value in followers.values())):
        raise ValueError("Check the motor ratings, current limit, and nonzero gear ratios.")
    tree = ET.parse(scene)
    root = tree.getroot()
    documents = [root, *(ET.parse(path).getroot() for path in scene.parent.glob("include-*.xml"))]
    for document in documents:
        if any(actuator.get("name") == label for actuator in document.findall("./actuator/*")):
            raise ValueError("That motor name already exists.")
        owned = {joint.get("joint1") for joint in document.findall("./equality/joint")}
        if owned.intersection(followers):
            raise ValueError("A driven joint already has a gear constraint. Select a joint without an existing constraint.")
    actuators = root.find("actuator")
    if actuators is None:
        actuators = ET.SubElement(root, "actuator")
    resistance = voltage / stall_current
    kt = stall_torque / stall_current
    ke = (voltage - free_current * resistance) / (rpm * math.tau / 60)
    gain = kt / resistance
    ET.SubElement(actuators, "general", name=label, joint=shaft, gear=f"{reduction:.12g}",
                  gaintype="fixed", gainprm=f"{gain:.12g}", biastype="affine",
                  biasprm=f"0 0 {-gain*ke:.12g}", ctrllimited="true",
                  ctrlrange=f"{-voltage:.12g} {voltage:.12g}", forcelimited="true",
                  forcerange=f"{-limit*kt:.12g} {limit*kt:.12g}")
    if followers:
        eq = root.find("equality")
        if eq is None:
            eq = ET.SubElement(root, "equality")
        for name, ratio in followers.items():
            ET.SubElement(eq, "joint", name=f"{label}_to_{name}", joint1=name,
                          joint2=shaft, polycoef=f"0 {ratio:.12g} 0 0 0", solref=".004 1")
    previous = scene.read_bytes()
    try:
        tree.write(scene, encoding="utf-8")
        model = mujoco.MjModel.from_xml_path(str(scene))
    except (OSError, ValueError):
        scene.write_bytes(previous)
        raise
    return model.actuator(label).id






def transmission_rows(scene):
    paths = [scene, *sorted(scene.parent.glob("include-*.xml"))]
    for path in paths:
        for joint in ET.parse(path).findall("./equality/joint"):
            if joint.get("joint2"):
                coef = [float(value) for value in joint.get("polycoef", "0 1 0 0 0").split()]
                if len(coef) == 5 and coef[0] == 0 and not any(coef[2:]):
                    yield {"name": joint.get("name", ""), "source": joint.get("joint2"),
                           "target": joint.get("joint1"), "ratio": coef[1], "editable": path == scene}


def add_transmission(scene, kind, source, target, driver_teeth=None, driven_teeth=None,
                     direct_ratio=None, reverse=False, replace=None):
    """Connect two hinges with one ideal transmission stage."""
    if kind not in {"gear", "belt", "chain"}:
        raise ValueError("Choose gear, belt, or chain.")
    hinges = set(hinge_names(scene))
    if source == target or source not in hinges or target not in hinges:
        raise ValueError("Select two different hinge joints.")
    if direct_ratio is None:
        if any(type(value) is not int or value <= 0 for value in (driver_teeth, driven_teeth)):
            raise ValueError("Tooth counts must be positive whole numbers.")
        ratio = driver_teeth / driven_teeth
    else:
        ratio = float(direct_ratio)
        if not math.isfinite(ratio) or not 0 < ratio <= 1000:
            raise ValueError("Enter a positive driven-to-driver ratio from 0 to 1000.")
    if not .001 <= ratio <= 1000:
        raise ValueError("The resulting ratio must be between 0.001 and 1000.")
    if reverse:
        ratio = -ratio

    tree = ET.parse(scene)
    root = tree.getroot()
    equality = root.find("equality")
    existing = [edge for edge in root.findall("./equality/joint") if replace and edge.get("name") == replace]
    if replace and len(existing) != 1:
        raise ValueError("The selected stage cannot be edited from this scene.")
    # Treat all existing joint coupling equations as dependencies, including polynomials.
    dependencies = {}
    for path in (scene, *sorted(scene.parent.glob("include-*.xml"))):
        for edge in ET.parse(path).findall("./equality/joint"):
            if path == scene and replace and edge.get("name") == replace:
                continue
            dependencies.setdefault(edge.get("joint1"), set()).add(edge.get("joint2"))
    if target in dependencies:
        raise ValueError(f"{target} already has a transmission or joint constraint.")
    seen = set()
    pending = [source]
    while pending:
        current = pending.pop()
        if current == target:
            raise ValueError("This connection would create a loop between the shafts.")
        if current not in seen:
            seen.add(current)
            pending.extend(dependencies.get(current, set()))

    if equality is None:
        equality = ET.SubElement(root, "equality")
    for edge in existing:
        equality.remove(edge)
    name = f"studio_{kind}_{source}_to_{target}"
    ET.SubElement(equality, "joint", name=name, joint1=target, joint2=source,
                  polycoef=f"0 {ratio:.12g} 0 0 0", solref=".004 1")
    previous = scene.read_bytes()
    try:
        tree.write(scene, encoding="utf-8")
        mujoco.MjModel.from_xml_path(str(scene))
    except (OSError, ValueError):
        scene.write_bytes(previous)
        raise
    return {"name": name, "source": source, "target": target, "ratio": ratio}
