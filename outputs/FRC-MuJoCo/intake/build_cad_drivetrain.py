"""Put the intake CAD gears, pulleys, and sprockets on their shafts."""
from pathlib import Path
from xml.etree import ElementTree as E
import mujoco as j
import numpy as np

folder = Path(__file__).resolve().parent
source = folder / "Intake-compliant-wheels.xml"
tree = E.parse(source)
root = tree.getroot()
root.set("model", "Intake - CAD drivetrain on rotating shafts")
reference = j.MjModel.from_xml_path(str(source))
rest = j.MjData(reference)
j.mj_forward(reference, rest)
fixture = root.find(".//body[@name='fixed_side_assemblies']")
intake = fixture.find("body[@name='deploying_intake']")
equality = root.find("equality")
bodies = {body.get("name"): body for body in root.iter("body")}
parents = {node: body for body in root.iter("body") for node in body.findall("geom")}
cad = {int(geom.get("name").split("_", 2)[1]): geom for geom in parents if geom.get("name","").startswith("cad_")}
world_origins = {name: rest.body(name).xpos.copy() for name in bodies}


def text(values):
    return " ".join(f"{value:.10g}" for value in values)


def mount(serial, target, color):
    geom = cad[serial]
    old = parents[geom]
    position = np.fromstring(geom.get("pos","0 0 0"), sep=" ")
    position += world_origins[old.get("name")] - world_origins[target]
    old.remove(geom)
    bodies[target].append(geom)
    geom.set("pos", text(position))
    geom.set("rgba", color)
    parents[geom] = bodies[target]


def shaft(name, parent, x, y, z):
    # The listed coordinates are CAD-rest coordinates in the rendered model.
    origin = np.array([x, y, z])
    body = E.SubElement(bodies[parent], "body", name=name, pos=text(origin-world_origins[parent]))
    E.SubElement(body, "joint", name=name, type="hinge", axis="1 0 0", armature=".00002")
    E.SubElement(body, "inertial", pos="0 0 0", mass=".03", diaginertia=".00002 .000015 .000015")
    bodies[name], world_origins[name] = body, origin


def gears(name, driven, driver, ratio):
    E.SubElement(equality, "joint", name=name, joint1=driven, joint2=driver,
                 polycoef=f"0 {ratio:.12g} 0 0 0", solref=".004 1")


steel = ".66 .72 .78 1"
pulley = ".27 .32 .40 1"
sprocket = ".48 .55 .63 1"
# Install the actual CAD pinion on the modeled Kraken shaft on the chassis.
motor = bodies["kraken_rotor"]
intake.remove(motor)
fixture.append(motor)
new_origin = np.array([-.0296,.1308,.199])
motor.set("pos", text(new_origin - world_origins["fixed_side_assemblies"]))
world_origins["kraken_rotor"] = new_origin
motor.find("joint").set("axis", "-1 0 0")
mount(268, "kraken_rotor", steel)

shaft("roller_drive_gearshaft", "fixed_side_assemblies", -.0318,.0918,.2022)
shaft("intake_transfer_pulley", "deploying_intake", -.0413,.0016,.202204252)
shaft("front_gear_intermediate", "deploying_intake", -.7859,-.3255,.1554)
for serial, name, color in [
    (230,"roller_drive_gearshaft",steel),(255,"roller_drive_gearshaft",pulley),
    (264,"roller_drive_gearshaft",steel),(137,"intake_transfer_pulley",pulley),
    (4,"front_gear_intermediate",pulley),(96,"front_gear_intermediate",steel),
    (48,"roller_1",pulley),(77,"roller_2",pulley),(333,"roller_2",pulley),
    (19,"roller_3",pulley),(67,"roller_3",pulley),(32,"roller_4",pulley),
    (91,"roller_4",steel),(59,"roller_5",pulley),
    (251,"deploying_intake",steel),(259,"deploying_intake",steel),
    (343,"deploying_intake",sprocket),(6,"deploying_intake",sprocket),
]:
    mount(serial,name,color)

# Route roller torque through the CAD pinion/gear pair, the pivot pulley,
# and the reversing front gears rather than through a single hidden reduction.
for edge in list(equality):
    equality.remove(edge)
gears("motor_16t_to_46t_gear", "roller_drive_gearshaft", "kraken_shaft", 16/46)
gears("24t_transfer_belt", "intake_transfer_pulley", "roller_drive_gearshaft", 1)
gears("transfer_to_roller_4", "roller_4", "intake_transfer_pulley", 1)
for i in range(1, 4):
    gears(f"roller_{i}_belt", f"roller_{i}", "roller_4", 1)
gears("front_bottom_gear_pair", "front_gear_intermediate", "roller_4", -1)
gears("front_bottom_belt", "roller_5", "front_gear_intermediate", 1)

# Display the CAD pivot pinions and sprocket shafts at their correct speeds.
# The pivot actuators use the full CAD reduction: one 5:1 planetary per motor, 24:46 gears, 16:34 chain.
for side, x, motor_gear, output_gear, chain_sprocket, hex_shaft in [
    ("left", -.045, 379, 262, 270, 235),
    ("right", -.776, 380, 227, 229, 234),
]:
    pinion, driving = f"{side}_pivot_pinion", f"{side}_pivot_chainshaft"
    shaft(pinion, "fixed_side_assemblies", x,.1152,.1355)
    shaft(driving, "fixed_side_assemblies", x,.0708,.1355)
    mount(motor_gear,pinion,steel)
    mount(output_gear,driving,steel)
    mount(chain_sprocket,driving,sprocket)
    mount(hex_shaft,driving,steel)
    gears(f"{side}_pivot_chain_display",driving,"CAD_deployment_pivot",34/16)
    gears(f"{side}_pivot_pinion_display",pinion,driving,-46/24)

E.indent(tree)
out = folder / "Intake-CAD-drivetrain.xml"
tree.write(out, encoding="utf-8")
model = j.MjModel.from_xml_path(str(out))
data = j.MjData(model)
j.mj_forward(model,data)
for serial, geom in cad.items():
    name = geom.get("name")
    assert np.allclose(data.geom(name).xpos, rest.geom(name).xpos, atol=1e-7), name
data.ctrl[model.actuator("Rollers_Kraken_3_V").id] = 6
for _ in range(1800):
    j.mj_step(model,data)
assert not any(w.number for w in data.warning)
v=lambda name: float(data.joint(name).qvel[0])
assert abs(v("roller_4"))>10 and abs(v("roller_4") + v("roller_5"))<.03
assert abs(v("roller_drive_gearshaft")/v("kraken_shaft") - 16/46)<.002
assert data.body("foam_piece").xpos[1] > .1
print(f"Real gear and pulley meshes retain their CAD-rest poses. Powered R4/R5: {v('roller_4'):.1f}, {v('roller_5'):.1f} rad/s. Foam passed.")
