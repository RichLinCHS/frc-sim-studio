"""Render measured foam indentation without changing its collision body."""
import argparse
from pathlib import Path
import threading
import time
from xml.etree import ElementTree as ET

import mujoco
import numpy as np

FOLDER = Path(__file__).resolve().parent
MESH_NAME = "foam_visible_mesh"


def build_model(scene):
    tree = ET.parse(scene)
    root = tree.getroot()
    root.set("model", "Intake - visible foam compression")
    body = root.find("./worldbody/body[@name='foam_piece']")
    collision = body.find("geom")
    collision.set("rgba", "0 0 0 0")
    radius, half_length = map(float, collision.get("size").split())
    sides, segments = 64, 12
    vertices, faces = [], []
    for x in np.linspace(-half_length, half_length, segments + 1):
        for i in range(sides):
            angle = 2 * np.pi * i / sides
            vertices.append((x, radius * np.cos(angle), radius * np.sin(angle)))
    for ring in range(segments):
        for i in range(sides):
            a, b = ring * sides + i, ring * sides + (i + 1) % sides
            faces.extend(((a, b, a + sides), (b, b + sides, a + sides)))
    for ring, x, orientation in [(0, -half_length, -1), (segments, half_length, 1)]:
        center = len(vertices)
        vertices.append((x, 0, 0))
        for i in range(sides):
            a, b = ring * sides + i, ring * sides + (i + 1) % sides
            faces.append((center, a, b) if orientation > 0 else (center, b, a))
    ET.SubElement(root.find("asset"), "mesh", name=MESH_NAME,
                  vertex=" ".join(map(str, np.ravel(vertices))),
                  face=" ".join(map(str, np.ravel(faces))))
    ET.SubElement(body, "geom", name="foam_visible", type="mesh", mesh=MESH_NAME,
                  rgba=".96 .39 .06 1", contype="0", conaffinity="0", density="0")
    assets = {mesh.get("file"): (scene.parent / mesh.get("file")).read_bytes()
              for mesh in root.findall("./asset/mesh[@file]")}
    model = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"), assets=assets)
    return model, radius


class FoamDisplay:
    def __init__(self, model, radius):
        self.model = model
        self.radius = radius
        self.mesh = model.mesh(MESH_NAME).id
        offset = model.mesh_vertadr[self.mesh]
        self.vertices = model.mesh_vert[offset:offset + model.mesh_vertnum[self.mesh]]
        self.rest = self.vertices.copy()
        self.visual = model.geom("foam_visible").id
        self.collision = model.geom("foam_cylinder").id
        self.rollers = {model.body(f"roller_{i}").id for i in range(1, 6)}
        self.axis = np.empty(3)
        mujoco.mju_rotVecQuat(self.axis, np.array([1., 0., 0.]),
                            model.mesh_quat[self.mesh] * np.array([1., -1., -1., -1.]))

    def update(self, data):
        delta = np.zeros_like(self.rest)
        rotation = data.geom_xmat[self.visual].reshape(3, 3)
        for contact in data.contact:
            first, second = contact.geom
            if self.collision not in (first, second) or contact.dist >= 0:
                continue
            other = second if first == self.collision else first
            if self.model.geom_bodyid[other] not in self.rollers:
                continue
            outward = contact.frame[:3] * (1 if first == self.collision else -1)
            normal = rotation.T @ outward
            normal -= self.axis * np.dot(normal, self.axis)
            length = np.linalg.norm(normal)
            if length < .1:
                continue
            normal /= length
            local = rotation.T @ (contact.pos - data.geom_xpos[self.visual])
            radial_weight = np.clip((self.rest @ normal / self.radius - .35) / .65, 0, 1) ** 2
            axial_weight = np.exp(-.5 * (((self.rest - local) @ self.axis) / .065) ** 2)
            depth = min(.022, -contact.dist)
            delta -= (depth * radial_weight * axial_weight)[:, None] * normal
        magnitude = np.linalg.norm(delta, axis=1)
        delta *= np.minimum(1, .025 / np.maximum(magnitude, 1e-9))[:, None]
        self.vertices[:] = self.rest + delta
        return float(np.max(np.linalg.norm(delta, axis=1)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--scene", type=Path, default=FOLDER / "Intake-compliant-wheels.xml")
    parser.add_argument("--voltage", type=float, default=6)
    args = parser.parse_args()
    model, radius = build_model(args.scene)
    data = mujoco.MjData(model)
    foam = FoamDisplay(model, radius)
    motor = model.actuator("Rollers_Kraken_3_V").id
    data.ctrl[motor] = args.voltage
    if args.check:
        peak = 0.
        for _ in range(3500):
            mujoco.mj_step(model, data)
            peak = max(peak, foam.update(data))
        assert .003 < peak <= .02501 and data.body("foam_piece").xpos[1] > .2
        assert not any(w.number for w in data.warning)
        print(f"Visible indentation reached {peak * 1000:.1f} mm; the foam passed through.")
        return

    from mujoco import viewer as viewer_api
    reset = threading.Event()

    def key_callback(key):
        if key in (ord("R"), ord("r")):
            reset.set()

    with viewer_api.launch_passive(model, data, key_callback=key_callback) as viewer:
        deadline = time.perf_counter()
        while viewer.is_running():
            now = time.perf_counter()
            deadline = max(deadline, now - .03)
            with viewer.lock():
                if reset.is_set():
                    mujoco.mj_resetData(model, data)
                    data.ctrl[motor] = args.voltage
                    reset.clear()
                while deadline <= now:
                    mujoco.mj_step(model, data)
                    deadline += model.opt.timestep
                foam.update(data)
            viewer.update_mesh(foam.mesh)
            viewer.sync()
            time.sleep(.008)


if __name__ == "__main__":
    main()
