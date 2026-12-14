"""Local browser front end for the FRC MuJoCo workspace."""
from concurrent.futures import ThreadPoolExecutor
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from io import BytesIO
from pathlib import Path
from urllib.parse import urlsplit
from xml.etree import ElementTree as ET
from zipfile import ZipFile
import json
import math
import os
import shutil
import struct
import sys
import tempfile
import time
import webbrowser
import zlib

import mujoco
import numpy as np

from project import (HERE, KT, PRESETS, add_motor_drive, add_transmission, import_model,
                     save_project, set_body_joint, transmission_rows, reduce_bytes)

WEB = HERE / "web"
SCRATCH = HERE.parent.parent / "work"
FOAM_VIEWER = HERE.parent / "FRC-MuJoCo/intake"
sys.path.insert(0, str(FOAM_VIEWER))
from visible_foam import FoamDisplay, build_model
from torque_test import torque_test

MAX_UPLOAD = 120 * 1024 * 1024
FRAME_WIDTH, FRAME_HEIGHT = 640, 480
ROLLER_LABELS = ("Top roller", "Upper-middle roller", "Center roller",
                 "Lower large roller", "Front-bottom roller")


def png(rgb):
    height, width = rgb.shape[:2]

    def chunk(kind, data):
        return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))

    pixels = b"".join(b"\0" + row.tobytes() for row in rgb)
    header = struct.pack(">IIBBBBB", width, height, 8, 2, 0, 0, 0)
    return b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", header) + chunk(b"IDAT", zlib.compress(pixels, 1)) + chunk(b"IEND", b"")


def read_project(filename, content, folder):
    if Path(filename).name != filename or not filename:
        raise ValueError("Invalid filename.")
    incoming = folder / "incoming"
    incoming.mkdir()
    path = incoming / filename
    if path.suffix.lower() == ".zip":
        with ZipFile(BytesIO(content)) as archive:
            entries = archive.infolist()
            if sum(entry.file_size for entry in entries) > MAX_UPLOAD * 2 or len(entries) > 4000:
                raise ValueError("The expanded project is too large.")
            seen = set()
            for entry in entries:
                destination = incoming / entry.filename
                if (":" in entry.filename or "\\" in entry.filename
                        or not destination.resolve().is_relative_to(incoming.resolve())
                        or destination.resolve() in seen):
                    raise ValueError("The ZIP contains an invalid or duplicate path.")
                seen.add(destination.resolve())
                if entry.is_dir():
                    destination.mkdir(parents=True, exist_ok=True)
                else:
                    destination.parent.mkdir(parents=True, exist_ok=True)
                    with archive.open(entry) as source, destination.open("wb") as output:
                        shutil.copyfileobj(source, output)
        candidates = sorted(p for p in incoming.rglob("*") if p.suffix.lower() in {".xml", ".urdf"})
        preferred = [p for p in candidates if p.name in {"scene.xml", "Intake-compliant-wheels.xml"}]
        if len(preferred) == 1:
            path = preferred[0]
        elif len(candidates) == 1:
            path = candidates[0]
        else:
            raise ValueError("Use one URDF/XML entry point or name the main MJCF file scene.xml.")
    elif path.suffix.lower() in {".xml", ".urdf", ".obj", ".stl"}:
        path.write_bytes(content)
    else:
        raise ValueError("Choose a project ZIP, MJCF XML, URDF, OBJ, or STL.")
    for xml in incoming.rglob("*"):
        if xml.suffix.lower() not in {".xml", ".urdf"}:
            continue
        root = ET.parse(xml).getroot()
        for node in root.iter():
            if node.tag in {"plugin", "extension"}:
                raise ValueError("Browser imports support models without custom plugins.")
            for attr in ("file", "filename", "meshdir", "assetdir", "texturedir"):
                name = node.get(attr)
                if name and (":" in name or not (xml.parent / name).resolve().is_relative_to(incoming.resolve())):
                    raise ValueError("Keep model assets inside the uploaded project folder.")
    return path


class LocalSimulation:
    def __init__(self):
        SCRATCH.mkdir(exist_ok=True)
        self.work = Path(tempfile.mkdtemp(prefix="frc-browser-", dir=SCRATCH))
        self.running = False
        self.renderer = None
        self.load(PRESETS["Bunnybots intake"], "Bunnybots intake", True)

    def load(self, source, label, visible=False):
        folder = Path(tempfile.mkdtemp(prefix="model-", dir=self.work))
        path = import_model(source, folder)
        self.open_model(path, label, visible)

    def open_model(self, path, label, visible=False):
        if visible:
            model, radius = build_model(path)
            foam = FoamDisplay(model, radius)
        else:
            model = mujoco.MjModel.from_xml_path(str(path))
            foam = None
        if self.renderer is not None:
            self.renderer.close()
        self.renderer = None
        self.markers = []
        self.path, self.label = path, label
        self.transmissions = list(transmission_rows(path))
        self.model, self.foam = model, foam
        self.data = mujoco.MjData(model)
        self.camera = mujoco.MjvCamera()
        mujoco.mjv_defaultFreeCamera(model, self.camera)
        self.camera.azimuth = 128
        self.camera.elevation = -20
        if label == "Bunnybots intake":
            self.camera.lookat[:] = [-.41, -.15, .17]
            self.camera.distance = 1.65
        self.running = False
        self.tick = time.perf_counter()
        self.dispatched = 0.
        self.motor_constants = {"Rollers_Kraken_3_V": KT, "Pivot_Kraken_1_V": KT, "Pivot_Kraken_4_V": KT}
        mujoco.mj_forward(model, self.data)

    def state(self):
        model, data = self.model, self.data
        controls = []
        for index in range(model.nu):
            name = model.actuator(index).name or f"Control {index + 1}"
            lo, hi = model.actuator_ctrlrange[index] if model.actuator_ctrllimited[index] else (-12, 12)
            controls.append({"id": index, "name": name, "min": float(lo), "max": float(hi),
                             "value": float(data.ctrl[index]), "torque": float(data.actuator_force[index]),
                             "rpm": float(data.actuator_velocity[index] * 60 / math.tau),
                             "amps": float(data.actuator_force[index] / self.motor_constants[name])
                             if name in self.motor_constants else None})
        return {"title": self.label, "time": data.time, "running": self.running, "controls": controls,
                "bodies": model.nbody - 1, "joints": model.njnt, "hinges": [
                    model.joint(i).name for i in range(model.njnt)
                    if model.jnt_type[i] == mujoco.mjtJoint.mjJNT_HINGE and model.joint(i).name],
                "editable": [model.body(i).name for i in range(1, model.nbody) if model.body(i).name
                             and all(model.jnt_type[k] == mujoco.mjtJoint.mjJNT_FREE
                                     for k in range(model.body_jntadr[i], model.body_jntadr[i] + model.body_jntnum[i]))],
                "contacts": data.ncon, "warnings": sum(w.number for w in data.warning),
                "transmissions": self.transmissions, "markers": self.markers, "shaft_labels": self.shaft_labels()}

    def frame(self):
        now = time.perf_counter()
        elapsed = min(.13, max(0., now - self.tick))
        self.tick = now
        if self.running:
            self.dispatched += elapsed
            while self.dispatched >= self.model.opt.timestep:
                mujoco.mj_step(self.model, self.data)
                self.dispatched -= self.model.opt.timestep
        if self.renderer is None:
            self.renderer = mujoco.Renderer(self.model, width=FRAME_WIDTH, height=FRAME_HEIGHT)
        if self.foam:
            self.foam.update(self.data)
            mujoco.mjr_uploadMesh(self.model, self.renderer._mjr_context, self.foam.mesh)
        self.renderer.update_scene(self.data, camera=self.camera)
        self.markers = self.project_shafts()
        return png(self.renderer.render())

    def shaft_labels(self):
        names = {self.model.joint(i).name for i in range(self.model.njnt)}
        labels = {f"roller_{i}": f"R{i} · {description}" for i, description in enumerate(ROLLER_LABELS, 1)
                  if f"roller_{i}" in names}
        labels.update({name: label for name, label in {
            "kraken_shaft": "Kraken roller motor and pinion",
            "roller_drive_gearshaft": "46T gear and 24T pulley shaft",
            "intake_transfer_pulley": "Intake pivot transfer pulley",
            "front_gear_intermediate": "Front gear and pulley intermediate shaft",
            "left_pivot_pinion": "Left pivot gearbox pinion",
            "right_pivot_pinion": "Right pivot gearbox pinion",
            "left_pivot_chainshaft": "Left pivot chain sprocket shaft",
            "right_pivot_chainshaft": "Right pivot chain sprocket shaft",
            "CAD_deployment_pivot": "Intake deployment pivot",
            "roller_shaft": "R1 · Roller shaft",
        }.items() if name in names})
        return labels

    def project_shafts(self):
        model, data = self.model, self.data
        camera_a, camera_b = self.renderer.scene.camera
        eye = (camera_a.pos + camera_b.pos) / 2
        right = np.cross(camera_a.forward, camera_a.up)
        half_height = (camera_a.frustum_top - camera_a.frustum_bottom) / 2
        half_width = half_height * FRAME_WIDTH / FRAME_HEIGHT
        labels = self.shaft_labels()
        roller_joints = [f"roller_{i}" for i in range(1, 6)] + ["roller_shaft"]
        named_rollers = any(name in labels for name in roller_joints)
        markers = []
        for joint_id in range(model.njnt):
            joint = model.joint(joint_id)
            if not joint.name or model.jnt_type[joint_id] != mujoco.mjtJoint.mjJNT_HINGE:
                continue
            drive = named_rollers and joint.name not in roller_joints
            delta = data.xanchor[joint_id] - eye
            depth = np.dot(delta, camera_a.forward)
            if depth <= camera_a.frustum_near:
                continue
            scale = 1 if camera_a.orthographic else camera_a.frustum_near / depth
            x = .5 + .5 * (scale * np.dot(delta, right) - camera_a.frustum_center) / half_width
            y = .5 - .5 * (scale * np.dot(delta, camera_a.up) -
                           (camera_a.frustum_top + camera_a.frustum_bottom) / 2) / half_height
            if .025 <= x <= .975 and .025 <= y <= .975:
                caption = labels.get(joint.name, joint.name)
                short = caption.split(" · ", 1)[0] if named_rollers and not drive else f"J{joint_id + 1}"
                markers.append({"name": joint.name, "short": short, "label": caption,
                                "x": float(x), "y": float(y), "drive": drive})
        return markers

    def action(self, payload):
        mode = payload.get("action")
        if mode == "run":
            self.running = True
            self.tick = time.perf_counter()
        elif mode == "pause":
            self.running = False
        elif mode in {"reset", "replay"}:
            controls = self.data.ctrl.copy()
            mujoco.mj_resetData(self.model, self.data)
            if mode == "replay":
                name = "Rollers_Kraken_3_V"
                idx = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
                if idx >= 0:
                    controls[idx] = 6
                self.data.ctrl[:] = controls
                self.running = True
            else:
                self.running = False
            self.dispatched = 0.
            self.tick = time.perf_counter()
            mujoco.mj_forward(self.model, self.data)
        elif mode == "control":
            index, value = int(payload["id"]), float(payload["value"])
            if not 0 <= index < self.model.nu or not math.isfinite(value):
                raise ValueError("Invalid control value.")
            if self.model.actuator_ctrllimited[index]:
                lo, hi = self.model.actuator_ctrlrange[index]
                if not lo <= value <= hi:
                    raise ValueError("Control is outside its allowed range.")
            self.data.ctrl[index] = value
        elif mode == "orbit":
            dx = float(payload.get("dx", 0))
            dy = float(payload.get("dy", 0))
            zoom = float(payload.get("zoom", 0))
            self.camera.azimuth = (self.camera.azimuth + dx) % 360
            self.camera.elevation = min(89, max(-89, self.camera.elevation + dy))
            self.camera.distance *= math.exp(min(.5, max(-.5, zoom)))
            self.camera.distance = min(20, max(.1, self.camera.distance))
        elif mode == "preset":
            key = payload["name"]
            if key not in PRESETS:
                raise ValueError("Unknown preset.")
            self.load(PRESETS[key], key, key == "Bunnybots intake")
        elif mode == "joint":
            set_body_joint(self.path, payload["body"], payload["kind"],
                           [float(v) for v in payload["axis"]], [float(v) for v in payload["anchor"]], 0)
            self.reload()
        elif mode == "transmission":
            add_transmission(self.path, payload["kind"], payload["source"], payload["target"],
                             payload.get("driver_teeth"), payload.get("driven_teeth"),
                             payload.get("ratio"), payload.get("reverse", False), payload.get("replace"))
            self.reload()
        elif mode == "motor":
            ratings = [float(value) for value in payload["ratings"]]
            name = payload["name"]
            add_motor_drive(self.path, name, payload["shaft"], float(payload["reduction"]), ratings,
                            {key: float(value) for key, value in payload["followers"].items()})
            self.reload()
            self.motor_constants[name] = ratings[2] / ratings[3]
        else:
            raise ValueError("Unknown action.")
        return self.state()

    def reload(self):
        constants = self.motor_constants.copy()
        self.open_model(self.path, self.label, self.foam is not None)
        self.motor_constants.update(constants)

    def upload(self, filename, content):
        folder = Path(tempfile.mkdtemp(prefix="upload-", dir=self.work))
        source = read_project(filename, content, folder)
        self.load(source, Path(filename).stem)
        return self.state()

    def check_torque(self, request):
        return torque_test(self.path, request["mode"], float(request["voltage"]),
                           float(request["target"]), float(request["duration"]), request.get("motor"))

    def bundle(self):
        path = self.work / "project.zip"
        save_project(self.path, path)
        return path.read_bytes()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def reply(self, code, body, content_type, extra=None):
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        for key, value in (extra or {}).items():
            self.send_header(key, value)
        self.end_headers()
        self.wfile.write(body)

    def json(self, code, data):
        self.reply(code, json.dumps(data, allow_nan=False).encode(), "application/json")

    def invoke(self, method, *args):
        return self.server.worker.submit(getattr(self.server.sim, method), *args).result(timeout=45)

    def do_GET(self):
        path = urlsplit(self.path).path
        try:
            assets = {"/": ("index.html", "text/html"), "/app.js": ("app.js", "text/javascript"),
                      "/style.css": ("style.css", "text/css")}
            if path in assets:
                filename, mime = assets[path]
                self.reply(200, (WEB / filename).read_bytes(), mime)
            elif path == "/api/state":
                self.json(200, self.invoke("state"))
            elif path == "/api/frame":
                self.reply(200, self.invoke("frame"), "image/png")
            elif path == "/api/save":
                if self.headers.get("Sec-Fetch-Site") == "cross-site":
                    self.json(403, {"error": "Use the local app to save your project."})
                    return
                self.reply(200, self.invoke("bundle"), "application/zip",
                           {"Content-Disposition": 'attachment; filename="FRC-Sim-Project.zip"'})
            else:
                self.json(404, {"error": "Not found."})
        except Exception as error:
            self.json(400, {"error": str(error)})

    def do_POST(self):
        if self.headers.get("X-FRC-Studio") != "1":
            self.json(403, {"error": "Use the local app to change the simulation."})
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= MAX_UPLOAD:
                raise ValueError("Invalid request size or project exceeds 120 MB.")
            content = self.rfile.read(size)
            if self.path == "/api/action":
                self.json(200, self.invoke("action", json.loads(content)))
            elif self.path == "/api/torque":
                self.json(200, self.invoke("check_torque", json.loads(content)))
            elif self.path == "/api/reduce-stl":
                target = int(self.headers.get("X-STL-Target", "190000"))
                reduced, stats = self.server.worker.submit(reduce_bytes, content, target).result(timeout=90)
                self.reply(200, reduced, "model/stl", {
                    "Content-Disposition": 'attachment; filename="reduced.stl"',
                    "X-STL-Input-Faces": str(stats["input_faces"]),
                    "X-STL-Output-Faces": str(stats["output_faces"]),
                    "X-STL-Bounds-Shift": str(stats["max_bounds_shift"]),
                })
            elif self.path == "/api/upload":
                from urllib.parse import unquote
                filename = unquote(self.headers.get("X-Project-Filename", ""))
                self.json(200, self.invoke("upload", filename, content))
            else:
                self.json(404, {"error": "Not found."})
        except Exception as error:
            self.json(400, {"error": str(error)})


if __name__ == "__main__":
    worker = ThreadPoolExecutor(max_workers=1)
    with ThreadingHTTPServer(("127.0.0.1", int(os.environ.get("FRC_WEB_PORT", "8765"))), Handler) as server:
        server.worker = worker
        server.sim = worker.submit(LocalSimulation).result()
        url = f"http://127.0.0.1:{server.server_port}"
        print(url, flush=True)
        if "--no-browser" not in sys.argv:
            webbrowser.open(url)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
