import {addSimplifiedSwerve, usePlateMeshesForSwerveFloor} from "./swerve-import.js";
import {releaseImportedChassis, removeImportOriginCube} from "./import-floor.js";
import {smoothFlexSurface, updateFlexSurface} from "./flex-surface.js";
import {importCacheKey, readImportCache, writeImportCache} from "./import-cache.js";
import {buildBeltSurfaces, existingBeltSetup, saveBeltMotion, stepWithBeltTraction, updateBeltSurfaces} from "./belt-motion.js";
import {compileImport} from "./import-pipeline.js";
import * as THREE from "three";
import {OrbitControls} from "three/addons/controls/OrbitControls.js";
import {strFromU8, strToU8} from "fflate";
import {loadEngine, compile, loadCompiled, saveZip, changeRatio, addKraken, deleteMotor, disabledAutoMotors, renameMotor, retargetMotor, modelDocuments, motorRenames} from "./model.js";
import {appliedContactProfile, changeCompliance, contactProfiles, partContacts} from "./compliance.js";
import {prepareUrdf, jointEditParts, setJoint} from "./cad.js";
import {mountImportPage} from "./import-page.js";
import starter from "./starter.xml?raw";
import {plateEstimate, readPlateSettings, samplePlateContact, savePlateSettings} from "./plate-load.js";
import {addCollisionShapes, enableFloorContact} from "./collision-setup.js";
import {addFoamFlex, deformableCylinders, makeDeformable, optimizeSavedFoam, shoreAToModulus, wheelElasticModulus} from "./deformable-parts.js";
import {attachHardware, fastenImportedMate, stabilizeIntakeFixtures} from "./attach-hardware.js";
import {insertImportedSolids, missingSolidShapes} from "./solid-shapes.js";
import {designateGamePiece, importedPieceName, saveGamePieceSpawn} from "./game-piece.js";
import {deleteClickedShape, deletePart, deleteSelectedShapes, detachClickedShape, reframeShaft, seedShaftInertia} from "./part-edit.js";
import "./style.css";

const byId = id => document.getElementById(id);
const viewport = byId("canvas");
const status = byId("status");
const ratioForm = byId("ratio-form");
const KT = 7.09 / 366;
let physics, model, data, files, entry, timestep, running = false;
let jointMarkers = [];
let editableParts = new Map();
let actuatorAliases = new Map();
const pendingCollisions = [];
const pendingDeformations = new Map();
let flexDrawn = [], flexAtRest = new Map();
let drawn = [], drawGroup = new THREE.Group(), motors = [];
const world = new THREE.Scene();
world.background = new THREE.Color(0x111c2c);
world.add(drawGroup, new THREE.HemisphereLight(0xf2f8ff, 0x58637a, 2.2));
const light = new THREE.DirectionalLight(0xffffff, 2.2);
light.position.set(2, -1, 4);
world.add(light);
const camera = new THREE.PerspectiveCamera(43, 1, .002, 60);
camera.up.set(0, 0, 1);
camera.position.set(1, -1.7, .8);
let renderer;
let orbit;
const rotation = new THREE.Matrix4();
const raycaster = new THREE.Raycaster();
const cursor = new THREE.Vector2();
let beltDriver = null, poweredBeltPick = null;
const undoEdits = [], redoEdits = [];
const historyLimit = 20;

function updateEditHistory() {
  for (const [id, stack] of [["undo-edit", undoEdits], ["redo-edit", redoEdits]]) {
    const button = byId(id);
    const label = stack.at(-1)?.label;
    button.disabled = !label;
    button.title = label || "";
  }
}

function recordEdit(previous, label) {
  if (previous === files) return;
  undoEdits.push({files:previous, label});
  if (undoEdits.length > historyLimit) undoEdits.shift();
  redoEdits.length = 0;
  updateEditHistory();
}

function reuseProjectAssets(next, input) {
  for (const [path, bytes] of Object.entries(next)) {
    const previous = input[path];
    if (previous && previous.length === bytes.length &&
        (previous === bytes || previous.every((value, index) => bytes[index] === value))) next[path] = previous;
  }
  return next;
}

async function stepEditHistory(from, to, action) {
  const edit = from.at(-1);
  if (!edit) return;
  const previous = files;
  try {
    if (await rebuildProject(edit.files, action + " model edit", false)) {
      from.pop();
      to.push({files:previous, label:edit.label});
      updateEditHistory();
      message(action === "Undo" ? "Edit undone." : "Edit redone.");
    }
  } catch (error) { message(error.message || String(error), true); }
}

byId("undo-edit").onclick = () => stepEditHistory(undoEdits, redoEdits, "Undo");
byId("redo-edit").onclick = () => stepEditHistory(redoEdits, undoEdits, "Redo");

const selectedParts = new Map();
let selectedPart = null, selectMode = false, pointerStart = null;
let needsRender = true, lightweightView = false;
let foamMode = false, foamDrag = null, foamBody = -1;
let partDragMode = false, partDrag = null;
const partDragPlane = new THREE.Plane();
const dragPlane = new THREE.Plane();
const dragPoint = new THREE.Vector3();

function message(value, error = false) {
  status.textContent = value;
  status.classList.toggle("error", error);
}

function meshGeometry(m, index) {
  const start = m.mesh_vertadr[index] * 3;
  const faceStart = m.mesh_faceadr[index] * 3;
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute("position", new THREE.BufferAttribute(
    new Float32Array(m.mesh_vert.slice(start, start + m.mesh_vertnum[index] * 3)), 3));
  geometry.setIndex(new THREE.BufferAttribute(
    new Uint32Array(m.mesh_face.slice(faceStart, faceStart + m.mesh_facenum[index] * 3)), 1));
  geometry.computeVertexNormals();
  return geometry;
}

function primitive(type, x, y, z) {
  if (type === 0) return new THREE.PlaneGeometry(x ? x * 2 : 5, y ? y * 2 : 5);
  if (type === 2 || type === 4) return new THREE.SphereGeometry(1, 22, 12).scale(x, type === 2 ? x : y, type === 2 ? x : z);
  if (type === 3) return new THREE.CapsuleGeometry(x, 2 * y, 6, 20).rotateX(Math.PI / 2);
  if (type === 5) return new THREE.CylinderGeometry(x, x, y * 2, 36).rotateX(Math.PI / 2);
  if (type === 6) return new THREE.BoxGeometry(x * 2, y * 2, z * 2);
  return null;
}

function clearObjects() {
  for (const geometry of new Set(drawn.map(item => item.object.geometry))) geometry.dispose();
  for (const item of drawn) item.object.material.dispose();
  for (const {object} of flexDrawn) {
    object.geometry.dispose();
    object.material.dispose();
  }
  flexDrawn = [];
  drawGroup.clear();
  drawn = [];
}

function makeObjects() {
  const solidView = byId("solid-view").checked;
  const geometries = new Map();
  const proxyBodies = new Set();
  if (lightweightView) for (let i = 0; i < model.ngeom; i++) {
    if (model.geom_group[i] === 3 && model.geom_type[i] !== 7) proxyBodies.add(model.geom_bodyid[i]);
  }
  drawn = [];
  for (let i = 0; i < model.ngeom; i++) {
    const type = model.geom_type[i];
    const index = model.geom_dataid[i];
    const materialIndex = model.geom_matid[i];
    const rgba = materialIndex < 0 ? model.geom_rgba.slice(i * 4, i * 4 + 4)
      : model.mat_rgba.slice(materialIndex * 4, materialIndex * 4 + 4);
    const hidden = rgba[3] <= .03 || model.geom_group[i] === 3;
    const proxy = lightweightView && proxyBodies.has(model.geom_bodyid[i]);
    const preview = proxy && model.geom_group[i] === 3 && type !== 7;
    if (proxy && type === 7) continue;
    if ((rgba[3] <= .03 && model.geom_group[i] === 4) || (hidden && !solidView && !preview)) continue;
    let geometry = null;
    if (type === 7) {
      if (!geometries.has(index)) geometries.set(index, meshGeometry(model, index));
      geometry = geometries.get(index);
    } else {
      geometry = primitive(type, ...model.geom_size.slice(i * 3, i * 3 + 3));
    }
    if (!geometry) continue;
    const color = hidden ? new THREE.Color(0x96a8bd) : new THREE.Color(rgba[0], rgba[1], rgba[2]);
    const opacity = solidView || preview ? 1 : rgba[3];
    const material = new THREE.MeshStandardMaterial({color, roughness: .72,
      transparent: opacity < .99, opacity, side: THREE.DoubleSide});
    const object = new THREE.Mesh(geometry, material);
    drawGroup.add(object);
    drawn.push({i, object, type, body: model.geom_bodyid[i]});
  }
  for (let i = 0; i < model.nflex; i++) {
    if (model.flex_dim[i] !== 3 || !model.flex_shellnum[i]) continue;
    const start = model.flex_vertadr[i], count = model.flex_vertnum[i];
    const indices = model.flex_shelldataadr[i], end = indices + model.flex_shellnum[i] * 3;
    const rgba = model.flex_rgba.slice(i * 4, i * 4 + 4);
    if (rgba[3] <= .03 && !solidView) continue;
    const geometry = new THREE.BufferGeometry();
    const surface = smoothFlexSurface(model.flex_shell.slice(indices, end), count);
    geometry.setAttribute("position", new THREE.BufferAttribute(new Float32Array(surface.weights.length * 3), 3));
    geometry.setIndex(new THREE.BufferAttribute(surface.indices, 1));
    const material = new THREE.MeshStandardMaterial({color: new THREE.Color(rgba[0], rgba[1], rgba[2]), side: THREE.DoubleSide});
    const object = new THREE.Mesh(geometry, material);
    drawGroup.add(object);
    flexDrawn.push({object, start, count, surface, body: model.flex_vertbodyid[start]});
  }
}

function captureFlexRestPose() {
  flexAtRest = new Map();
  const vertices = data.flexvert_xpos;
  for (const {start, count, body} of flexDrawn) {
    const base = new THREE.Vector3().fromArray(data.xpos, body * 3);
    const m = body * 4;
    const q = data.xquat;
    const inverse = new THREE.Quaternion(q[m+1], q[m+2], q[m+3], q[m]).invert();
    const local = new Float64Array(count * 3);
    const point = new THREE.Vector3();
    for (let i = 0; i < count; i++) {
      point.fromArray(vertices, (start + i) * 3).sub(base).applyQuaternion(inverse).toArray(local, i * 3);
    }
    flexAtRest.set(start, local);
  }
}

function showFlexDeformation(vertices) {
  const display = byId("flex-deformation");
  display.hidden = !flexDrawn.length;
  if (!flexDrawn.length) return;
  let foam = null, other = null;
  const point = new THREE.Vector3();
  for (const {start, count, body} of flexDrawn) {
    const local = flexAtRest.get(start);
    if (!local) continue;
    const m = body * 4, q = data.xquat;
    const orientation = new THREE.Quaternion(q[m+1], q[m+2], q[m+3], q[m]);
    const base = new THREE.Vector3().fromArray(data.xpos, body * 3);
    let maxSquared = 0;
    for (let i = 0; i < count; i++) {
      point.fromArray(local, i * 3).applyQuaternion(orientation).add(base);
      const v = (start + i) * 3;
      maxSquared = Math.max(maxSquared, (point.x-vertices[v])**2 + (point.y-vertices[v+1])**2 + (point.z-vertices[v+2])**2);
    }
    const mm = Math.sqrt(maxSquared) * 1000;
    if (body === foamBody) foam = Math.max(foam ?? 0, mm);
    else other = Math.max(other ?? 0, mm);
  }
  const parts = [];
  if (foam !== null) parts.push("Game piece " + foam.toFixed(2) + " mm");
  if (other !== null) parts.push("Other parts " + other.toFixed(2) + " mm");
  const text = "Max deformation · " + parts.join(" · ");
  if (display.textContent !== text) display.textContent = text;
}

let visibleBelts = [];
function rebuildBeltSurfaces() {
  visibleBelts = buildBeltSurfaces(physics, model, files[entry], drawn);
}

function syncPose() {
  needsRender = true;
  updateBeltSurfaces(visibleBelts, model, data);
  const positions = data.geom_xpos;
  const matrices = data.geom_xmat;
  for (const {i, object} of drawn) {
    const p = i * 3, m = i * 9;
    object.position.set(positions[p], positions[p + 1], positions[p + 2]);
    rotation.set(matrices[m], matrices[m + 1], matrices[m + 2], 0,
      matrices[m + 3], matrices[m + 4], matrices[m + 5], 0,
      matrices[m + 6], matrices[m + 7], matrices[m + 8], 0, 0, 0, 0, 1);
    object.quaternion.setFromRotationMatrix(rotation);
  }
  const vertices = data.flexvert_xpos;
  showFlexDeformation(vertices);
  if (flexDrawn.length) {
    for (const {object, start, surface} of flexDrawn) {
      const geometry = object.geometry;
      const position = geometry.getAttribute("position");
      updateFlexSurface(position.array, vertices, start, surface.weights);
      position.needsUpdate = true;
      geometry.computeVertexNormals();
      geometry.computeBoundingBox();
      geometry.computeBoundingSphere();
    }
  }
}

function buildInputs() {
  byId("controls").replaceChildren();
  actuatorAliases = motorRenames(new DOMParser().parseFromString(strFromU8(files[entry]), "application/xml"));
  const directMotors = new Set([...modelDocuments(files, entry).values()].flatMap(xml =>
    [...xml.querySelectorAll("actuator > [name][joint]")].map(node => node.getAttribute("name"))));
  const actuatorType = physics.mjtObj.mjOBJ_ACTUATOR.value;
  const podCards = new Map();
  motors = Array.from({length: model.nu}, (_, i) => {
    const name = physics.mj_id2name(model, actuatorType, i) || "Drive " + (i + 1);
    const directJoint = directMotors.has(name) ? model.actuator_trnid[2 * i] : -1;
    const jointName = directJoint >= 0
      ? physics.mj_id2name(model, physics.mjtObj.mjOBJ_JOINT.value, directJoint) : "";
    const pod = /^Swerve_([1-4])_(drive|steer)$/.exec(jointName || "");
    if (pod && !podCards.has(pod[1])) {
      const group = document.createElement("section");
      group.className = "control";
      const title = document.createElement("h3");
      title.textContent = "Swerve pod " + pod[1];
      group.append(title);
      byId("controls").append(group);
      podCards.set(pod[1], group);
    }
    if (pod?.[2] === "steer") {
      const label = document.createElement("label");
      label.textContent = "Steering angle (°)";
      const angle = document.createElement("input");
      angle.type = "number";
      angle.min = "-180";
      angle.max = "180";
      angle.step = "1";
      angle.value = "0";
      label.append(angle);
      const reading = document.createElement("small");
      reading.className = "swerve-angle-reading";
      const edit = document.createElement("button");
      edit.type = "button";
      edit.textContent = "Edit steering motor";
      edit.onclick = () => openRenameMotor(name, jointName, model.actuator_gear[6 * i]);
      podCards.get(pod[1]).append(label, reading, edit);
      return {name, steer:angle, joint:directJoint, reading};
    }
    const card = document.createElement("div");
    card.className = "control";
    const label = document.createElement("label");
    label.textContent = pod ? "Drive voltage" : name.replaceAll("_", " ");
    label.htmlFor = "motor-" + i;
    const setting = document.createElement("output");
    label.append(setting);
    const slider = document.createElement("input");
    slider.id = label.htmlFor;
    slider.type = "range";
    slider.step = ".1";
    slider.min = model.actuator_ctrllimited[i] ? model.actuator_ctrlrange[2*i] : -12;
    slider.max = model.actuator_ctrllimited[i] ? model.actuator_ctrlrange[2*i+1] : 12;
    const kraken = isKrakenMotor(name, i);
    const reversible = kraken && Number(slider.min) < 0 && Number(slider.max) > 0;
    let reversed = reversible && data.ctrl[i] < 0;
    if (reversible) slider.min = 0;
    slider.value = reversible ? Math.abs(data.ctrl[i]) : data.ctrl[i];
    const updateControl = () => {
      const voltage = (reversed ? -1 : 1) * Number(slider.value);
      if (pod) motors[i].driveTarget = voltage;
      else data.ctrl[i] = voltage;
      readings();
    };
    slider.oninput = updateControl;
    const reading = document.createElement("small");
    card.append(label, slider);
    if (reversible) {
      const reverse = document.createElement("button");
      reverse.type = "button";
      reverse.textContent = "Reverse direction";
      reverse.setAttribute("aria-label", "Reverse direction for " + name.replaceAll("_", " "));
      reverse.setAttribute("aria-pressed", String(reversed));
      reverse.onclick = () => {
        reversed = !reversed;
        reverse.setAttribute("aria-pressed", String(reversed));
        updateControl();
      };
      card.append(reverse);
    }
    card.append(reading);
    if (name !== "Foam_push_N" && name !== "emsc" && !name.startsWith("Drive ")) {
      const rename = document.createElement("button");
      rename.type = "button";
      const jointId = model.actuator_trnid[2 * i];
      const joint = directMotors.has(name) && isDriveHinge(jointId)
        ? physics.mj_id2name(model, physics.mjtObj.mjOBJ_JOINT.value, jointId) : null;
      rename.textContent = joint ? "Edit motor" : "Rename";
      rename.setAttribute("aria-label", rename.textContent + " " + name.replaceAll("_", " "));
      rename.onclick = () => openRenameMotor(name, joint, model.actuator_gear[6 * i]);
      if (joint) {
        const powered = document.createElement("small");
        powered.textContent = "Powers " + joint;
        card.append(powered);
      }
      card.append(rename);
    }
    (pod ? podCards.get(pod[1]) : byId("controls")).append(card);
    return {name, setting, reading, slider, reversible, kraken, ...(pod ? {driveTarget:data.ctrl[i]} : {})};
  });
  editableParts = jointEditParts(files, entry);
  const partNames = [];
  for (let i = 1; i < model.nbody; i++) {
    const name = physics.mj_id2name(model, physics.mjtObj.mjOBJ_BODY.value, i);
    const authored = editableParts.get(name);
    if (authored && authored.joints.length <= 1 && model.body_jntnum[i] <= 1) partNames.push(name);
  }
  byId("cad-actions").hidden = !partNames.length;
  byId("cad-form").elements.part.replaceChildren(...partNames.map(name => new Option(name, name)));
  buildJointMarkers();
  buildTransmissionPicker();
  const joints = Array.from({length: model.njnt}, (_, i) => isDriveHinge(i)
    ? physics.mj_id2name(model, physics.mjtObj.mjOBJ_JOINT.value, i) : "").filter(Boolean);
  for (const select of [ratioForm.elements.driver, ratioForm.elements.driven]) {
    select.replaceChildren(...joints.map(name => new Option(/^roller_[1-5]$/.test(name) ? "R" + name.at(-1) : name, name)));
  }
  byId("pick-belt").disabled = byId("setup-powered-belt").disabled = joints.length < 2;
  if (joints.length > 1) ratioForm.elements.driven.selectedIndex = 1;
  byId("apply").disabled = joints.length < 2;
  byId("add-motor").disabled = !joints.length;
  byId("motor-form").elements.shaft.replaceChildren(new Option("Choose an output shaft", ""), ...joints.map(name => new Option(name, name)));
  const xml = new DOMParser().parseFromString(strFromU8(files[entry]), "application/xml");
  byId("stages").textContent = [...xml.querySelectorAll("equality > joint[joint2]")].map(node => {
    const ratio = (node.getAttribute("polycoef") || "0 1 0 0 0").trim().split(/\s+/)[1];
    return node.getAttribute("joint2") + " → " + node.getAttribute("joint1") + " · " + Number(ratio).toPrecision(4) + "×";
  }).join("\n") || "No transmission stages";
}

function mateKind(name) {
  if (/^(?:dof_)?cylindrical(?:$|[_ -])/i.test(name || "")) return "Cylindrical mate";
  if (/^(?:dof_)?pin[_ -]slot(?:$|[_ -])/i.test(name || "")) return "Pin-slot mate";
  return "";
}

function isDriveHinge(index, jointModel = model) {
  return jointModel.jnt_type[index] === 3 &&
    !mateKind(physics.mj_id2name(jointModel, physics.mjtObj.mjOBJ_JOINT.value, index));
}

function jointAxisLabel(index) {
  const axis = Array.from(model.jnt_axis.slice(index * 3, index * 3 + 3));
  const dominant = axis.findIndex((value, i) => Math.abs(Math.abs(value) - 1) < 1e-5 &&
    axis.every((other, j) => i === j || Math.abs(other) < 1e-5));
  return dominant < 0 ? "Local " + axis.map(value => Number(value.toFixed(3))).join(" ") :
    "Local " + (axis[dominant] < 0 ? "−" : "") + "XYZ"[dominant];
}

function buildJointMarkers() {
  jointMarkers = [];
  const layer = byId("joint-markers");
  layer.replaceChildren();
  for (let index = 0; index < model.njnt; index++) {
    if (![2, 3].includes(model.jnt_type[index])) continue;
    const name = physics.mj_id2name(model, physics.mjtObj.mjOBJ_JOINT.value, index);
    if (!name) continue;
    const isHinge = isDriveHinge(index);
    const mate = mateKind(name);
    const element = document.createElement("button");
    {
      element.type = "button";
      element.onclick = () => {
        const body = physics.mj_id2name(model, physics.mjtObj.mjOBJ_BODY.value, model.jnt_bodyid[index]);
        if (beltDriver !== null) {
          if (isHinge) pickBeltEndpoint(body, name);
          return;
        }
        if (selectMode) togglePart(body, null, isHinge ? name : null);
        else selectPart(body, null, isHinge ? name : null);
      };
    }
    const roller = /^roller_([1-5])$/i.exec(name);
    element.textContent = roller ? "R" + roller[1] : name.replace(/^dof_/, "").replaceAll("_", " ");
    if (mate) element.textContent += " · " + mate;
    else if (isHinge) element.textContent += " · Hinge · " + jointAxisLabel(index);
    element.title = name;
    layer.append(element);
    jointMarkers.push({index, element});
  }
  byId("show-joints").disabled = !jointMarkers.length;
}

const projectedJoint = new THREE.Vector3();
function positionJointMarkers() {
  const anchors = data.xanchor;
  for (const {index, element} of jointMarkers) {
    const offset = index * 3;
    projectedJoint.set(anchors[offset], anchors[offset + 1], anchors[offset + 2]).project(camera);
    element.hidden = Math.abs(projectedJoint.x) > .97 || Math.abs(projectedJoint.y) > .97 || Math.abs(projectedJoint.z) > 1;
    if (!element.hidden) {
      element.style.left = (projectedJoint.x * .5 + .5) * 100 + "%";
      element.style.top = (.5 - projectedJoint.y * .5) * 100 + "%";
    }
  }
}
byId("solid-view").onchange = event => {
  if (!model) return;
  clearObjects();
  makeObjects();
  rebuildBeltSurfaces();
  syncPose();
  selectPart(selectedPart, clickedShape);
  message(event.target.checked ? "Solid view includes hidden and collision geometry from the model." : "");
};

byId("show-joints").onchange = event => { byId("joint-markers").hidden = !event.target.checked; needsRender = true; };
function pause() {
  rateStart = 0;
  byId("simulation-rate").hidden = true;
  running = false;
  byId("run").textContent = "Run";
}

function openProject(nextFiles, nextEntry, label, preserveCamera = false, compiledModel = null) {
  const previousPart = preserveCamera ? selectedPart : null;
  const candidate = compiledModel || compile(physics, nextFiles, nextEntry);
  setPartDragMode(false);
  pause();
  if (model) {
    data.delete();
    model.delete();
    clearObjects();
  }
  if (!preserveCamera) {
    undoEdits.length = redoEdits.length = 0;
    byId("solid-view").checked = false;
    pendingCollisions.length = 0;
    pendingDeformations.clear();
  }
  model = candidate;
  const option = model.opt;
  timestep = option.timestep;
  option.delete();
  data = new physics.MjData(model);
  files = nextFiles;
  entry = nextEntry;
  updateEditHistory();
  carry = 0;
  physics.mj_forward(model, data);
  makeObjects();
  rebuildBeltSurfaces();
  captureFlexRestPose();
  syncPose();
  if (!preserveCamera) {
    const bounds = new THREE.Box3();
    for (const item of [...drawn, ...flexDrawn]) if (item.type !== 0) bounds.expandByObject(item.object);
    if (bounds.isEmpty()) bounds.set(new THREE.Vector3(-.5,-.5,0), new THREE.Vector3(.5,.5,.5));
    const center = bounds.getCenter(new THREE.Vector3());
    const size = Math.max(.1, bounds.getSize(new THREE.Vector3()).length());
    orbit.target.copy(center);
    camera.position.copy(center).addScaledVector(new THREE.Vector3(.85,-1.1,.53), size);
    orbit.update();
  }
  byId("title").textContent = label;
  buildInputs();
  setupFoamDrag();
  showFlexDeformation(data.flexvert_xpos);
  renderPhysicsSetup();
  if (!preserveCamera) setSelectionMode(false);
  const retainedBodies = preserveCamera ? new Set([...selectedParts.values()].map(item => item.name)) : [];
  selectedParts.clear();
  for (const name of retainedBodies) {
    if (partId(name) > 0) selectedParts.set(selectionKey(name), {name, shape:null});
  }
  selectPart(partId(previousPart) > 0 ? previousPart : [...selectedParts.values()].at(-1)?.name);
  readings();
}

function isKrakenMotor(name, index) {
  if (/Kraken/i.test(name) || [...actuatorAliases].some(([original, current]) =>
    current === name && /Kraken/i.test(original))) return true;
  const gain = model.actuator_gainprm[index * 10];
  const bias = model.actuator_biasprm[index * 10 + 2];
  const expectedGain = 7.09 / 12;
  const expectedBias = -expectedGain * (12 - 24 / 366) / (200 * Math.PI);
  return Math.abs(gain - expectedGain) < .0001 && Math.abs(bias - expectedBias) < .0001;

}

function readings() {
  byId("time").textContent = data.time.toFixed(2) + " s";
  for (const [i, item] of motors.entries()) {
    if (item.steer) {
      const angle = data.qpos[model.jnt_qposadr[item.joint]];
      item.reading.textContent = (Math.atan2(Math.sin(angle), Math.cos(angle)) * 180 / Math.PI).toFixed(1) + "° actual";
      continue;
    }
    const isFoam = item.name === "Foam_push_N";
    const isKraken = item.kraken;
    const force = data.actuator_force[i];
    item.setting.textContent = (item.reversible ? Math.abs(data.ctrl[i]) : Number(data.ctrl[i])).toFixed(1) + (isFoam ? " N" : isKraken ? " V" : "");
    item.reading.textContent = isFoam ? force.toFixed(2) + " N applied" : force.toFixed(3) + " N·m actuator effort · "
      + Math.round(data.actuator_velocity[i] * 60 / (2 * Math.PI)) + " RPM"
      + (isKraken ? " · " + (force / KT).toFixed(1) + " A est." : "");
  }
}

let previous = performance.now(), carry = 0;
let rateStart = 0, rateSim = 0;
function animate(now) {
  requestAnimationFrame(animate);
  const elapsed = Math.min(.04, (now - previous) / 1000);
  previous = now;
  if (byId("studio-page").hidden) return;
  if (model && running) {
    if (!rateStart || data.time < rateSim) {
      rateStart = now;
      rateSim = data.time;
    } else if (now - rateStart >= 1000) {
      const rate = (data.time - rateSim) * 1000 / (now - rateStart);
      const display = byId("simulation-rate");
      display.textContent = rate.toFixed(2) + "× real time";
      display.hidden = false;
      rateStart = now;
      rateSim = data.time;
    }
    carry = Math.min(carry + elapsed, Math.max(.04, timestep));
    const force = Number(byId("piece-force").value);
    const axis = Number(byId("piece-force-axis").value);
    const index = foamBody * 6 + Math.abs(axis) - 1;
    const step = () => physics.mj_step(model, data);
    const stepDeadline = performance.now() + 8;
    for (let n = 0; carry >= timestep && n < 80; n++, carry -= timestep) {
      if (n > 0 && performance.now() >= stepDeadline) break;
      for (const [i, item] of motors.entries()) {
        if (item.steer) {
          const actual = data.qpos[model.jnt_qposadr[item.joint]];
          const error = (item.steer.valueAsNumber || 0) * Math.PI / 180 - actual;
          const speed = data.qvel[model.jnt_dofadr[item.joint]];
          data.ctrl[i] = THREE.MathUtils.clamp(4 * Math.atan2(Math.sin(error), Math.cos(error)) - .35 * speed, -4, 4);
        } else if (item.driveTarget !== undefined) {
          const limit = 12 * timestep;
          data.ctrl[i] += THREE.MathUtils.clamp(item.driveTarget - data.ctrl[i], -limit, limit);
        }
      }
      if (partDrag) applyPartDragForce();
      if (foamBody >= 0 && force) {
        const applied = data.xfrc_applied[index];
        data.xfrc_applied[index] = applied + Math.sign(axis) * force;
        try { stepWithBeltTraction(model, data, visibleBelts, foamBody, step); }
        finally { data.xfrc_applied[index] = applied; }
      } else {
        stepWithBeltTraction(model, data, visibleBelts, foamBody, step);
      }
    }
    syncPose();
  }
  if (running) readings();
  if (needsRender) {
    renderer.render(world, camera);
    if (model && byId("show-joints").checked) positionJointMarkers();
    needsRender = false;
  }
}

function starterModel() {
  lightweightView = false;
  openProject({"starter.xml": strToU8(starter)}, "starter.xml", "Single roller");
  message("Set the roller voltage, then press Run.");
}

byId("starter").onclick = () => { if (physics) starterModel(); };
byId("run").onclick = () => {
  if (!model) return;
  if (foamMode) setFoamMode(false);
  if (running) {
    releasePartDrag();
    pause();
    return;
  }
  running = !running;
  byId("run").textContent = running ? "Pause" : "Run";
};
byId("reset").onclick = () => {
  if (!model) return;
  pause();
  releasePartDrag();
  physics.mj_resetData(model, data);
  if (selectedPart) showAppliedSoftness(partId(selectedPart));
  physics.mj_forward(model, data);
  for (const item of motors) {
    if (item.steer) item.steer.value = 0;
    else item.slider.value = 0;
    if (item.driveTarget !== undefined) item.driveTarget = 0;
  }
  byId("piece-force").value = 0;
  byId("piece-force").oninput({target:byId("piece-force")});
  carry = 0;
  syncPose();
  readings();
};
byId("deform-game-piece").onclick = async () => {
  if (foamBody < 0) return;
  try {
    const next = makeDeformable(physics, model, files, entry, foamBody, true, 42000);
    if (await rebuildProject(next, "Building the deformable game piece")) {
      message("Foam deformation enabled. Watch Max deformation as it contacts the mechanism.");
    }
  } catch (error) {
    message("Could not enable foam deformation. " + (error.message || String(error)), true);
  }
};

function importInWorker(payload, progress, signal) {
  return new Promise((resolve, reject) => {
    let worker;
    let stage = "";
    const complete = (callback, value) => {
      worker?.terminate();
      signal.removeEventListener("abort", cancel);
      callback(value);
    };
    const cancel = () => complete(reject, new DOMException("Import cancelled", "AbortError"));
    const failed = (detail, startup = false) => {
      const canRetry = startup || !stage || stage === "Starting the import engine…";
      const description = canRetry ? "The background importer could not start."
        : "The background importer stopped during " + stage.replace(/…$/, "").toLowerCase() + ".";
      const error = new Error(description + (detail ? " " + detail : ""));
      error.importWorkerStartup = canRetry;
      complete(reject, error);
    };
    if (signal.aborted) { cancel(); return; }
    try {
      worker = new Worker(new URL("./import-worker.js", import.meta.url), {type: "module"});
      signal.addEventListener("abort", cancel, {once: true});
      worker.onmessage = ({data}) => {
        if (data.stage) {
          stage = data.stage;
          progress(stage);
        } else if (data.error && stage === "Starting the import engine…") {
          failed(data.error, true);
        } else if (data.error) {
          complete(reject, new Error(data.error));
        } else {
          const files = {...payload.files, ...data.imported.files};
          for (const path of data.removed) delete files[path];
          data.imported.files = files;
          complete(resolve, data);
        }
      };
      worker.onerror = event => failed(event.message);
      worker.onmessageerror = () => failed("The browser could not read the worker response.");
      worker.postMessage(payload);
    } catch (error) {
      failed(error.message, true);
    }
  });
}

async function compileInBackground(files, entry, units, progress, signal, addSolids = false, deferSolids = false) {
  const urdf = !!entry && /\.urdf$/i.test(entry);
  const prepared = urdf ? prepareUrdf(files, entry) : files;
  const drives = [];
  if (urdf) {
    const xml = new DOMParser().parseFromString(strFromU8(prepared["source.urdf"]), "application/xml");
    for (const transmission of xml.querySelectorAll("robot > transmission")) {
      const actuator = transmission.querySelector(":scope > actuator");
      const joint = transmission.querySelector(":scope > joint")?.getAttribute("name");
      const name = actuator?.getAttribute("name");
      const reduction = Number(actuator?.querySelector("mechanicalReduction")?.textContent);
      if (joint && /kraken.*x60/i.test(name || "") && Number.isFinite(reduction) && reduction > 0) {
        drives.push({joint, name: name.replace(/[^a-z0-9_]/gi, "_"), reduction});
      }
    }
  }
  const payload = {files: prepared, entry, units, urdf, drives, addSolids, deferSolids};
  try {
    return await importInWorker(payload, progress, signal);
  } catch (error) {
    if (!error.importWorkerStartup) throw error;
  }
  progress("Background import is unavailable. Importing in this tab. The page may pause while MuJoCo compiles.");
  await new Promise(resolve => requestAnimationFrame(() => requestAnimationFrame(resolve)));
  signal.throwIfAborted();
  return compileImport(physics, {...payload, files: {...prepared}}, () => {});
}

mountImportPage({
  ready: () => !!physics,
  pause,
  async open(files, entry, units, label, progress, signal) {
    const autoMotors = byId("auto-intake-motors").checked;
    const freeChassis = byId("import-free-chassis").checked;
    const simplifiedSwerve = byId("import-swerve-proxy").checked;
    const lightweight = byId("import-lightweight").checked;
    const ratioInput = byId("import-pivot-ratio");
    const pivotRatio = autoMotors && ratioInput.value !== "" ? ratioInput.valueAsNumber : null;
    progress("Checking for a previous import…");
    const cacheKey = lightweight ? null : await importCacheKey(files, [import.meta.url, entry, units, autoMotors, pivotRatio, freeChassis, simplifiedSwerve]);
    const cached = await readImportCache(cacheKey);
    signal.throwIfAborted();
    if (cached) {
      let compiled;
      try { compiled = loadCompiled(physics, cached.binary); }
      catch { /* Recompile when the saved binary cannot be opened. */ }
      if (compiled) {
        progress("Drawing the cached model…");
        lightweightView = lightweight;
        openProject(cached.imported.files, cached.imported.entry, label, false, compiled);
        message(cached.imported.notice + " Reused the previous import.");
        return {cached:true};
      }
    }
    const savedMjcf = !!entry && /\.xml$/i.test(entry);
    const optimized = savedMjcf ? optimizeSavedFoam(files, entry) : files;
    const mounted = savedMjcf ? stabilizeIntakeFixtures(optimized, entry) : {files, count:0};
    let result;
    try {
      result = await compileInBackground(mounted.files, entry, units, progress, signal, true, true);
      if (optimized !== files) result.imported.notice += " Updated the saved foam roller to the faster physics mesh.";
      if (mounted.count) result.imported.notice += " Fixed " + mounted.count + " parts with fixture, chain, or sprocket mounting repairs.";
    } catch (error) {
      if (mounted.files === files || signal.aborted) throw error;
      result = await compileInBackground(files, entry, units, progress, signal, true, true);
      result.imported.notice += " Kept the original saved model because the import updates did not compile.";
    }
    const imported = result.imported;
    let candidate = result.model || loadCompiled(physics, result.binary);
    let finalBinary = result.binary;
    result = null;
    try {
      const contactModel = {...imported, files:{...imported.files}};
      let needsContacts = insertImportedSolids(physics, contactModel, candidate);
      const contactNotice = contactModel.notice.slice(imported.notice.length);
      {
        const shafts = prepareShaftHinges(contactModel.files, imported.entry, candidate, false, savedMjcf);
        if (shafts.changed) {
          progress("Setting up " + shafts.changed + " shaft hinges along Local Y…");
          try {
            const rebuilt = await compileInBackground(shafts.files, imported.entry, units, progress, signal);
            const replacement = rebuilt.model || loadCompiled(physics, rebuilt.binary);
            finalBinary = rebuilt.binary;
            candidate.delete();
            candidate = replacement;
            imported.files = rebuilt.imported.files;
            imported.notice = contactModel.notice;
            needsContacts = false;
            imported.notice += " Set " + shafts.changed + " shaft hinges to Local Y.";
          } catch (error) {
            if (signal.aborted) throw error;
            imported.notice += " Shaft setup could not compile. Imported the original joints instead.";
          }
        }
        if (shafts.estimated) imported.notice += " Estimated mass for " + shafts.estimated + " shafts without CAD inertia.";
        if (shafts.skipped) imported.notice += " " + shafts.skipped + " shaft bodies need manual joint setup.";
      }
      const filesWithContacts = needsContacts ? contactModel.files : imported.files;
      const staticSwerve = [...jointEditParts(filesWithContacts, imported.entry)].filter(([name, part]) =>
        /^sds_mk5n_top_assembly__a_(?:_\d+)?$/i.test(name) && !part.joints.length &&
        part.body.querySelector(":scope > geom[mesh]") && !part.body.querySelector("body joint, body freejoint")).length;

      const fixtures = savedMjcf ? {files:filesWithContacts, count:0}
        : stabilizeIntakeFixtures(filesWithContacts, imported.entry);
      const shaftHardware = prepareShaftHardware(fixtures.files, imported.entry, candidate);
      const mountedPlates = joinIntakePivotPlates(shaftHardware.files, imported.entry, candidate);
      const withoutCube = removeImportOriginCube(mountedPlates, imported.entry);
      const originRemoved = withoutCube !== mountedPlates;
      const chassisFiles = freeChassis ? releaseImportedChassis(withoutCube, imported.entry) : withoutCube;
      const chassisReleased = chassisFiles !== withoutCube;
      const hardware = {...shaftHardware, files:chassisFiles};
      const platesJoined = mountedPlates !== shaftHardware.files;
      const intakeDrives = autoMotors
        ? prepareImportedDrives(hardware.files, imported.entry, candidate, pivotRatio) : {files:hardware.files, notice:""};
      const swerveFiles = simplifiedSwerve && freeChassis
        ? addSimplifiedSwerve(physics, candidate, intakeDrives.files, imported.entry) : intakeDrives.files;
      const swerveAdded = swerveFiles !== intakeDrives.files;
      const swerveNotice = swerveAdded
        ? " Added simplified swerve drive and steering controls. Wheel geometry and reductions are estimates."
        : staticSwerve ? " Fixed swerve meshes have no steering or drive joints." : "";
      const floorFiles = usePlateMeshesForSwerveFloor(swerveFiles, imported.entry);
      const drives = {files:floorFiles, notice:intakeDrives.notice + swerveNotice +
        (floorFiles !== swerveFiles ? " Tightened plate contact against the floor." : "")};
      const drivesChanged = drives.files !== hardware.files;
      if (!drivesChanged) imported.notice += drives.notice;
      if (originRemoved || chassisReleased || platesJoined || hardware.count || fixtures.count || needsContacts || drivesChanged) {
        progress("Applying contacts, shaft attachments, and detected motors…");
        try {
          let rebuilt, motorNotice = drivesChanged ? drives.notice : "";
          try {
            rebuilt = await compileInBackground(drives.files, imported.entry, units, progress, signal);
          } catch (error) {
            if (!drivesChanged || signal.aborted) throw error;
            if (swerveAdded) {
              try {
                rebuilt = await compileInBackground(intakeDrives.files, imported.entry, units, progress, signal);
                motorNotice = intakeDrives.notice + " Simplified swerve did not compile. Kept the original pods.";
              } catch {
                signal.throwIfAborted();
              }
            }
            if (!rebuilt) {
              if (!(originRemoved || chassisReleased || platesJoined || hardware.count || fixtures.count || needsContacts)) throw error;
              rebuilt = await compileInBackground(hardware.files, imported.entry, units, progress, signal);
              motorNotice = " Automatic motor setup did not compile. The mounting repairs were applied.";
            }
          }
          const replacement = rebuilt.model || loadCompiled(physics, rebuilt.binary);
          finalBinary = rebuilt.binary;
          candidate.delete();
          candidate = replacement;
          imported.files = rebuilt.imported.files;
          if (needsContacts) imported.notice += contactNotice;
          imported.notice += motorNotice;
          if (originRemoved) imported.notice += " Removed the CAD origin cube.";
          if (chassisReleased) imported.notice += " Chassis is free to settle under gravity.";
          if (platesJoined) imported.notice += " Joined both intake plates to the deployment hinge.";
          if (hardware.count) imported.notice += " Attached " + hardware.count + " parts to matching shafts.";
          if (fixtures.count) imported.notice += " Fixed " + fixtures.count + " parts with fixture, chain, or sprocket mounting repairs.";
        } catch (error) {
          if (signal.aborted) throw error;
          if (needsContacts && (originRemoved || chassisReleased || platesJoined || hardware.count || fixtures.count || drives.notice)) {
            const fallback = await compileInBackground(contactModel.files, imported.entry, units, progress, signal);
            const replacement = fallback.model || loadCompiled(physics, fallback.binary);
            finalBinary = fallback.binary;
            candidate.delete();
            candidate = replacement;
            imported.files = fallback.imported.files;
            imported.notice += contactNotice;
          }
          if (!hardware.count && !fixtures.count && !drives.notice) throw error;
          if (drives.notice) imported.notice += " Automatic motor or attachment setup could not compile. Use Motor controls to set up the drive.";
          else imported.notice += " Automatic shaft attachment could not compile. Use Attach to shaft or parent.";
        }
      }
      progress("Drawing the model…");
      await new Promise(resolve => requestAnimationFrame(() => requestAnimationFrame(resolve)));
      signal.throwIfAborted();
      const opening = candidate;
      candidate = null;
      lightweightView = lightweight;
      openProject(imported.files, imported.entry, label, false, opening);
      message(imported.notice + (lightweight ? " Lightweight display is on." : ""));
      writeImportCache(cacheKey, imported, finalBinary);
    } finally {
      candidate?.delete();
    }
  },
});
byId("save").onclick = () => {
  if (!files) return;
  const url = URL.createObjectURL(new Blob([saveZip(files, entry)], {type: "application/zip"}));
  const link = document.createElement("a");
  link.href = url;
  const projectName = byId("title").textContent.trim()
    .replace(/[^a-z0-9_-]+/gi, "-").replace(/^-+|-+$|-simulation$/gi, "");
  link.download = (projectName || "FRC") + "-simulation.zip";
  link.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
};
async function applyTransmission(fields, dialog, motor = false, belt = null, group = []) {
  let next = files;
  for (const driven of group.length ? group : [fields.driven.value]) {
    next = changeRatio(next, entry, fields.driver.value, driven, fields.ratio.value, fields.reverse.checked);
  }
  if (motor) next = addKraken(next, entry, fields.driver.value, fields.motorName.value, Number(fields.motorRatio.value), 40);
  if (belt) {
    const driver = physics.mj_name2id(model, physics.mjtObj.mjOBJ_JOINT.value, fields.driver.value);
    const driven = physics.mj_name2id(model, physics.mjtObj.mjOBJ_JOINT.value, fields.driven.value);
    const axis = new THREE.Vector3().fromArray(data.xaxis, driver * 3);
    const drivenAxis = new THREE.Vector3().fromArray(data.xaxis, driven * 3);
    if (Math.abs(axis.dot(drivenAxis)) <= .98) throw Error("Visible belt travel requires parallel pulley joints.");
    const delta = new THREE.Vector3().fromArray(data.xanchor, driven * 3)
      .sub(new THREE.Vector3().fromArray(data.xanchor, driver * 3));
    const pitchDiameter = Number(fields.beltDiameter.value);
    const teeth = fields.ratio.value.split(":").map(Number);
    const width = pitchDiameter * (1 + teeth[1] / teeth[0]) / 2000;
    if (delta.addScaledVector(axis, -delta.dot(axis)).length() <= width) {
      throw Error("The pulley pitch circles overlap. Enter the driving pulley’s pitch diameter or choose different joints.");
    }
    next = saveBeltMotion(next, entry, fields.driver.value, fields.driven.value, pitchDiameter, belt.body);
  }
  dialog?.close();
  if (await rebuildProject(next, "Applying the transmission ratio")) {
    message(motor ? "Belt and Kraken added. Set the motor voltage and press Run."
      : belt ? "Belt drive added. Press Run to see belt travel." : group.length ? "Ratio applied to " + group.length + " selected hinges." : "Ratio applied. Set the motor voltage and press Run.");
  } else {
    dialog?.showModal();
  }
}

ratioForm.onsubmit = async event => {
  event.preventDefault();
  try { await applyTransmission(ratioForm.elements); }
  catch (error) { message(String(error), true); }
};

const transmissionDialog = byId("joint-transmission");
const transmissionForm = byId("joint-transmission-form");

let settingUpBelt = false, motionBeltBody = null;
byId("setup-powered-belt").onclick = () => startBeltPicking({body:null});
byId("power-selected-belt").onclick = () => startBeltPicking({body:selectedPart});

function openJointTransmission(joint, belt = false, beltBody = null, driven = "") {
  settingUpBelt = belt;
  motionBeltBody = beltBody;
  byId("joint-transmission-title").textContent = belt ? "Set up powered belt" : "Add power transmission";
  byId("belt-motor-setup").hidden = !belt;
  const fields = transmissionForm.elements;
  for (const role of ["driver", "driven"]) {
    const options = [...ratioForm.elements[role].options].map(option => option.cloneNode(true));
    fields[role].replaceChildren(new Option("Unassigned", ""), ...options);
  }
  fields.driver.value = joint;
  fields.driven.value = driven;
  byId("single-driving-joint").hidden = belt;
  const endpoints = byId("picked-belt-joints");
  endpoints.hidden = !belt;
  endpoints.textContent = joint + " → " + driven;
  const existing = belt ? existingBeltSetup(files[entry], joint, driven, beltBody) : null;
  const existingRatio = Number.isFinite(existing?.ratio) && existing.ratio !== 0;
  fields.ratio.value = existingRatio ? Math.abs(existing.ratio) + ":1" : ratioForm.elements.ratio.value || "1:1";
  fields.reverse.checked = existingRatio ? existing.ratio < 0 : belt ? false : ratioForm.elements.reverse.checked;
  if (belt) fields.beltDiameter.value = Number.isFinite(existing.diameter) ? existing.diameter : 50;
  fields.addMotor.checked = false;
  fields.beltDiameter.disabled = !belt;
  const groupAvailable = !belt && selectedDriveJoints().length > 1;
  byId("transmission-group-option").hidden = !groupAvailable;
  fields.group.checked = groupAvailable;
  byId("joint-transmission-error").textContent = "";
  transmissionForm.onchange();
  transmissionDialog.showModal();
}

transmissionForm.onchange = () => {
  const {driver, driven, addMotor, motorName, motorRatio, group} = transmissionForm.elements;
  byId("single-driven-joint").hidden = settingUpBelt || group.checked;
  driven.disabled = group.checked;
  const withMotor = settingUpBelt && addMotor.checked;
  byId("belt-motor-fields").hidden = motorName.disabled = motorRatio.disabled = !withMotor;
  const save = byId("save-joint-transmission");
  const assigned = !!driver.value && (!!driven.value || group.checked);
  save.disabled = (settingUpBelt || group.checked) && !assigned;
  save.textContent = settingUpBelt ? "Add belt drive" : assigned ? "Add transmission" : "Save setup";
};
byId("cancel-joint-transmission").onclick = () => transmissionDialog.close();
transmissionForm.onsubmit = async event => {
  event.preventDefault();
  const fields = transmissionForm.elements;
  try {
    const group = fields.group.checked ? selectedDriveJoints().filter(name => name !== fields.driver.value) : [];
    if (group.length) checkUnassignedDrivenJoints(group);
    if (fields.driver.value && (fields.driven.value || group.length)) {
      await applyTransmission(fields, transmissionDialog, settingUpBelt && fields.addMotor.checked,
        settingUpBelt ? {body:motionBeltBody} : null, group);
      return;
    }
    for (const role of ["driver", "driven", "ratio"]) ratioForm.elements[role].value = fields[role].value;
    ratioForm.elements.reverse.checked = fields.reverse.checked;
    transmissionDialog.close();
    message("Transmission choices kept in the form. Assign both joints to apply a ratio.");
  } catch (error) {
    if (!transmissionDialog.open) transmissionDialog.showModal();
    byId("joint-transmission-error").textContent = error.message || String(error);
  }
};

function partId(name) {
  return name ? physics.mj_name2id(model, physics.mjtObj.mjOBJ_BODY.value, name) : -1;
}

function partDescription(name) {
  const id = partId(name);
  if (id < 1) return "";
  if (model.body_jntnum[id]) {
    const joint = model.jnt_type[model.body_jntadr[id]];
    return ["Free body", "Ball joint", "Slider", "Hinge"][joint] || "Jointed";
  }
  let parent = model.body_parentid[id];
  while (parent > 0) {
    if (model.body_jntnum[parent]) return "Moves with its parent";
    parent = model.body_parentid[parent];
  }
  return "Fixed";
}

function selectedMotorName(name) {
  return ("Kraken_" + name.replace(/[^A-Za-z0-9_]/g, "_")).slice(0, 80);
}

function drivingHinge(name) {
  if (!name) return null;
  const expected = selectedMotorName(name);
  let motor = physics.mj_name2id(model, physics.mjtObj.mjOBJ_ACTUATOR.value, expected);
  if (motor < 0 && actuatorAliases.has(expected)) motor = physics.mj_name2id(model, physics.mjtObj.mjOBJ_ACTUATOR.value, actuatorAliases.get(expected));
  if (motor >= 0) {
    const joint = model.actuator_trnid[motor * 2];
    const jointName = physics.mj_id2name(model, physics.mjtObj.mjOBJ_JOINT.value, joint);
    if (jointName && isDriveHinge(joint)) return jointName;
  }
  for (let id = partId(name); id > 0; id = model.body_parentid[id]) {
    if (!model.body_jntnum[id]) continue;
    const start = model.body_jntadr[id], end = start + model.body_jntnum[id];
    for (let i = start; i < end; i++) {
      if (!isDriveHinge(i)) continue;
      const joint = physics.mj_id2name(model, physics.mjtObj.mjOBJ_JOINT.value, i);
      if (joint) return joint;
    }
    return null;
  }
  return null;
}

function buildTransmissionPicker() {
  const parts = new Map();
  const drivetrain = /gear|pulley|sprocket|shaft|kraken|motor|belt/i;
  for (const {i, body} of drawn) {
    if (body <= 0) continue;
    const bodyName = physics.mj_id2name(model, physics.mjtObj.mjOBJ_BODY.value, body);
    const geomName = physics.mj_id2name(model, physics.mjtObj.mjOBJ_GEOM.value, i);
    const meshId = model.geom_type[i] === 7 ? model.geom_dataid[i] : -1;
    const meshName = meshId >= 0 ? physics.mj_id2name(model, physics.mjtObj.mjOBJ_MESH.value, meshId) : "";
    const label = [bodyName, geomName, meshName].find(value => drivetrain.test(value || ""));
    if (label && bodyName) parts.set(bodyName, label);
  }
  const motorsFound = [...parts].filter(([name, label]) =>
    /kraken.*(?:x60|motor)|brushless.motor/i.test(name + " " + label) && !/coupler|mount|bracket/i.test(name));
  byId("motor-form").elements.source.replaceChildren(new Option("Choose a motor", ""),
    ...motorsFound.map(([name, label]) => new Option(label.replaceAll("_", " "), name)),
    new Option("Add a Kraken X60 without a CAD motor", "__new_kraken__"));
  const stageParts = [...parts].filter(([name, label]) => /gear|pulley|sprocket|belt/i.test(name + " " + label));
  const stagePicker = byId("detected-stages");
  stagePicker.replaceChildren(new Option("Choose a transmission part", ""),
    ...stageParts.map(([name, label]) => new Option(label.replaceAll("_", " "), name)));
  stagePicker.disabled = !stageParts.length;
  stagePicker.onchange = () => {
    if (!stagePicker.value) return;
    setSelectionMode(true);
    selectPart(stagePicker.value);
    byId("part-selection").scrollIntoView({block:"nearest"});
  };
  byId("detected-motors").replaceChildren(...motorsFound.map(([name, label]) => {
    const row = document.createElement("li");
    const button = document.createElement("button");
    button.type = "button";
    const expected = selectedMotorName(name);
    const assigned = [expected, actuatorAliases.get(expected)].filter(Boolean).some(candidate =>
      physics.mj_name2id(model, physics.mjtObj.mjOBJ_ACTUATOR.value, candidate) >= 0);
    button.textContent = (assigned ? "Select " : "Set up ") + label.replaceAll("_", " ");
    button.onclick = () => {
      setSelectionMode(true);
      selectPart(name);
      if (!assigned) openMotorForm(null, name);
    };
    row.append(button);
    return row;
  }));
  const hasLoopMarkers = [...editableParts.keys()].some(name => /loop_closure/i.test(name));
  const warning = byId("detected-loop-warning");
  warning.hidden = !hasLoopMarkers;
  warning.textContent = "The export contains loop-closure markers. Check those attachments before running. A marker alone does not restore its original mate.";
  const shaftCount = rollerShafts().length;
  byId("set-shaft-hinges").hidden = !shaftCount;
  byId("set-shaft-hinges").textContent = "Set " + shaftCount + " roller shaft" + (shaftCount === 1 ? "" : "s") + " to Local Y hinges";
  byId("detected-drive").hidden = !motorsFound.length && !stageParts.length && !hasLoopMarkers && !shaftCount;
  byId("detected-drive-summary").textContent = motorsFound.length + " motors and " + stageParts.length + " transmission parts detected";
  const picker = byId("transmission-part");
  const choices = new Map(parts);
  for (let i = 0; i < model.njnt; i++) {
    if (!isDriveHinge(i)) continue;
    const name = physics.mj_id2name(model, physics.mjtObj.mjOBJ_BODY.value, model.jnt_bodyid[i]);
    if (name && !choices.has(name)) choices.set(name, name);
  }
  const options = [...choices].sort((a, b) => a[1].localeCompare(b[1])).map(([name, label]) => {
    const hinge = drivingHinge(name);
    return new Option(label.replaceAll("_", " ") + (hinge ? " · " + hinge : ""), name);
  });
  picker.replaceChildren(new Option("Choose a part or select it in the view", ""), ...options);
}
byId("transmission-part").onchange = event => {
  const name = event.target.value;
  if (!name) return;
  setSelectionMode(true);
  selectPart(name);
  byId("part-selection").scrollIntoView({block:"nearest"});
};

function shaftNames(model, parts, rollersOnly = false) {
  const shaft = /(?:^|[^a-z])(?:shaft|axle)(?:$|[^a-z])/i;
  const hardware = /screw|bolt|nut|mount|spacer|coupler|collar|bearing|support|retainer|loop_closure/i;
  const isShaft = name => {
    const words = (name || "").replace(/([a-z])([A-Z])/g, "$1 $2");
    const motorOutput = /(?:motor|kraken)[_ -]*(?:output|spindle)(?:$|[^a-z])/i.test(words);
    return (shaft.test(words) || motorOutput) && !hardware.test(words) &&
      !/housing|stator|motor_case|gearbox_case/i.test(words);
  };
  const meshHints = new Map();
  if (!rollersOnly) for (let i = 0; i < model.ngeom; i++) {
    const id = model.geom_bodyid[i], group = model.geom_group[i];
    if (!id || group === 3 || group === 4) continue;
    const previous = meshHints.get(id) || {visible:0, shafts:0};
    previous.visible++;
    const geomName = physics.mj_id2name(model, physics.mjtObj.mjOBJ_GEOM.value, i);
    const meshName = model.geom_type[i] === 7
      ? physics.mj_id2name(model, physics.mjtObj.mjOBJ_MESH.value, model.geom_dataid[i]) : "";
    if (isShaft(geomName) || isShaft(meshName)) previous.shafts++;
    meshHints.set(id, previous);
  }
  return [...parts.keys()].filter(name => {
    const id = physics.mj_name2id(model, physics.mjtObj.mjOBJ_BODY.value, name);
    if (id <= 0 || hardware.test(name)) return false;
    const hint = meshHints.get(id);
    const matches = rollersOnly ? /^(?:cad_\d+_)?(?:wheel|roller)[_ -]+shaft(?:[_ -]|$)/i.test(name) :
      isShaft(name) || (hint?.visible === 1 && hint.shafts === 1);
    return matches && (!model.body_jntnum[id] ||
      (model.body_jntnum[id] === 1 && isDriveHinge(model.body_jntadr[id], model)));
  });
}

function rollerShafts() {
  return shaftNames(model, editableParts, true);
}

function shaftBounds(model, body) {
  const bounds = new THREE.Box3();
  for (let i = 0; i < model.ngeom; i++) {
    const group = model.geom_group[i];
    if (model.geom_bodyid[i] !== body || group === 3 || group === 4 || model.geom_type[i] === 0) continue;
    const a = i * 6, q = i * 4;
    const center = new THREE.Vector3().fromArray(model.geom_aabb, a);
    const half = new THREE.Vector3().fromArray(model.geom_aabb, a + 3);
    const rotation = new THREE.Quaternion(model.geom_quat[q+1], model.geom_quat[q+2], model.geom_quat[q+3], model.geom_quat[q]);
    const transform = new THREE.Matrix4().makeRotationFromQuaternion(rotation)
      .setPosition(new THREE.Vector3().fromArray(model.geom_pos, i * 3));
    bounds.union(new THREE.Box3(center.clone().sub(half), center.add(half)).applyMatrix4(transform));
  }
  return bounds;
}

function joinIntakePivotPlates(files, entry, candidate) {
  const parts = jointEditParts(files, entry);
  const plateNames = ["intake_plate", "intake_plate_1"];
  const primaryName = plateNames.find(name => parts.get(name)?.joints[0]?.getAttribute("name") === "pivot");
  if (!primaryName) return files;
  const followerName = plateNames.find(name => name !== primaryName);
  const primary = parts.get(primaryName), follower = parts.get(followerName);
  if (primary?.joints.length !== 1 || primary.joints[0].getAttribute("name") !== "pivot" ||
      follower?.joints.length !== 1 || !/^revolute_\d+$/.test(follower.joints[0].getAttribute("name"))) return files;
  const plateMesh = ':scope > geom[mesh="Intake_Plate"]';
  if (!primary.body.querySelector(plateMesh) || !follower.body.querySelector(plateMesh)) return files;

  const bodyId = name => physics.mj_name2id(candidate, physics.mjtObj.mjOBJ_BODY.value, name);
  const driver = bodyId(primaryName), driven = bodyId(followerName);
  if (driver < 0 || driven < 0) return files;
  const pivot = candidate.body_jntadr[driver], passive = candidate.body_jntadr[driven];
  if (!isDriveHinge(pivot, candidate) || !isDriveHinge(passive, candidate)) return files;
  const carrier = candidate.body_weldid[candidate.body_parentid[driver]];
  if (carrier !== candidate.body_weldid[candidate.body_parentid[driven]]) return files;
  const pose = new physics.MjData(candidate);
  try {
    physics.mj_kinematics(candidate, pose);
    const axis = new THREE.Vector3().fromArray(pose.xaxis, pivot * 3);
    const passiveAxis = new THREE.Vector3().fromArray(pose.xaxis, passive * 3);
    const separation = new THREE.Vector3().fromArray(pose.xanchor, passive * 3)
      .sub(new THREE.Vector3().fromArray(pose.xanchor, pivot * 3));
    if (Math.abs(axis.dot(passiveAxis)) < .999 || separation.cross(axis).length() > .002) return files;
    const {position, orientation:q} = relativeBodyPose(pose, driven, driver);
    try {
      return attachHardware(files, entry, followerName, primaryName,
        position.toArray(), [q.w, q.x, q.y, q.z], {lockHinge:true});
    } catch (error) {
      if (error.message.includes("joint is used")) return files;
      throw error;
    }
  } finally { pose.delete(); }
}

function connectIntakePinion(result, entry, candidate) {
  const {files, notice} = result;
  const pinion = "16t_steel_spur_gear__20_dp__1_2__width__splinexs_bore_";
  const drive = "left_pully_shaft_joint", motor = "Roller_Kraken_3";
  const parts = jointEditParts(files, entry);
  const part = parts.get(pinion);
  if (!part || part.joints.length || part.body.parentElement.getAttribute("name") !== "l_m_mount" ||
      !part.body.querySelector(':scope > inertial[mass]')) return result;
  const documents = modelDocuments(files, entry);
  const motors = [...documents.values()].flatMap(xml => [...xml.querySelectorAll("actuator > [joint]")]);
  const actuator = motors.find(node => node.getAttribute("name") === motor &&
    node.getAttribute("joint") === drive && Number(node.getAttribute("gear")) === 46 / 16);
  if (!actuator || motors.some(node => node !== actuator && node.getAttribute("joint") === drive) ||
      [...documents.values()].some(xml => [...xml.querySelectorAll("equality > joint[joint1]")]
        .some(node => node.getAttribute("joint1") === drive))) return result;
  const id = physics.mj_name2id(candidate, physics.mjtObj.mjOBJ_BODY.value, pinion);
  const driven = physics.mj_name2id(candidate, physics.mjtObj.mjOBJ_JOINT.value, drive);
  if (id < 0 || !isDriveHinge(driven, candidate)) return result;
  const state = new physics.MjData(candidate);
  try {
    physics.mj_kinematics(candidate, state);
    const axis = new THREE.Vector3(state.xmat[9*id+1], state.xmat[9*id+4], state.xmat[9*id+7]);
    const alignment = axis.dot(new THREE.Vector3().fromArray(state.xaxis, 3*driven));
    if (Math.abs(alignment) < .99) return result;
    const joint = pinion + "_joint";
    let next = setJoint(files, entry, pinion, "fixed", "hinge", "0 1 0", "0 0 0");
    next = changeRatio(next, entry, joint, drive, "16:46", alignment > 0);
    next = retargetMotor(next, entry, motor, joint, alignment > 0 ? -1 : 1);
    return {files:next, notice:notice + " Connected the roller Kraken to its 16T pinion and 46T driven gear."};
  } finally { state.delete(); }
}

function tuneImportedIntakeDrivetrain(result, entry) {
  const documents = modelDocuments(result.files, entry);
  const mesh = "16t_steel_spur_gear__20_dp__1_2__width__splinexs_bore_";
  const pinion = mesh + "_joint";
  const driven = "left_pully_shaft_joint";
  const usesCadPinion = [...documents.values()].some(xml =>
    xml.querySelector('actuator > general[name="Roller_Kraken_3"][joint="' + pinion + '"]'));
  if (!usesCadPinion) return result;
  const shaft = "wheel_shaft_1_2__hex__30_375_in_";
  const names = new Set([pinion, driven, ...["", "_1", "_2", "_3", "_4"].map(suffix => shaft + suffix + "_joint")]);
  let next = result.files;
  for (const [path, xml] of documents) {
    const generated = [...xml.querySelectorAll('body > joint[type="hinge"][damping]')].filter(joint =>
      names.has(joint.getAttribute("name")) && Number(joint.getAttribute("damping")) === .02 &&
      joint.getAttribute("name") === joint.parentElement.getAttribute("name") + "_joint");
    if (!generated.length) continue;
    // The generic hinge damping was much too high for a fast roller drivetrain.
    for (const joint of generated) joint.setAttribute("damping", ".002");
    next = {...next, [path]: strToU8(new XMLSerializer().serializeToString(xml))};
  }
  return next === result.files ? result : {files:next,
    notice:result.notice + " Reduced default roller shaft drag. Bearing losses are estimated."};
}

function prepareImportedDrives(files, entry, candidate, pivotRatio) {
  const staged = prepareIntakeDrives(files, entry, candidate, pivotRatio);
  const intake = tuneImportedIntakeDrivetrain(connectIntakePinion(staged, entry, candidate), entry);
  const docs = modelDocuments(intake.files, entry);
  const disabled = disabledAutoMotors(docs.get(entry));
  const powered = new Set(), coupled = new Set(), motorNames = new Set();
  const parts = jointEditParts(intake.files, entry);
  for (const xml of docs.values()) {
    for (const motor of xml.querySelectorAll("actuator > *")) {
      powered.add(motor.getAttribute("joint"));
      motorNames.add(motor.getAttribute("name"));
    }
    for (const relation of xml.querySelectorAll("equality > joint")) {
      coupled.add(relation.getAttribute("joint1"));
      coupled.add(relation.getAttribute("joint2"));
    }
  }
  const tokens = name => name.replace(/([a-z])([A-Z])/g, "$1 $2").toLowerCase().split(/[^a-z0-9]+/);
  const purpose = name => tokens(name).find(token => /^(pivot|deploy|deployment|tilt|swing|arm)$/.test(token))
    ?.replace("deployment", "deploy");
  const side = name => tokens(name).find(token => /^(left|right)$/.test(token));
  const hinges = [...parts].flatMap(([bodyName, {body, joints}]) => {
    const joint = joints[0]?.getAttribute("name");
    const label = bodyName + " " + joint;
    if (joints.length !== 1 || !joint ||
        tokens(label).some(token => /^(shaft|pinion|gear|pulley|sprocket|roller|motor)$/.test(token))) return [];
    const id = physics.mj_name2id(candidate, physics.mjtObj.mjOBJ_JOINT.value, joint);
    return isDriveHinge(id, candidate) ? [{joint, label, id, mount:body.parentElement}] : [];
  });
  let next = intake.files, notice = intake.notice;
  // Snapshot the authored drives, so two recognized housings may power one hinge.
  for (const [name, {body}] of parts) {
    const words = tokens(name);
    if (!words.includes("kraken") || !words.includes("x60") || !purpose(name) ||
        words.some(token => /^(shaft|coupler|spline|pinion|gear|mount|plate|bracket|bearing|pulley|sprocket)$/.test(token))) continue;
    const choices = hinges.filter(({label}) => purpose(name) === purpose(label) &&
      (!side(name) || !side(label) || side(name) === side(label)));
    const exactSide = choices.filter(({label}) => side(name) && side(name) === side(label));
    const matches = exactSide.length ? exactSide : choices.length ? choices : hinges.filter(({mount, label}) =>
      mount.tagName === "body" && mount === body.parentElement && !purpose(label));
    const motorName = "Auto_Kraken_" + name.replace(/[^a-z0-9_]+/gi, "_");
    if (motorNames.has(motorName) || disabled.has(motorName)) continue;
    if (matches.length !== 1) {
      notice += " Choose a powered hinge for " + name + ".";
      continue;
    }
    const {joint, id} = matches[0];
    if (powered.has(joint)) continue;
    if (coupled.has(joint) || candidate.jnt_actfrclimited[id]) {
      notice += " Review the transmission or torque limit before assigning " + name + " to " + joint + ".";
      continue;
    }
    const reduction = pivotRatio ?? 1;
    next = addKraken(next, entry, joint, motorName, reduction, 40);
    if (candidate.jnt_limited[id] && candidate.jnt_range[2 * id + 1] <= 0) {
      next = retargetMotor(next, entry, motorName, joint, -reduction);
    }
    notice += " Connected " + name + " to " + joint + " at " +
      (pivotRatio === null ? "provisional 1:1. Set the actual reduction in Edit motor." : reduction + ":1 total reduction.");
  }
  return {files:next, notice};
}

function prepareIntakeDrives(files, entry, model, pivotRatio) {
  const unchanged = {files, notice:""};
  const bodies = new Set(jointEditParts(files, entry).keys());
  const intakeBodies = ["intake_plate", "l_m_mount", "left_pully_shaft", "left_pivot_shaft",
    "kraken_x60_brushless_motor", "kraken_x60_brushless_motor_1", "kraken_x60_brushless_motor_2",
    "maxplanetary_input_slice", "maxplanetary_input_slice_1"];
  if (!intakeBodies.every(name => bodies.has(name))) return unchanged;

  const rollerPrefix = "wheel_shaft_1_2__hex__30_375_in_";
  const rollerBodies = ["", "_1", "_2", "_3", "_4"].map(suffix => rollerPrefix + suffix);
  if (!rollerBodies.every(name => bodies.has(name))) return unchanged;

  const pivot = "pivot";
  const rollerDrive = "left_pully_shaft_joint";
  const rollers = rollerBodies.map(name => name + "_joint");
  const IDs = new Map([pivot, rollerDrive, ...rollers].map(name =>
    [name, physics.mj_name2id(model, physics.mjtObj.mjOBJ_JOINT.value, name)]));
  if ([...IDs.values()].some(id => !isDriveHinge(id, model))) return unchanged;
  const pivotBody = physics.mj_id2name(model, physics.mjtObj.mjOBJ_BODY.value, model.jnt_bodyid[IDs.get(pivot)]);
  if (!["intake_plate", "intake_plate_1"].includes(pivotBody)) return unchanged;

  const documents = modelDocuments(files, entry);
  const pivotMotors = ["Pivot_Kraken_1", "Pivot_Kraken_4"];
  const pivotId = IDs.get(pivot);
  const negativeTravel = model.jnt_limited[pivotId] &&
    Math.abs(model.jnt_range[2 * pivotId]) > Math.abs(model.jnt_range[2 * pivotId + 1]);

  const pivotReduction = pivotRatio ?? 100;
  const motorJoints = new Set(), occupied = new Set(), namedMotors = new Set();
  const disabled = disabledAutoMotors(documents.get(entry));
  for (const xml of documents.values()) {
    for (const motor of xml.querySelectorAll("actuator > *")) {
      motorJoints.add(motor.getAttribute("joint"));
      namedMotors.add(motor.getAttribute("name"));
    }
    for (const relation of xml.querySelectorAll("equality > joint")) {
      occupied.add(relation.getAttribute("joint1"));
      occupied.add(relation.getAttribute("joint2"));
    }
  }
  let next = files, notice = "";
  const root = documents.get(entry);
  const legacyPivot = root.querySelector('actuator > general[name="pivot"][joint="left_pivot_shaft_joint"][gear="1"]');
  const repairsLegacyPivot = legacyPivot && pivotMotors.every(name => disabled.has(name));
  if (!motorJoints.has(pivot) && !occupied.has(pivot) && pivotMotors.every(name =>
      !namedMotors.has(name) && (repairsLegacyPivot || !disabled.has(name)))) {
    if (repairsLegacyPivot) {
      next = deleteMotor(next, entry, "pivot");
      const repaired = modelDocuments(next, entry).get(entry);
      const record = repaired.querySelector('custom > text[name="frc_disabled_auto_motors"]');
      record.setAttribute("data", JSON.stringify([...disabledAutoMotors(repaired)]
        .filter(name => !pivotMotors.includes(name))));
      const option = repaired.querySelector('option[integrator="discrete"][timestep="0.00025"]');
      if (option && repaired.querySelector('body[name="foam_piece"] > flexcomp')) {
        option.setAttribute("timestep", ".001");
        notice += " Applied the tested 1 ms step for this saved intake.";
      }
      next = {...next, [entry]: strToU8(new XMLSerializer().serializeToString(repaired))};
      notice += " Replaced the motor on the uncoupled pivot shaft.";
    }
    // The CAD placeholder limits the total hinge effort to 1 N·m.
    for (const [path, xml] of modelDocuments(next, entry)) {
      const hinge = xml.querySelector('body[name="' + pivotBody + '"] > joint[name="pivot"]');
      if (hinge?.getAttribute("actuatorfrcrange")?.trim().split(/\s+/).join(" ") === "-1 1") {
        hinge.removeAttribute("actuatorfrcrange");
        hinge.removeAttribute("actuatorfrclimited");
        next = {...next, [path]: strToU8(new XMLSerializer().serializeToString(xml))};
      }
    }
    const deployGear = negativeTravel ? -pivotReduction : pivotReduction;
    for (const name of pivotMotors) {
      next = addKraken(next, entry, pivot, name, pivotReduction, 40);
      if (deployGear < 0) next = retargetMotor(next, entry, name, pivot, deployGear);
    }
    notice += " Added two pivot Krakens at " + pivotReduction + ":1 total reduction.";
  }
  const savedPivotMotors = [...documents.values()].flatMap(xml =>
    [...xml.querySelectorAll('actuator > general[joint="pivot"]')].filter(motor =>
      pivotMotors.includes(motor.getAttribute("name"))));
  const pointsIntoShortStop = pivotBody === "intake_plate_1" && negativeTravel &&
    savedPivotMotors.every(motor => [25, 100].includes(Number(motor.getAttribute("gear"))));
  if (savedPivotMotors.length === pivotMotors.length &&
      (pivotRatio !== null || pointsIntoShortStop || savedPivotMotors.every(motor => Math.abs(Number(motor.getAttribute("gear"))) === 25))) {
    for (const motor of savedPivotMotors) {
      const direction = pointsIntoShortStop ? -1 : Math.sign(Number(motor.getAttribute("gear")));
      next = retargetMotor(next, entry, motor.getAttribute("name"), pivot, direction * pivotReduction);
    }
    notice += " Updated the saved pivot motors to " + pivotReduction + ":1 total reduction.";
  }
  const motorName = "Roller_Kraken_3";
  if (!namedMotors.has(motorName) && !disabled.has(motorName) && [rollerDrive, ...rollers].every(name => !motorJoints.has(name) && !occupied.has(name))) {
    const kinematics = new physics.MjData(model);
    try {
      physics.mj_kinematics(model, kinematics);
      const axis = name => new THREE.Vector3().fromArray(kinematics.xaxis, IDs.get(name) * 3);
      const shaftsAligned = rollers.every(name => Math.abs(axis(rollerDrive).dot(axis(name))) > .99);
      if (shaftsAligned) {
        next = addKraken(next, entry, rollerDrive, motorName, 46 / 16, 40);
        const [inputRoller, , frontRoller] = rollers;
        next = changeRatio(next, entry, rollerDrive, inputRoller, "1:1", axis(rollerDrive).dot(axis(inputRoller)) < 0);
        for (const name of rollers.slice(1)) {
          const oppositeAxes = axis(inputRoller).dot(axis(name)) < 0;
          next = changeRatio(next, entry, inputRoller, name, "1:1", oppositeAxes !== (name === frontRoller));
        }
        notice += " Added the roller Kraken with the 16:46 reduction and roller transmission.";
      }
    } finally {
      kinematics.delete();
    }
  }
  return {files:next, notice};
}

function prepareShaftHardware(sourceFiles, sourceEntry, model) {
  const parts = jointEditParts(sourceFiles, sourceEntry);
  const bodyId = name => physics.mj_name2id(model, physics.mjtObj.mjOBJ_BODY.value, name);
  const shafts = shaftNames(model, parts).flatMap(name => {
    const id = bodyId(name);
    if (!model.body_jntnum[id]) return [];
    const bounds = shaftBounds(model, id);
    return bounds.isEmpty() ? [] : [{name, id, bounds, joint:model.body_jntadr[id]}];
  });
  if (!shafts.length) return {files:sourceFiles, count:0};
  const pose = new physics.MjData(model);
  let files = sourceFiles, count = 0;
  try {
    physics.mj_kinematics(model, pose);
    for (const [name, part] of parts) {
      const numberedRollerWheel = Boolean(part.body.querySelector(
        ':scope > geom[mesh="WCP_0353_001_Rev2"], :scope > geom[mesh="WCP_0354_001_Rev2_1"]'));
      const drivePart = numberedRollerWheel ||
        /(?:^|[^a-z])(?:wheel|pulley|sprocket|gear|hub|coupler|collar)(?:$|[^a-z])/i.test(name);
      const keyedSpacer = /spacer/i.test(name) && /hex|keyed|spline/i.test(name);
      if ((!drivePart && !keyedSpacer) ||
          /shaft|axle|bearing|mount|motor|guard|housing|gearbox|belt|chain/i.test(name) ||
          (/plate/i.test(name) && !/sprocket|gear/i.test(name))) continue;
      const id = bodyId(name);
      if (id <= 0 || model.body_jntnum[id] > 1) continue;
      const joint = model.body_jntadr[id];
      const namedJoint = part.joints[0]?.getAttribute("name") || "";
      const keyed = numberedRollerWheel || /hex|keyed|spline/i.test(name);
      const lockHinge = model.body_jntnum[id] === 1 && model.jnt_type[joint] === 3 && keyed &&
        /^(?:pin_slot|cylindrical)_\d+_1$/.test(namedJoint);
      if (model.body_jntnum[id] && !lockHinge) continue;
      let parent = model.body_parentid[id];
      const parentName = physics.mj_id2name(model, physics.mjtObj.mjOBJ_BODY.value, parent) || "";
      if (lockHinge && namedJoint === parentName + "_1") parent = model.body_parentid[parent];
      const currentRoot = model.body_weldid[id];
      // A URDF mate tree can put a wheel under the neighboring roller.
      const carrier = shafts.some(shaft => shaft.id === currentRoot)
        ? model.body_weldid[model.body_parentid[currentRoot]] : lockHinge ? model.body_weldid[parent] : currentRoot;
      const bounds = shaftBounds(model, id);
      if (bounds.isEmpty()) continue;
      const center = bounds.getCenter(new THREE.Vector3());
      const size = bounds.getSize(new THREE.Vector3());
      const dimensions = [0, 1, 2].sort((a, b) => size.getComponent(a) - size.getComponent(b));
      const diskAxis = size.getComponent(dimensions[0]) < .65 * size.getComponent(dimensions[1])
        ? dimensions[0] : -1;
      const matches = shafts.flatMap(shaft => {
        const sameCarrier = model.body_weldid[model.body_parentid[shaft.id]] === carrier;
        if (!sameCarrier && (!keyed || (!lockHinge && diskAxis < 0))) return [];
        const relative = relativeBodyPose(pose, id, shaft.id);
        const point = center.clone().applyQuaternion(relative.orientation).add(relative.position);
        const axis = new THREE.Vector3().fromArray(model.jnt_axis, shaft.joint * 3);
        const offset = point.clone().sub(new THREE.Vector3().fromArray(model.jnt_pos, shaft.joint * 3));
        const radial = offset.addScaledVector(axis, -offset.dot(axis)).length();
        if (radial > (sameCarrier ? .002 : .00075)) return [];
        const localAxis = axis.clone().applyQuaternion(relative.orientation.clone().invert());
        if (lockHinge && Math.abs(localAxis.dot(new THREE.Vector3().fromArray(model.jnt_axis, joint * 3))) < .99) return [];
        if (!sameCarrier && !lockHinge && Math.abs(localAxis.getComponent(diskAxis)) < .99) return [];
        const projectedHalf = (box, direction) => box.getSize(new THREE.Vector3()).dot(
          new THREE.Vector3(Math.abs(direction.x), Math.abs(direction.y), Math.abs(direction.z))) / 2;
        const axialDistance = Math.abs(point.clone().sub(shaft.bounds.getCenter(new THREE.Vector3())).dot(axis));
        const overlap = projectedHalf(shaft.bounds, axis) + projectedHalf(bounds, localAxis) - axialDistance;
        return overlap >= (sameCarrier ? -.002 : .001)
          ? [{shaft, relative}] : [];
      });
      if (matches.length !== 1) continue;
      const [{shaft, relative}] = matches;
      if (shaft.id === currentRoot) continue;
      const q = relative.orientation;
      const attached = attachHardware(files, sourceEntry, name, shaft.name, relative.position.toArray(), [q.w, q.x, q.y, q.z], {keepChildren:true, lockHinge});
      if (attached === files) continue;
      files = attached;
      count++;
    }
  } finally {
    pose.delete();
  }
  return {files, count};
}

function prepareShaftHinges(sourceFiles, sourceEntry, model, rollersOnly = false, preserveJoints = false) {
  const parts = jointEditParts(sourceFiles, sourceEntry);
  let next = sourceFiles, changed = 0, skipped = 0, estimated = 0;
  for (const name of shaftNames(model, parts, rollersOnly)) {
    const id = physics.mj_name2id(model, physics.mjtObj.mjOBJ_BODY.value, name);
    const current = model.body_jntnum[id] ? "hinge" : "fixed";
    if (preserveJoints && current === "hinge") continue;
    const joint = model.body_jntadr[id];
    const axis = current === "hinge" ? new THREE.Vector3().fromArray(model.jnt_axis, joint * 3) : new THREE.Vector3();
    if (current === "hinge" && axis.distanceToSquared(new THREE.Vector3(0, 1, 0)) < 1e-10) continue;
    const bounds = shaftBounds(model, id);
    if (bounds.isEmpty()) { skipped++; continue; }
    const spans = bounds.getSize(new THREE.Vector3());
    if (current === "fixed") axis.setComponent(spans.x > spans.y && spans.x > spans.z ? 0 : spans.z > spans.y ? 2 : 1, 1);
    const rotate = new THREE.Quaternion().setFromUnitVectors(new THREE.Vector3(0, 1, 0), axis.normalize());
    const inverse = rotate.clone().invert();
    const vector = current === "hinge" ? new THREE.Vector3().fromArray(model.jnt_pos, joint * 3) :
      bounds.getCenter(new THREE.Vector3());
    const pivot = vector.applyQuaternion(inverse).toArray();
    const mass = Number(parts.get(name).body.querySelector(':scope > geom[type="box"][mass]')?.getAttribute("mass"));
    try {
      let revised = next;
      if (Math.abs(rotate.w) < .999999) {
        const quaternion = (array, offset) => new THREE.Quaternion(array[offset+1], array[offset+2], array[offset+3], array[offset]);
        const tuple = q => [q.w, q.x, q.y, q.z];
        revised = reframeShaft(revised, sourceEntry, name, {
          bodyQuaternion: tuple(quaternion(model.body_quat, id * 4).multiply(rotate)),
          inverseQuaternion: tuple(inverse),
          inertiaPosition: new THREE.Vector3().fromArray(model.body_ipos, id * 3).applyQuaternion(inverse).toArray(),
          inertiaDiagonal: Array.from(model.body_inertia.slice(id * 3, id * 3 + 3)),
          inertiaQuaternion: tuple(inverse.clone().multiply(quaternion(model.body_iquat, id * 4)))
        });
      }
      if (current === "fixed" && model.body_mass[id] <= 0) {
        const [width, depth, length] = spans.toArray().sort((a, b) => a - b).map(x => Math.max(x, .001));
        const radius = (width + depth) / 4;
        const estimate = Math.max(.005, Math.PI * radius ** 2 * length * 7850);
        const lateral = estimate * (3 * radius ** 2 + length ** 2) / 12;
        revised = seedShaftInertia(revised, sourceEntry, name, estimate, pivot,
          [lateral, estimate * radius ** 2 / 2, lateral]);
        estimated++;
      }
      next = setJoint(revised, sourceEntry, name, current, "hinge", "0 1 0", pivot.join(" "), mass);
      changed++;
    } catch {
      skipped++;
    }
  }
  return {files:next, changed, skipped, estimated};
}

byId("set-shaft-hinges").onclick = async () => {
  try {
    const result = prepareShaftHinges(files, entry, model, true);
    if (!result.changed) {
      message(result.skipped ? "Some shafts could not be safely reframed." : "No roller shaft axes need changing.");
      return;
    }
    if (await rebuildProject(result.files, "Setting roller shaft hinges")) {
      byId("show-joints").checked = true;
      byId("show-joints").dispatchEvent(new Event("change"));
      message("Set " + result.changed + " roller shaft joints to Local Y. " +
        (result.skipped ? result.skipped + " shafts could not be safely reframed. " : "") +
        "Save the MuJoCo ZIP to keep them.");
    }
  } catch (error) { message(error.message || String(error), true); }
};

const deletePartDialog = byId("delete-part-dialog");
let partToDelete = null, clickedShape = null;
byId("delete-shape").onclick = () => openDeleteDialog(true);
byId("detach-shape").onclick = async () => {
  if (!clickedShape || !selectedPart) return;
  try {
    const id = partId(clickedShape.body);
    const next = detachClickedShape(files, entry, clickedShape, {
      pos: data.xpos.slice(id * 3, id * 3 + 3),
      quat: data.xquat.slice(id * 4, id * 4 + 4)
    });
    if (await rebuildProject(next.files, "Detaching clicked shape")) {
      selectPart(next.name);
      message("Shape detached into its own fixed body. You can now delete that body or change its motion.");
    }
  } catch (error) { message(error.message || String(error), true); }
};
byId("delete-part").onclick = () => openDeleteDialog(false);

byId("delete-selected-parts").onclick = () => {
  const selected = [...selectedParts.values()];
  const whole = new Set(selected.filter(item => !item.shape).map(item => item.name));
  const covered = id => {
    for (; id > 0; id = model.body_parentid[id]) {
      const name = physics.mj_id2name(model, physics.mjtObj.mjOBJ_BODY.value, id);
      if (whole.has(name)) return true;
    }
    return false;
  };
  const bodies = [...whole].filter(name => !covered(model.body_parentid[partId(name)]));
  const shapes = selected.filter(item => item.shape && !covered(partId(item.name))).map(item => item.shape);
  partToDelete = {bodies, shapes};
  byId("delete-part-heading").textContent = "Delete selected parts?";
  byId("delete-part-description").textContent = "Remove " + bodies.length + " whole bodies and " + shapes.length + " individual shapes.";
  byId("delete-part-impact").textContent = "Whole-body deletion includes child bodies and their linked motors or constraints. Undo can restore the batch.";
  byId("delete-part-error").textContent = "";
  deletePartDialog.showModal();
};

function openDeleteDialog(onlyShape) {
  if (!selectedPart || (onlyShape && !clickedShape)) return;
  partToDelete = {name:selectedPart, shape:onlyShape ? clickedShape : null};
  const part = editableParts.get(selectedPart)?.body;
  byId("delete-part-heading").textContent = onlyShape ? "Delete clicked shape?" : "Delete whole body?";
  byId("delete-part-description").textContent = (onlyShape ? "Remove only the clicked shape from " : "Remove ") +
    selectedPart.replaceAll("_"," ") + ".";
  byId("delete-part-impact").textContent = onlyShape
    ? "The parent body and its other shapes will stay in the model."
    : "This removes " + (part?.querySelectorAll("body").length || 0)
      + " child bodies and " + (part?.querySelectorAll("geom").length || 0)
      + " shapes, plus any motors or constraints that reference them.";
  byId("delete-part-error").textContent = "";
  deletePartDialog.showModal();
}
byId("cancel-delete-part").onclick = () => deletePartDialog.close();
byId("delete-part-form").onsubmit = async event => {
  event.preventDefault();
  try {
    const batch = !!partToDelete.bodies;
    let next;
    if (batch) {
      next = deleteSelectedShapes(files, entry, partToDelete.shapes);
      for (const body of partToDelete.bodies) next = deletePart(next, entry, body);
    } else {
      next = partToDelete.shape ? deleteClickedShape(files, entry, partToDelete.shape) :
        deletePart(files, entry, partToDelete.name);
    }
    deletePartDialog.close();
    if (await rebuildProject(next, "Deleting selected geometry")) {
      message((batch ? "Selected parts deleted." : partToDelete.shape ? "Shape deleted." : "Part deleted.") + " Use Undo to restore the edit.");
    } else deletePartDialog.showModal();
  } catch (error) {
    if (!deletePartDialog.open) deletePartDialog.showModal();
    byId("delete-part-error").textContent = error.message || String(error);
  }
};

function selectionKey(name, shape = null) {
  return JSON.stringify([name, shape?.geom ?? null]);
}

function togglePart(name, shape = null, joint = null) {
  const key = selectionKey(name, shape);
  const bodyKey = selectionKey(name);
  const existing = selectedParts.has(key) ? key : selectedParts.has(bodyKey) ? bodyKey : null;
  if (!existing) {
    selectPart(name, shape, joint);
    return;
  }
  selectedParts.delete(existing);
  const active = selectedParts.get(selectionKey(selectedPart, clickedShape)) || [...selectedParts.values()].at(-1);
  selectPart(active?.name, active?.shape);
}

function selectPart(name, shape = null, joint = null) {
  const id = partId(name);
  if (id > 0) selectedParts.set(selectionKey(name, shape), {name, shape});
  else selectedParts.clear();
  clickedShape = shape;
  needsRender = true;
  selectedPart = id > 0 ? name : null;
  const bodies = new Set(), geometries = new Set();
  for (const item of selectedParts.values()) {
    if (item.shape) geometries.add(item.shape.geom);
    else bodies.add(partId(item.name));
  }
  for (const item of [...drawn, ...flexDrawn]) {
    const selected = bodies.has(item.body) || geometries.has(item.i);
    const active = item.body === id && (!shape || shape.geom === item.i);
    item.object.material.emissive.setHex(selected ? (active ? 0x3ddab7 : 0x116954) : 0x000000);
  }
  const summary = byId("part-selection-summary");
  summary.hidden = selectedParts.size < 2;
  summary.textContent = selectedParts.size + " parts selected. Attachment can apply to the group.";
  const viewportCount = byId("viewport-selection-count");
  viewportCount.hidden = !selectedParts.size;
  viewportCount.textContent = selectedParts.size + (selectedParts.size === 1 ? " selected part" : " selected parts");
  const section = byId("part-selection");
  section.hidden = !selectedPart;
  if (!selectedPart) return;
  const editable = Array.from(byId("cad-form").elements.part.options).some(option => option.value === name);
  byId("part-name").textContent = name.replace(/^cad_\d+_/, "").replaceAll("_", " ");
  byId("part-motion").textContent = visibleBelts.some(belt => belt.body === id) ? "Belt motion" : partDescription(name);
  if (isDriveHinge(model.body_jntadr[id])) byId("part-motion").textContent += " · " + jointAxisLabel(model.body_jntadr[id]);
  const importedMate = mateKind(physics.mj_id2name(model, physics.mjtObj.mjOBJ_JOINT.value, model.body_jntadr[id]));
  byId("fasten-mate").hidden = !importedMate;
  byId("keep-part-fixed").hidden = !!importedMate;
  byId("part-actions").hidden = !editable && !importedMate;
  byId("collision-add").hidden = !editableParts.has(name);
  byId("mark-solid").hidden = !editableParts.has(name);
  byId("delete-selected-parts").hidden = selectedParts.size < 2;
  byId("delete-part").hidden = !editableParts.has(name);
  byId("delete-shape").hidden = !shape || !editableParts.has(name);
  byId("detach-shape").hidden = byId("delete-shape").hidden;
  const pieceButton = byId("use-as-piece");
  const pieceHint = byId("use-as-piece-hint");
  const reason = id === foamBody ? "This is already the game piece. Use Move game piece to position it."
    : !editableParts.has(name) ? "This part cannot be edited in the model file."
    : "";
  pieceButton.disabled = !!reason;
  pieceHint.textContent = reason;
  pieceHint.hidden = !reason;
  byId("mark-solid").disabled = pendingCollisions.some(shape => shape.body === name && shape.markedSolid) ||
    partContacts(model, id).colliders.some(i =>
      physics.mj_id2name(model, physics.mjtObj.mjOBJ_GEOM.value, i)?.startsWith("frc_solid_"));
  const deformable = selectedDeformableParts();
  byId("deformation-form").hidden = !deformable.length;
  byId("wheel-durometer").hidden = deformable.some(part => partId(part) === foamBody);
  byId("wheel-shore-a").value = "";
  byId("deformation-modulus").value = pendingDeformations.get(name) ??
    wheelElasticModulus(editableParts.get(name)?.body) ?? (id === foamBody ? 42 : 160);
  const queueDeformation = byId("make-deformable");
  queueDeformation.disabled = deformable.every(part => pendingDeformations.has(part));
  queueDeformation.textContent = deformable.length > 1 ? "Queue " + deformable.length + " selected bodies" : "Queue deformation";
  byId("build-selected-deformation").hidden = !pendingDeformations.size;
  const hinge = joint || drivingHinge(name);
  const powerBelt = byId("power-selected-belt");
  const mesh = shape && model.geom_type[shape.geom] === 7
    ? physics.mj_id2name(model, physics.mjtObj.mjOBJ_MESH.value, model.geom_dataid[shape.geom]) : "";
  powerBelt.hidden = !/(?:^|[^a-z])belt(?:$|[^a-z])/i.test(name + " " + (mesh || ""));
  powerBelt.disabled = byId("setup-powered-belt").disabled;
  byId("add-joint-transmission").disabled = !hinge;
  byId("add-joint-transmission").onclick = () => openJointTransmission(hinge);
  byId("part-drive-actions").hidden = !ratioForm.elements.driver.options.length;
  const attachButton = byId("attach-hardware");
  const attachCount = new Set([...selectedParts.values()].map(item => item.name)).size;
  attachButton.hidden = attachCount < 2 && (!editableParts.has(name) ||
    (model.body_jntnum[id] !== 0 && !(model.body_jntnum[id] === 1 && ["hinge", "free"].includes(partKind(id)))));
  byId("attach-together").hidden = attachCount < 2;
  attachButton.textContent = attachCount > 1 ? "Attach selected parts to shaft or parent" : "Attach to shaft or parent";
  byId("part-drive-joint").textContent = hinge ? "Drive joint · " + hinge : "Choose an output hinge when adding a motor.";
  byId("selected-driver").disabled = byId("selected-driven").disabled = !hinge || byId("apply").disabled;
  if (!editable) byId("part-motion").textContent += " · Joint editing unavailable for this body";
  showAppliedSoftness(id);
}

function showAppliedSoftness(id) {
  const contacts = partContacts(model, id);
  const panel = byId("compliance-form");
  const field = byId("contact-profile");
  panel.hidden = !contacts.colliders.length;
  field.value = appliedContactProfile(model, contacts);
  byId("compliance-status").textContent = field.value
    ? field.selectedOptions[0].textContent + " applied. Reset keeps this setting."
    : "";
}

byId("compliance-form").onsubmit = event => {
  event.preventDefault();
  const profile = contactProfiles[byId("contact-profile").value];
  if (!selectedPart || !profile) return;
  try {
    const before = files;
    files = changeCompliance(physics, model, files, entry, partId(selectedPart), profile);
    recordEdit(before, "Contact softness");
    physics.mj_forward(model, data);
    needsRender = true;
    showAppliedSoftness(partId(selectedPart));
  } catch (error) {
    byId("compliance-status").textContent = error.message;
  }
};

function renderPhysicsSetup() {
  const contactBodies = new Set();
  for (let i = 0; i < model.ngeom; i++) {
    if (model.geom_bodyid[i] && (model.geom_contype[i] || model.geom_conaffinity[i])) {
      contactBodies.add(model.geom_bodyid[i]);
    }
  }
  for (let i = 0; i < model.npair; i++) {
    for (const geom of [model.pair_geom1[i], model.pair_geom2[i]]) {
      const body = model.geom_bodyid[geom];
      if (body) contactBodies.add(body);
    }
  }
  const motorCount = motors.filter(item => item.name !== "Foam_push_N").length;
  byId("setup-summary").textContent = model.njnt + " joints · " + motorCount
    + " actuators · " + contactBodies.size + " bodies with contact shapes";
  const next = [];
  if (!contactBodies.size) next.push("Add collision shapes to wheels, plates, and ramps.");
  if (!motorCount) next.push("Select a drive joint and assign its motor.");
  if (foamBody < 0) next.push("Add a foam roller if you want to test pickup.");
  byId("add-floor").hidden = groundedPlane() >= 0;
  byId("floor-contact").hidden = groundedPlane() < 0;
  const nextList = byId("setup-next");
  nextList.replaceChildren(...next.map(text => {
    const row = document.createElement("li");
    row.textContent = text;
    return row;
  }));
  nextList.hidden = !next.length;
  const list = byId("pending-collisions");
  list.replaceChildren(...pendingCollisions.map((shape, index) => {
    const item = document.createElement("li");
    const remove = document.createElement("button");
    remove.type = "button";
    remove.textContent = "Remove";
    remove.onclick = () => {
      pendingCollisions.splice(index, 1);
      renderPhysicsSetup();
      if (selectedPart) selectPart(selectedPart);
    };
    item.append(shape.body + " · " + shape.type, remove);
    return item;
  }));
  for (const [part, modulus] of pendingDeformations) {
    const item = document.createElement("li");
    const remove = document.createElement("button");
    remove.type = "button";
    remove.textContent = "Remove";
    remove.onclick = () => {
      pendingDeformations.delete(part);
      if (selectedPart === part) byId("make-deformable").disabled = false;
      renderPhysicsSetup();
    };
    item.append(part + " · " + modulus + " kPa", remove);
    list.append(item);
  }
  byId("build-selected-deformation").hidden = !pendingDeformations.size;
  list.hidden = byId("apply-collisions").hidden = !pendingCollisions.length && !pendingDeformations.size;
}

const collisionForm = byId("collision-form");
const collisionError = byId("collision-error");

function localPartBounds(id, items = drawn) {
  const bodyMatrix = new THREE.Matrix4();
  const inverse = new THREE.Matrix4();
  const offset = id * 9, pos = id * 3;
  const r = data.xmat, p = data.xpos;
  inverse.copy(bodyMatrix.set(
    r[offset], r[offset+1], r[offset+2], p[pos],
    r[offset+3], r[offset+4], r[offset+5], p[pos+1],
    r[offset+6], r[offset+7], r[offset+8], p[pos+2],
    0, 0, 0, 1)).invert();
  const bounds = new THREE.Box3();
  for (const {i, object, body, type} of items) {
    if (body !== id || type === 0 || model.geom_group[i] === 3) continue;
    object.updateMatrix();
    const transform = new THREE.Matrix4().multiplyMatrices(inverse, object.matrix);
    const positions = object.geometry.getAttribute("position");
    const point = new THREE.Vector3();
    for (let n = 0; n < positions.count; n++) bounds.expandByPoint(point.fromBufferAttribute(positions, n).applyMatrix4(transform));
  }
  return bounds;
}

function fitCollisionShape() {
  const bounds = localPartBounds(partId(selectedPart));
  if (bounds.isEmpty()) {
    collisionError.textContent = "Enter the dimensions for this body. No visible geometry is available to fit.";
    return;
  }
  collisionError.textContent = "";
  const {shape, axis, center, dimensions} = collisionForm.elements;
  const format = values => values.map(value => Number(value.toFixed(3))).join(" ");
  center.value = format(bounds.getCenter(new THREE.Vector3()).multiplyScalar(1000).toArray());
  const spans = bounds.getSize(new THREE.Vector3()).multiplyScalar(1000).toArray().map(size => Math.max(1, size));
  const direction = Number(axis.value);
  dimensions.value = format(shape.value === "box" ? spans :
    [Math.max(...spans.filter((_, i) => i !== direction)), spans[direction]]);
}

function updateCollisionShape() {
  const cylinder = collisionForm.elements.shape.value === "cylinder";
  byId("collision-axis-field").hidden = !cylinder;
  byId("collision-size-label").textContent = cylinder ? "Diameter and length (mm)" : "Full X Y Z dimensions (mm)";
  collisionForm.elements.dimensions.value = "";
  fitCollisionShape();
}

byId("mark-solid").onclick = () => {
  const name = selectedPart;
  if (!name || pendingCollisions.some(shape => shape.body === name && shape.markedSolid)) return;
  const id = partId(name);
  const bounds = localPartBounds(id);
  if (bounds.isEmpty()) {
    message("No visible geometry to fit. Use Add collision shape to enter dimensions.", true);
    return;
  }
  pendingCollisions.push({body:name, type:"box", markedSolid:true,
    center:bounds.getCenter(new THREE.Vector3()).multiplyScalar(1000).toArray(),
    dimensions:bounds.getSize(new THREE.Vector3()).multiplyScalar(1000).toArray().map(size => Math.max(1,size))});
  byId("mark-solid").disabled = true;
  renderPhysicsSetup();
  message("Queued a solid collision box. Select Build queued changes to apply it.");
};

byId("collision-add").onclick = () => {
  if (!selectedPart) return;
  pause();
  collisionForm.reset();
  byId("collision-part").textContent = byId("part-name").textContent;
  updateCollisionShape();
  byId("collision-dialog").showModal();
};
collisionForm.elements.shape.onchange = updateCollisionShape;
collisionForm.elements.axis.onchange = updateCollisionShape;
byId("collision-fit").onclick = fitCollisionShape;
byId("collision-close").onclick = () => byId("collision-dialog").close();

collisionForm.onsubmit = event => {
  event.preventDefault();
  const e = collisionForm.elements;
  const numbers = input => input.value.trim().split(/[\s,]+/).map(Number);
  const center = numbers(e.center), dimensions = numbers(e.dimensions);
  const type = e.shape.value;
  if (center.length !== 3 || !center.every(Number.isFinite) ||
      dimensions.length !== (type === "box" ? 3 : 2) || !dimensions.every(value => Number.isFinite(value) && value > 0)) {
    collisionError.textContent = "Enter three center coordinates and positive dimensions in millimeters.";
    return;
  }
  pendingCollisions.push({body: selectedPart, type, center, dimensions, axis: Number(e.axis.value)});
  renderPhysicsSetup();
  byId("collision-dialog").close();
};

async function rebuildProject(next, heading, record = true) {
  const before = files;
  pause();
  const progress = byId("collision-progress");
  const dialog = byId("collision-build");
  const controller = new AbortController();
  dialog.oncancel = event => { event.preventDefault(); controller.abort(); };
  byId("cancel-collision-build").onclick = () => controller.abort();
  byId("rebuild-heading").textContent = heading;
  progress.textContent = "Preparing model…";
  dialog.showModal();
  try {
    const {imported, binary, model: compiled} = await compileInBackground(next, entry, "m",
      stage => { progress.textContent = stage; }, controller.signal);
    if (controller.signal.aborted) {
      compiled?.delete();
      return false;
    }
    openProject(reuseProjectAssets(imported.files, next), imported.entry, byId("title").textContent, true,
      compiled || loadCompiled(physics, binary));
    if (record) recordEdit(before, heading);
    return true;
  } catch (error) {
    if (error.name !== "AbortError") throw error;
    return false;
  } finally {
    dialog.close();
  }
}

function selectedDeformableParts() {
  return selectedBodyNames().filter(name => wheelElasticModulus(editableParts.get(name)?.body) !== null ||
    deformableCylinders(model, partId(name)).length > 0);
}

byId("build-selected-deformation").onclick = () => byId("apply-collisions").click();

byId("wheel-shore-a").oninput = event => {
  const modulus = shoreAToModulus(event.target.valueAsNumber);
  if (Number.isFinite(modulus)) byId("deformation-modulus").value = modulus.toFixed(2);
};
byId("deformation-modulus").oninput = () => { byId("wheel-shore-a").value = ""; };

byId("deformation-form").onsubmit = event => {
  event.preventDefault();
  const targets = selectedDeformableParts();
  if (!targets.length) return;
  for (const name of targets) pendingDeformations.set(name, byId("deformation-modulus").valueAsNumber);
  byId("build-selected-deformation").hidden = false;
  byId("make-deformable").disabled = true;
  renderPhysicsSetup();
  message("Queued deformation for " + targets.length + " bodies. Click Build deformation, then Run.");
};

byId("apply-collisions").onclick = async () => {
  if (!pendingCollisions.length && !pendingDeformations.size) return;
  try {
    let next = addCollisionShapes(files, entry, pendingCollisions);
    const flexCount = pendingDeformations.size;
    for (const [name, modulus] of pendingDeformations) {
      const body = partId(name);
      next = makeDeformable(physics, model, next, entry, body, body === foamBody, modulus * 1000);
    }
    if (!await rebuildProject(next, "Building contact shapes and deformation")) return;
    pendingCollisions.length = 0;
    pendingDeformations.clear();
    renderPhysicsSetup();
    message(flexCount ? "Deformable shapes added. Press Run and watch Max deformation under load."
      : "Collision shapes added. Turn on Solid view to inspect them, or save the project ZIP.");
  } catch (error) { message(error.message || String(error), true); }
};

const hardwareForm = byId("hardware-form");
const hardwareDialog = byId("hardware-dialog");
const hardwareError = byId("hardware-error");
function relativeBodyPose(data, moving, target) {
  const position = id => new THREE.Vector3().fromArray(data.xpos, id * 3);
  const orientation = id => {
    const q = data.xquat, i = id * 4;
    return new THREE.Quaternion(q[i+1], q[i+2], q[i+3], q[i]);
  };
  const inverse = orientation(target).invert();
  return {position: position(moving).sub(position(target)).applyQuaternion(inverse),
    orientation: inverse.multiply(orientation(moving))};
}
function relativeHardwarePose(source, parent, placement) {
  const moving = partId(source), target = partId(parent);
  if (placement === "current") return relativeBodyPose(data, moving, target);
  const start = new physics.MjData(model);
  try {
    physics.mj_kinematics(model, start);
    const pose = relativeBodyPose(start, moving, target);
    if (placement !== "center") return pose;
    const joint = model.body_jntadr[target];
    if (joint < 0 || model.jnt_type[joint] !== 3) throw Error("Centering requires a parent with a hinge.");
    const bounds = shaftBounds(model, moving);
    if (bounds.isEmpty()) throw Error("The part has no visible geometry to center.");
    const center = bounds.getCenter(new THREE.Vector3()).applyQuaternion(pose.orientation).add(pose.position);
    const axis = new THREE.Vector3().fromArray(model.jnt_axis, joint * 3);
    const anchor = new THREE.Vector3().fromArray(model.jnt_pos, joint * 3);
    const offset = center.sub(anchor);
    pose.position.addScaledVector(offset, -1).addScaledVector(axis, offset.dot(axis));
    return pose;
  } finally {
    start.delete();
  }
}
let hardwareSources = [], attachTogether = false;
function updateHardwarePlacement() {
  const {parent, placement, position} = hardwareForm.elements;
  const joint = model.body_jntadr[partId(parent.value)];
  const center = placement.querySelector('[value="center"]');
  center.disabled = !parent.value || model.jnt_type[joint] !== 3;
  if (center.disabled && placement.value === "center") placement.value = "start";
  hardwareError.textContent = "";
  position.value = "";
  if (!parent.value || hardwareSources.length !== 1) return;
  try {
    position.value = relativeHardwarePose(hardwareSources[0], parent.value, placement.value)
      .position.toArray().map(value => value * 1000).join(" ");
  } catch (error) { hardwareError.textContent = error.message || String(error); }
}
hardwareForm.elements.parent.onchange = hardwareForm.elements.placement.onchange = updateHardwarePlacement;
byId("attach-hardware").onclick = () => openHardwareAttachment(false);
byId("attach-together").onclick = () => openHardwareAttachment(true);
function openHardwareAttachment(together) {
  if (!selectedPart) return;
  hardwareSources = [...new Set([...selectedParts.values()].map(item => item.name))];
  const group = hardwareSources.length > 1;
  if (together && !group) return;
  attachTogether = together;
  byId("hardware-heading").textContent = together ? "Attach together" : "Attach hardware";
  pause();
  const moving = new Set(hardwareSources.map(partId));
  const candidates = [...editableParts.keys()].filter(name => {
    const id = partId(name);
    if (id < 1 || (together && !moving.has(id)) || (!group && moving.has(id))) return false;
    for (let parent = model.body_parentid[id]; parent > 0; parent = model.body_parentid[parent]) {
      if (moving.has(parent)) return false;
    }
    return true;
  });
  candidates.sort((a, b) => Number(!isDriveHinge(model.body_jntadr[partId(a)])) -
    Number(!isDriveHinge(model.body_jntadr[partId(b)])) || a.localeCompare(b));
  hardwareForm.elements.parent.replaceChildren(new Option("Choose a shaft or parent", ""),
    ...candidates.map(name => new Option(name, name)));
  byId("hardware-position").hidden = hardwareForm.elements.position.disabled = group;
  hardwareForm.elements.placement.value = "start";
  const currentParent = physics.mj_id2name(model, physics.mjtObj.mjOBJ_BODY.value, model.body_parentid[partId(selectedPart)]);
  if (together) hardwareForm.elements.parent.value = candidates.includes(selectedPart) ? selectedPart : candidates[0] || "";
  else if (!group && candidates.includes(currentParent)) hardwareForm.elements.parent.value = currentParent;
  updateHardwarePlacement();
  byId("hardware-part").textContent = group ? hardwareSources.length + " selected bodies" : byId("part-name").textContent;
  byId("hardware-position-hint").textContent = together
    ? "Choose which selected body the others will follow. Each keeps its position in the model’s starting pose."
    : group
    ? "The placement applies to each selected body. If the chosen shaft is selected, it becomes the parent."
    : "Use Center on shaft axis to fix an off-center roller. Centering keeps its position along the shaft.";
  if (hardwareSources.some(name => model.body_jntnum[partId(name)])) {
    byId("hardware-position-hint").textContent += " Attachment replaces a part’s hinge or free motion with a rigid connection.";
  }
  hardwareForm.elements.placement.closest("label").hidden = together;
  byId("confirm-attach-hardware").textContent = together ? "Attach together" : group ? "Attach selected parts" : "Attach part";
  hardwareDialog.showModal();
}
byId("hardware-cancel").onclick = () => hardwareDialog.close();
hardwareForm.onsubmit = async event => {
  event.preventDefault();
  try {
    const parent = hardwareForm.elements.parent.value;
    if (!parent) throw Error("Choose a shaft or parent.");
    const sources = hardwareSources.filter(name => name !== parent);
    const single = hardwareSources.length === 1;
    const coordinates = hardwareForm.elements.position.value.trim().split(/[\s,]+/).map(Number);
    if (single && (!hardwareForm.elements.position.value.trim() || coordinates.length !== 3 || !coordinates.every(Number.isFinite))) throw Error("Enter three coordinates.");
    let next = files;
    for (const name of sources) {
      try {
        if (!editableParts.has(name)) throw Error("This part cannot be edited in the model file.");
        const id = partId(name);
        if (model.body_jntnum[id] && (model.body_jntnum[id] !== 1 || !["hinge", "free"].includes(partKind(id)))) {
          throw Error("Choose a fixed part, a free body, or a part with one hinge.");
        }
        const {position, orientation:q} = relativeHardwarePose(name, parent, hardwareForm.elements.placement.value);
        next = attachHardware(next, entry, name, parent, single ? coordinates.map(value => value / 1000) : position.toArray(),
          [q.w, q.x, q.y, q.z], {lockHinge:true, lockFree:true});
      } catch (error) {
        throw Error(name + ". " + (error.message || String(error)));
      }
    }
    hardwareDialog.close();
    if (await rebuildProject(next, "Attaching hardware")) {
      message(attachTogether ? "Attached together. The selected bodies now move with " + parent + "."
        : single ? "Hardware attached. It now follows its new parent." : "Attached " + sources.length + " parts to " + parent + ".");
    } else hardwareDialog.showModal();
  } catch (error) {
    if (!hardwareDialog.open) hardwareDialog.showModal();
    hardwareError.textContent = error.message || String(error);
  }
};

const plateForm = byId("plate-form");
const plateInputs = ["modulus", "yieldStrength", "thickness", "width", "span", "force"];
const plateUnits = new Intl.NumberFormat(undefined, {maximumSignificantDigits: 4});
const plateResult = byId("plate-result");

byId("plate-load").onclick = () => {
  if (!selectedPart) return;
  pause();
  const saved = readPlateSettings(files, entry, selectedPart);
  byId("plate-part").textContent = byId("part-name").textContent;
  for (const key of plateInputs) plateForm.elements[key].value = saved?.[key] ?? "";
  plateForm.elements.axis.value = saved?.axis ?? "2";
  plateForm.elements.material.value = saved?.material ?? "custom";
  plateResult.textContent = "";
  byId("plate-dialog").showModal();
};
byId("plate-close").onclick = () => byId("plate-dialog").close();
const plateMaterials = {"6061-T6":[68.9, 276], "7075-T6":[71.7, 503]};
plateForm.elements.material.onchange = () => {
  const preset = plateMaterials[plateForm.elements.material.value];
  if (!preset) return;
  [plateForm.elements.modulus.value, plateForm.elements.yieldStrength.value] = preset;
};
for (const field of [plateForm.elements.modulus, plateForm.elements.yieldStrength]) {
  field.oninput = () => { plateForm.elements.material.value = "custom"; };
}
byId("plate-assign").onclick = () => {
  if (!plateForm.elements.modulus.reportValidity() || !plateForm.elements.yieldStrength.reportValidity()) return;
  const settings = readPlateSettings(files, entry, selectedPart) || {};
  const before = files;
  files = savePlateSettings(files, entry, selectedPart, {...settings,
    material:plateForm.elements.material.value, modulus:plateForm.elements.modulus.valueAsNumber,
    yieldStrength:plateForm.elements.yieldStrength.valueAsNumber});
  recordEdit(before, "Plate material");
  plateResult.textContent = "Material assigned. Enter dimensions and a load to estimate bending.";
};
byId("plate-sample").onclick = () => {
  try {
    const force = samplePlateContact(physics, model, data, partId(selectedPart), Number(plateForm.elements.axis.value));
    plateForm.elements.force.value = force.toPrecision(5);
    plateResult.textContent = "Sampled " + plateUnits.format(force) + " N of net contact force.";
  } catch (error) {
    plateResult.textContent = error.message;
  }
};
plateForm.onsubmit = event => {
  event.preventDefault();
  const settings = Object.fromEntries(plateInputs.map(key => [key, plateForm.elements[key].valueAsNumber]));
  settings.axis = Number(plateForm.elements.axis.value);
  settings.material = plateForm.elements.material.value;
  const {stress, deflection, yieldLoad} = plateEstimate(settings);
  if (![stress, deflection, yieldLoad].every(Number.isFinite)) {
    plateResult.textContent = "Enter finite material properties, dimensions, and load.";
    return;
  }
  files = savePlateSettings(files, entry, selectedPart, settings);
  plateResult.textContent = plateUnits.format(stress) + " MPa bending stress · "
    + plateUnits.format(deflection) + " mm elastic tip deflection · "
    + plateUnits.format(yieldLoad) + " N estimated first-yield load. "
    + (stress >= settings.yieldStrength ? "At or above yield. The elastic deflection estimate is outside its range. " : "")
    + "Use Save ZIP to keep these settings.";
};

function setSelectionMode(enabled) {
  if (enabled && partDragMode) setPartDragMode(false);
  if (enabled && foamMode) setFoamMode(false);
  selectMode = enabled;
  pointerStart = null;
  byId("pick-parts").setAttribute("aria-pressed", String(enabled));
  byId("pick-parts").textContent = enabled ? "Done selecting" : "Select parts";
  viewport.classList.toggle("picking", enabled);
  if (orbit) orbit.enabled = !enabled && !foamMode;
  if (!enabled) {
    beltDriver = null;
    poweredBeltPick = null;
    viewport.classList.remove("picking-belt");
    byId("pick-belt").textContent = "Pick belt pulleys";
    byId("belt-pick-status").hidden = true;
  }
}

function setPointerRay(event) {
  const rect = renderer.domElement.getBoundingClientRect();
  cursor.set((event.clientX - rect.left) / rect.width * 2 - 1, -(event.clientY - rect.top) / rect.height * 2 + 1);
  world.updateMatrixWorld(true);
  camera.updateMatrixWorld(true);
  raycaster.setFromCamera(cursor, camera);
}

function setupFoamDrag() {
  const xml = new DOMParser().parseFromString(strFromU8(files[entry]), "application/xml");
  const marked = importedPieceName(xml);
  const pieces = [marked, "foam_piece", "game_piece", "example_foam_piece"].map(partId).filter(id => id > 0);
  foamBody = pieces.find(id =>
    id > 0 && model.body_jntnum[id] > 0 && model.jnt_type[model.body_jntadr[id]] === 0) ?? -1;
  byId("drag-foam").hidden = byId("piece-force-controls").hidden = foamBody < 0;
  byId("piece-force").value = 0;
  byId("piece-force-value").value = "0 N";
  byId("add-foam").hidden = byId("add-rigid-roller").hidden = foamBody >= 0;
  byId("deform-game-piece").hidden = foamBody < 0 || flexDrawn.some(flex => flex.body === foamBody);
  setFoamMode(false);
}

byId("piece-force").oninput = event => {
  byId("piece-force-value").value = event.target.value + " N";
};

byId("set-piece-spawn").onclick = () => {
  if (foamBody < 0) return;
  pause();
  try {
    const name = physics.mj_id2name(model, physics.mjtObj.mjOBJ_BODY.value, foamBody);
    const q = model.jnt_qposadr[model.body_jntadr[foamBody]];
    const pose = data.qpos.slice(q, q + 7);
    if (!pose.every(Number.isFinite)) throw Error("Move the game piece to a valid position first.");
    const next = saveGamePieceSpawn(files, entry, name, pose);
    model.qpos0.set(pose, q);
    const before = files;
    files = next;
    recordEdit(before, "Game piece spawn point");
    message("Game piece spawn point set. Reset returns the piece here.");
  } catch (error) { message(error.message || String(error), true); }
};

function setFoamMode(enabled) {
  if (enabled && partDragMode) setPartDragMode(false);
  if (enabled && selectMode) setSelectionMode(false);
  foamMode = enabled;
  byId("piece-positioning").hidden = !enabled;
  foamDrag = null;
  const button = byId("drag-foam");
  button.textContent = enabled ? "Done moving piece" : "Move game piece";
  button.setAttribute("aria-pressed", String(enabled));
  viewport.classList.toggle("dragging-foam", enabled);
  if (orbit) orbit.enabled = !enabled && !selectMode;
}

function groundedPlane() {
  for (let i = 0; i < model.ngeom; i++) {
    if (model.geom_type[i] === 0 && model.geom_bodyid[i] === 0 &&
        (model.geom_contype[i] || model.geom_conaffinity[i])) return i;
  }
  return -1;
}

function assemblyBounds() {
  const bounds = new THREE.Box3();
  for (const item of drawn) if (item.type !== 0 && model.geom_group[item.i] !== 3) bounds.expandByObject(item.object);
  return bounds;
}

function appendFloor(xml, worldbody, height) {
  const floor = worldbody.appendChild(xml.createElement("geom"));
  for (const [key, value] of Object.entries({type:"plane", size:"0 0 .05", pos:"0 0 " + height,
    rgba:".22 .28 .35 1", contype:"1", conaffinity:"7", priority:"3", solref:".004 1"})) {
    floor.setAttribute(key, value);
  }
}

byId("add-missing-solids").onclick = async () => {
  try {
    const shapes = missingSolidShapes(physics, model).filter(shape => editableParts.has(shape.body));
    if (!shapes.length) { message("No missing solid contact shapes found."); return; }
    const next = addCollisionShapes(files, entry, shapes);
    if (await rebuildProject(next, "Adding solid contacts")) {
      message("Added " + shapes.length + " solid contact shapes. Save your project to keep them.");
    }
  } catch (error) { message(error.message || String(error), true); }
};

byId("floor-contact").onclick = async () => {
  const floor = groundedPlane();
  if (floor < 0) return;
  try {
    let used = 0;
    for (let i = 0; i < model.ngeom; i++) used |= model.geom_contype[i] | model.geom_conaffinity[i];
    for (let i = 0; i < model.nflex; i++) used |= model.flex_contype[i] | model.flex_conaffinity[i];
    let bit = 16;
    while (bit <= 0x40000000 && (used & bit)) bit *= 2;
    if (bit > 0x40000000) throw Error("No unused collision group is available.");
    const bodiesWithFloorContact = new Set();
    for (let i = 0; i < model.ngeom; i++) {
      if ((model.geom_contype[i] & model.geom_conaffinity[floor]) ||
          (model.geom_conaffinity[i] & model.geom_contype[floor])) bodiesWithFloorContact.add(model.geom_bodyid[i]);
    }
    for (let i = 0; i < model.npair; i++) {
      const a = model.pair_geom1[i], b = model.pair_geom2[i];
      if (a === floor) bodiesWithFloorContact.add(model.geom_bodyid[b]);
      if (b === floor) bodiesWithFloorContact.add(model.geom_bodyid[a]);
    }
    const groups = new Map();
    for (const item of drawn) {
      if (item.body < 1 || item.type === 0 || model.geom_group[item.i] === 3 ||
          model.geom_rgba[item.i * 4 + 3] <= .03) continue;
      if (!groups.has(item.body)) groups.set(item.body, []);
      groups.get(item.body).push(item);
    }
    const shapes = [];
    for (const [id, items] of groups) {
      if (bodiesWithFloorContact.has(id)) continue;
      let moving = id;
      while (moving && !model.body_jntnum[moving]) moving = model.body_parentid[moving];
      if (!moving) continue;
      const body = physics.mj_id2name(model, physics.mjtObj.mjOBJ_BODY.value, id);
      if (!editableParts.has(body)) continue;
      const bounds = localPartBounds(id, items);
      if (bounds.isEmpty()) continue;
      shapes.push({body, type:"box", floorBit:bit,
        center:bounds.getCenter(new THREE.Vector3()).multiplyScalar(1000).toArray(),
        dimensions:bounds.getSize(new THREE.Vector3()).multiplyScalar(1000).toArray().map(size => Math.max(.5,size))});
    }
    if (!shapes.length) { message("No moving visible bodies need floor contact."); return; }
    const floorName = physics.mj_id2name(model, physics.mjtObj.mjOBJ_GEOM.value, floor);
    const next = enableFloorContact(files, entry, floorName, model.geom_conaffinity[floor], bit);
    if (await rebuildProject(addCollisionShapes(next, entry, shapes), "Adding floor contact")) {
      message("Added floor contact to " + shapes.length + " moving bodies. Save the MuJoCo ZIP to keep it.");
    }
  } catch (error) { message(error.message || String(error), true); }
};

byId("add-floor").onclick = async () => {
  if (groundedPlane() >= 0) return;
  try {
    const xml = new DOMParser().parseFromString(strFromU8(files[entry]), "application/xml");
    const root = xml.documentElement;
    const worldbody = root.querySelector(":scope > worldbody") || root.appendChild(xml.createElement("worldbody"));
    const bounds = assemblyBounds();
    appendFloor(xml, worldbody, bounds.isEmpty() ? 0 : bounds.min.z - .002);
    const next = {...files, [entry]: strToU8(new XMLSerializer().serializeToString(xml))};
    if (await rebuildProject(next, "Adding the floor")) message("Added a floor under the assembly.");
  } catch (error) { message(error.message || String(error), true); }
};

byId("add-foam").onclick = byId("add-rigid-roller").onclick = async event => {
  const deformable = event.currentTarget.id === "add-foam";
  const commands = new Map(motors.map((motor, index) => [motor.name, {
    voltage:motor.steer ? 0 : motor.driveTarget ?? data.ctrl[index],
    angle:motor.steer?.value
  }]));
  try {
    const xml = new DOMParser().parseFromString(strFromU8(files[entry]), "application/xml");
    const root = xml.documentElement;
    const worldbody = root.querySelector(":scope > worldbody") || root.appendChild(xml.createElement("worldbody"));
    const bounds = new THREE.Box3();
    for (const item of drawn) if (item.type !== 0) bounds.expandByObject(item.object);
    const ground = groundedPlane();
    const floor = ground >= 0 ? data.geom_xpos[ground * 3 + 2] : bounds.isEmpty() ? 0 : bounds.min.z - .002;
    const center = bounds.isEmpty() ? new THREE.Vector3() : bounds.getCenter(new THREE.Vector3());
    const add = (parent, tag, attrs) => {
      const element = parent.appendChild(xml.createElement(tag));
      for (const [key, value] of Object.entries(attrs)) element.setAttribute(key, value);
      return element;
    };
    if (ground < 0) appendFloor(xml, worldbody, floor);
    let name = "foam_piece";
    for (let i = 2; partId(name) >= 0; i++) name = "foam_piece_" + i;
    const foam = add(worldbody, "body", {name,
      pos:`${center.x} ${bounds.isEmpty() ? -.2 : bounds.min.y-.14} ${floor+.0763}`});
    add(foam, "freejoint", {name});
    const collider = add(foam, "geom", {name:name + "_cylinder", type:"cylinder", size:".0762 .2286",
      quat:".70710678 0 .70710678 0", mass:".22", rgba:".95 .47 .1 1",
      priority:"2", solref:".025 1", solimp:".15 .72 .022 .5 2", contype:"1", conaffinity:"7"});
    if (deformable) addFoamFlex(root, foam, collider);
    const rootCustom = root.querySelector(":scope > custom") || root.appendChild(xml.createElement("custom"));
    const marker = rootCustom.querySelector('text[name="frc_imported_game_piece"]') ||
      add(rootCustom, "text", {name:"frc_imported_game_piece"});
    marker.setAttribute("data", name);
    const next = {...files, [entry]: strToU8(new XMLSerializer().serializeToString(xml))};
    if (!await rebuildProject(next, "Adding the game piece")) return;
    for (const [index, motor] of motors.entries()) {
      const command = commands.get(motor.name);
      if (command) data.ctrl[index] = command.voltage;
    }
    buildInputs();
    for (const motor of motors) {
      if (motor.steer) motor.steer.value = commands.get(motor.name)?.angle ?? "0";
    }
    readings();
    setFoamMode(true);
    message("Added a 6 × 18 inch " + (deformable ? "foam" : "rigid") +
      " roller with estimated mass 0.22 kg. Motor settings were kept.");
  } catch (error) { message(String(error), true); }
};
byId("drag-foam").onclick = () => {
  if (foamBody < 0) return;
  setFoamMode(!foamMode);
  if (foamMode) {
    pause();
    message("Choose a drag direction or rotate the game piece. Press Run to resume.");
  } else message("");
};

function releasePartDrag() {
  if (!partDrag) return;
  const offset = partDrag.body * 6;
  data.xfrc_applied.set(partDrag.previousForce, offset);
  partDrag = null;
}

function setPartDragMode(enabled) {
  releasePartDrag();
  if (enabled && selectMode) setSelectionMode(false);
  if (enabled && foamMode) setFoamMode(false);
  partDragMode = enabled;
  const button = byId("drag-parts");
  button.setAttribute("aria-pressed", String(enabled));
  button.textContent = enabled ? "Done dragging parts" : "Drag parts";
  if (orbit) orbit.enabled = !enabled && !selectMode && !foamMode;
}

byId("drag-parts").onclick = () => {
  if (!model) return;
  setPartDragMode(!partDragMode);
  message(partDragMode ? "Pull a movable part. It follows its joints and collisions." : "");
};

function applyPartDragForce() {
  const {body, offset, target, previousForce} = partDrag;
  const matrix = data.xmat;
  const i = body * 9;
  const {x, y, z} = offset;
  const point = new THREE.Vector3().fromArray(data.xpos, body * 3).add(new THREE.Vector3(
    matrix[i]*x + matrix[i+1]*y + matrix[i+2]*z,
    matrix[i+3]*x + matrix[i+4]*y + matrix[i+5]*z,
    matrix[i+6]*x + matrix[i+7]*y + matrix[i+8]*z));
  const delta = target.clone().sub(point);
  const velocity = partDrag.lastPoint ? point.clone().sub(partDrag.lastPoint).divideScalar(timestep) : new THREE.Vector3();
  partDrag.lastPoint = point.clone();
  const force = delta.multiplyScalar(350).addScaledVector(velocity, -16).clampLength(0, 65);
  const arm = point.sub(new THREE.Vector3().fromArray(data.xipos, body * 3));
  const torque = arm.cross(force);
  const wrench = [...force.toArray(), ...torque.toArray()];
  data.xfrc_applied.set(wrench.map((value, j) => previousForce[j] + value), body * 6);
}

viewport.addEventListener("pointerdown", event => {
  if (!partDragMode || partDrag || event.button !== 0) return;
  setPointerRay(event);
  const bodies = new Map([...drawn, ...flexDrawn].map(item => [item.object, item.body]));
  const hit = raycaster.intersectObjects(drawGroup.children, false).find(item => bodies.get(item.object) > 0);
  if (!hit) return;
  const body = bodies.get(hit.object);
  let moving = body;
  while (moving && !model.body_jntnum[moving]) moving = model.body_parentid[moving];
  if (!moving) {
    message("This part is fixed to the world. Change its joint in Set motion to move it.");
    return;
  }
  const q = data.xquat, start = body * 4;
  const inverse = new THREE.Quaternion(q[start+1], q[start+2], q[start+3], q[start]).invert();
  const offset = hit.point.clone().sub(new THREE.Vector3().fromArray(data.xpos, body * 3)).applyQuaternion(inverse);
  partDragPlane.setFromNormalAndCoplanarPoint(camera.getWorldDirection(new THREE.Vector3()), hit.point);
  partDrag = {id:event.pointerId, body, offset, target:hit.point.clone(),
    previousForce:data.xfrc_applied.slice(body * 6, body * 6 + 6)};
  viewport.setPointerCapture(event.pointerId);
  running = true;
  byId("run").textContent = "Pause";
});
viewport.addEventListener("pointermove", event => {
  if (!partDrag || partDrag.id !== event.pointerId) return;
  setPointerRay(event);
  raycaster.ray.intersectPlane(partDragPlane, partDrag.target);
});
for (const type of ["pointerup", "pointercancel", "lostpointercapture"]) {
  viewport.addEventListener(type, event => {
    if (partDrag?.id === event.pointerId) releasePartDrag();
  });
}

const detachPieceDialog = byId("detach-piece-dialog");
let partToDetach;

async function convertGamePiece(name, confirmDetach = false) {
  const id = partId(name);
  if (id < 1) return;
  if (!confirmDetach && model.body_jntnum[id] && partKind(id) !== "free") {
    partToDetach = name;
    byId("detach-piece-error").textContent = "";
    detachPieceDialog.showModal();
    return;
  }
  try {
    const bounds = localPartBounds(id);
    if (bounds.isEmpty()) throw Error("The selected part needs visible geometry.");
    const center = bounds.getCenter(new THREE.Vector3()).multiplyScalar(1000).toArray();
    const dimensions = bounds.getSize(new THREE.Vector3()).multiplyScalar(1000).toArray();
    const order = [0, 1, 2].sort((a,b) => dimensions[a] - dimensions[b]);
    const cylinder = dimensions[order[0]] > 0 &&
      dimensions[order[1]] / dimensions[order[0]] < 1.2 && dimensions[order[2]] > 1.5 * dimensions[order[1]];
    const shape = {type:cylinder ? "cylinder" : "box", center, axis:order[2],
      dimensions:(cylinder ? [dimensions[order[1]], dimensions[order[2]]] : dimensions).map(value => Math.max(1, value))};
    const next = designateGamePiece(files, entry, name, {
      position:Array.from(data.xpos.slice(id * 3, id * 3 + 3)),
      rotation:Array.from(data.xquat.slice(id * 4, id * 4 + 4))
    }, shape);
    if (confirmDetach) detachPieceDialog.close();
    if (await rebuildProject(next, "Setting up the imported game piece")) {
      setFoamMode(true);
      message(name.replaceAll("_", " ") + (cylinder ? " is now a deformable foam game piece." : " is now a movable game piece with solid contact."));
    } else if (confirmDetach) detachPieceDialog.showModal();
  } catch (error) {
    if (confirmDetach) {
      if (!detachPieceDialog.open) detachPieceDialog.showModal();
      byId("detach-piece-error").textContent = error.message || String(error);
    } else message(error.message || String(error), true);
  }
}

byId("use-as-piece").onclick = () => convertGamePiece(selectedPart);
byId("cancel-detach-piece").onclick = () => detachPieceDialog.close();
byId("detach-piece-form").onsubmit = event => {
  event.preventDefault();
  convertGamePiece(partToDetach, true);
};

function foamObjects() {
  return [...drawn, ...flexDrawn].filter(item => item.body === foamBody)
    .map(item => item.object);
}

function foamMinimumHeight(q) {
  const ground = groundedPlane();
  if (ground < 0) return -Infinity;
  world.updateMatrixWorld(true);
  const bounds = new THREE.Box3();
  for (const object of foamObjects()) bounds.expandByObject(object, true);
  return bounds.isEmpty() ? -Infinity : data.qpos[q + 2] + data.geom_xpos[ground * 3 + 2] - bounds.min.z;
}

function foamPenetrations() {
  const result = new Map();
  const contactList = data.contact;
  try {
    for (let i = 0; i < data.ncon; i++) {
      const contact = contactList.get(i);
      if (!contact) continue;
      try {
        if (contact.dist >= 0) continue;
        const [a, b] = contact.geom;
        const [fa, fb] = contact.flex;
        const owns = (geom, flex) =>
          (geom >= 0 && model.geom_bodyid[geom] === foamBody) ||
          (flex >= 0 && model.flex_vertbodyid[model.flex_vertadr[flex]] === foamBody);
        const first = owns(a, fa), second = owns(b, fb);
        if (first === second) continue;
        const key = first ? b + "/" + fb : a + "/" + fa;
        result.set(key, Math.max(result.get(key) || 0, -contact.dist));
      } finally {
        contact.delete();
      }
    }
  } finally {
    contactList.delete();
  }
  return result;
}

function foamBlocked(baseline) {
  return [...foamPenetrations()].some(([key, depth]) => depth > Math.max(.001, (baseline.get(key) || 0) + .0001));
}

function rotateFoam(direction) {
  if (!foamMode || foamBody < 0) return;
  const joint = model.body_jntadr[foamBody], q = model.jnt_qposadr[joint];
  const before = data.qpos.slice(q, q + 7);
  const baseline = foamPenetrations();
  const axis = new THREE.Vector3().setComponent(Number(byId("piece-rotate-axis").value), 1);
  const current = new THREE.Quaternion(data.qpos[q+4], data.qpos[q+5], data.qpos[q+6], data.qpos[q+3]);
  const change = new THREE.Quaternion().setFromAxisAngle(axis, direction * Math.PI / 12);
  current.premultiply(change).normalize();
  data.qpos.set([current.w, current.x, current.y, current.z], q + 3);
  const dof = model.jnt_dofadr[joint];
  data.qvel.fill(0, dof, dof + 6);
  physics.mj_forward(model, data);
  syncPose();
  const minimum = foamMinimumHeight(q);
  if (data.qpos[q + 2] < minimum) {
    data.qpos[q + 2] = minimum;
    physics.mj_forward(model, data);
  }
  if (foamBlocked(baseline)) {
    data.qpos.set(before, q);
    physics.mj_forward(model, data);
    message("A solid surface blocks that rotation. Lift or move the game piece first.");
  }
  syncPose();
}

byId("piece-rotate-left").onclick = () => rotateFoam(-1);
byId("piece-rotate-right").onclick = () => rotateFoam(1);

function startFoamDrag(event) {
  if (!foamMode || foamBody < 0 || foamDrag || (event.pointerType === "mouse" && event.button !== 0)) return;
  setPointerRay(event);
  const objects = foamObjects();
  if (!raycaster.intersectObjects(objects, false).length) return;
  pause();
  const j = model.body_jntadr[foamBody];
  const q = model.jnt_qposadr[j];
  const lift = byId("piece-drag-mode").value === "lift";
  const normal = new THREE.Vector3(0, 0, 1);
  if (lift) {
    camera.getWorldDirection(normal);
    normal.z = 0;
    if (normal.lengthSq() < .01) normal.set(0, 1, 0);
    normal.normalize();
  }
  dragPlane.setFromNormalAndCoplanarPoint(normal, new THREE.Vector3(data.qpos[q], data.qpos[q+1], data.qpos[q+2]));
  if (!raycaster.ray.intersectPlane(dragPlane, dragPoint)) return;
  foamDrag = {id: event.pointerId, q, dof: model.jnt_dofadr[j],
    lift, minZ: lift ? foamMinimumHeight(q) : -Infinity,
    x: data.qpos[q] - dragPoint.x, y: data.qpos[q + 1] - dragPoint.y, z: data.qpos[q + 2] - dragPoint.z};
  viewport.setPointerCapture(event.pointerId);
}

viewport.addEventListener("pointerdown", startFoamDrag);
viewport.addEventListener("pointermove", event => {
  if (!foamDrag || foamDrag.id !== event.pointerId) return;
  setPointerRay(event);
  if (!raycaster.ray.intersectPlane(dragPlane, dragPoint)) return;
  const {q, dof, lift, minZ, x, y, z} = foamDrag;
  const start = new THREE.Vector3().fromArray(data.qpos, q);
  const target = lift ? new THREE.Vector3(start.x, start.y, Math.max(minZ, dragPoint.z + z))
    : new THREE.Vector3(dragPoint.x + x, dragPoint.y + y, start.z);
  const delta = target.sub(start);
  const distance = delta.length();
  if (distance < 1e-6) return;
  const steps = Math.min(4, Math.ceil(distance / .005));
  delta.multiplyScalar(Math.min(.005, distance / steps) / distance);
  let accepted = start.clone();
  const candidate = new THREE.Vector3();
  const baseline = foamPenetrations();
  data.qvel.fill(0, dof, dof + 6);
  for (let i = 0; i < steps; i++) {
    candidate.copy(accepted).add(delta);
    data.qpos.set(candidate.toArray(), q);
    physics.mj_fwdPosition(model, data);
    if (foamBlocked(baseline)) {
      data.qpos.set(accepted.toArray(), q);
      message("Solid contact blocks the game piece here. Try a different direction.");
      physics.mj_fwdPosition(model, data);
      break;
    }
    accepted.copy(candidate);

  }
  syncPose();
});
for (const type of ["pointerup", "pointercancel", "lostpointercapture"]) {
  viewport.addEventListener(type, event => {
    if (foamDrag?.id === event.pointerId) foamDrag = null;
  });
}
function pickPart(event) {
  if (!model || !selectMode || !pointerStart || pointerStart.id !== event.pointerId) return;
  const distance = Math.hypot(event.clientX - pointerStart.x, event.clientY - pointerStart.y);
  pointerStart = null;
  if (distance > 8) return;
  setPointerRay(event);
  const hits = raycaster.intersectObjects(drawGroup.children, false);
  const objects = [...drawn, ...flexDrawn];
  const picked = hits.map(hit => objects.find(item => item.object === hit.object))
    .find(item => item && item.body > 0 && item.type !== 0);
  const name = picked && physics.mj_id2name(model, physics.mjtObj.mjOBJ_BODY.value, picked.body);
  if (beltDriver !== null) {
    if (name) pickBeltEndpoint(name);
    return;
  }
  if (!name) return;
  if (!Number.isInteger(picked.i)) { togglePart(name); return; }
  const {all} = partContacts(model, picked.body);
  const geomName = physics.mj_id2name(model, physics.mjtObj.mjOBJ_GEOM.value, picked.i);
  const i = picked.i, a = i * 6;
  const q = model.geom_quat, r = i * 4;
  const rotation = new THREE.Quaternion(q[r+1], q[r+2], q[r+3], q[r]);
  const center = new THREE.Vector3().fromArray(model.geom_aabb, a).applyQuaternion(rotation)
    .add(new THREE.Vector3().fromArray(model.geom_pos, i * 3));
  const proxies = all.flatMap(id => {
    if (id === i || model.geom_group[id] !== 3 || model.geom_type[id] !== 6) return [];
    const proxyName = physics.mj_id2name(model, physics.mjtObj.mjOBJ_GEOM.value, id);
    if (!proxyName?.startsWith("frc_solid_")) return [];
    const p = id * 4;
    const pose = new THREE.Quaternion(q[p+1], q[p+2], q[p+3], q[p]);
    const samePose = 1 - Math.abs(rotation.dot(pose)) < 1e-6 &&
      center.distanceTo(new THREE.Vector3().fromArray(model.geom_pos, id * 3)) < .0001;
    const sameSize = [0, 1, 2].every(j => Math.abs(model.geom_size[id * 3 + j] -
      Math.max(.0005, model.geom_aabb[a + 3 + j])) < .0001);
    return samePose && sameSize ? [proxyName] : [];
  });
  togglePart(name, {body:name, name:geomName, index:all.indexOf(i), count:all.length,
    geom:i, proxy:proxies.length === 1 ? proxies[0] : null});
}

byId("pick-belt").onclick = () => {
  if (beltDriver !== null) setSelectionMode(false);
  else startBeltPicking();
};

function startBeltPicking(powered = null) {
  setSelectionMode(true);
  beltDriver = "";
  poweredBeltPick = powered;
  if (powered) {
    byId("show-joints").checked = true;
    byId("show-joints").dispatchEvent(new Event("change"));
    viewport.scrollIntoView({block:"nearest"});
  }
  viewport.classList.add("picking-belt");
  byId("pick-belt").textContent = "Cancel belt selection";
  const status = byId("belt-pick-status");
  status.hidden = false;
  status.textContent = powered ? "Click the driving joint in the viewport." : "Click the driving pulley or shaft.";
}

function pickBeltEndpoint(name, joint = drivingHinge(name)) {
  const status = byId("belt-pick-status");
  if (!joint || beltDriver === joint) {
    status.textContent = "Choose a part on a different rotating shaft.";
    return;
  }
  if (!beltDriver) {
    beltDriver = joint;
    status.textContent = "Driver: " + name + (poweredBeltPick ? ". Click the driven joint." : ". Click the driven pulley or shaft.");
    return;
  }
  if (poweredBeltPick) {
    const driver = beltDriver, {body} = poweredBeltPick;
    setSelectionMode(false);
    openJointTransmission(driver, true, body, joint);
    return;
  }
  ratioForm.elements.driver.value = beltDriver;
  ratioForm.elements.driven.value = joint;
  ratioForm.elements.reverse.checked = false;
  setSelectionMode(false);
  ratioForm.elements.ratio.focus();
  message("Belt endpoints selected. Enter the pulley tooth counts and select Apply ratio.");
}

function partKind(id) {
  return model.body_jntnum[id] ? ["free", "", "slide", "hinge"][model.jnt_type[model.body_jntadr[id]]] : "fixed";
}

function updateMotionFields() {
  const e = byId("cad-form").elements;
  const belt = e.kind.value === "belt";
  byId("belt-motion-hint").hidden = !belt;
  byId("motion-group-option").hidden = belt || selectedBodyNames().length < 2;
  byId("apply-part-motion").textContent = belt ? "Pick pulley joints" : "Apply";
  const body = e.part.value;
  const hasMass = !belt && body.startsWith("cad_") &&
    !!editableParts.get(body)?.body.querySelector(':scope > geom[type="box"][mass]');
  e.mass.disabled = e.mass.closest("label").hidden = !hasMass;
  byId("motion-axis-presets").hidden = !["hinge", "slide"].includes(e.kind.value);
  for (const input of [e.axis, e.pivot]) {
    input.disabled = !["hinge", "slide"].includes(e.kind.value);
    input.closest("label").hidden = input.disabled;
  }
}

for (const button of byId("motion-axis-presets").querySelectorAll("button[data-axis]")) {
  button.onclick = () => { byId("cad-form").elements.axis.value = button.dataset.axis; };
}

function fillPartForm() {
  const e = byId("cad-form").elements;
  const id = partId(e.part.value);
  if (id < 1) return;
  const joint = model.body_jntnum[id] ? model.body_jntadr[id] : -1;
  e.kind.value = visibleBelts.some(belt => belt.body === id) ? "belt" : partKind(id) || "hinge";
  e.kind.querySelector('[value="free"]').disabled = model.body_parentid[id] !== 0;
  e.axis.value = joint >= 0 && [2, 3].includes(model.jnt_type[joint])
    ? model.jnt_axis.slice(joint * 3, joint * 3 + 3).join(" ") : "1 0 0";
  e.pivot.value = joint >= 0 ? model.jnt_pos.slice(joint * 3, joint * 3 + 3).join(" ") : "0 0 0";
  const proxy = e.part.value.startsWith("cad_") &&
    editableParts.get(e.part.value)?.body.querySelector(':scope > geom[type="box"][mass]');
  e.mass.disabled = !proxy;
  e.mass.closest("label").hidden = !proxy;
  e.mass.value = proxy?.getAttribute?.("mass") || "";
  updateMotionFields();
}

function selectedBodyNames() {
  return [...new Set([...selectedParts.values()].map(item => item.name))];
}

function openPartForm(name) {
  const form = byId("cad-form");
  if ([...form.elements.part.options].some(option => option.value === name)) form.elements.part.value = name;
  fillPartForm();
  const group = selectedBodyNames().length > 1;
  form.elements.group.checked = group;
  updateMotionFields();
  byId("cad-error").textContent = "";
  byId("cad-part").showModal();
}

byId("clear-part-selection").onclick = () => selectPart(null);
byId("pick-parts").onclick = () => {
  if (model) setSelectionMode(!selectMode);
};
viewport.addEventListener("pointerdown", event => {
  if (selectMode && !event.target.closest("#joint-markers button")) {
    pointerStart = {id: event.pointerId, x: event.clientX, y: event.clientY};
  }
});
viewport.addEventListener("pointerup", pickPart);
viewport.addEventListener("pointercancel", () => { pointerStart = null; });
byId("set-part-motion").onclick = () => openPartForm(selectedPart);
byId("fasten-mate").onclick = async () => {
  try {
    const next = fastenImportedMate(files, entry, selectedPart);
    if (await rebuildProject(next, "Fastening the mate")) message("Mate fastened at its imported position.");
  } catch (error) { message(error.message || String(error), true); }
};
byId("keep-part-fixed").onclick = async () => {
  try {
    if (!selectedPart) return;
    if (partKind(partId(selectedPart)) === "fixed") {
      message("The selected part is already fixed relative to its parent.");
      return;
    }
    byId("cad-form").elements.part.value = selectedPart;
    fillPartForm();
    const next = setJoint(files, entry, selectedPart, partKind(partId(selectedPart)), "fixed", "", "",
      Number(byId("cad-form").elements.mass.value));
    if (await rebuildProject(next, "Fixing the selected part")) message("The selected part is now fixed relative to its parent.");
  } catch (error) { message(String(error), true); }
};
function renderNamedParts() {
  const filter = byId("named-part-filter").value.trim().toLowerCase();
  const names = [...editableParts.keys()].filter(name => name.replaceAll("_", " ").toLowerCase().includes(filter));
  const rows = names.map(name => {
    const label = document.createElement("label");
    label.className = "inline";
    label.style.display = "block";
    const check = document.createElement("input");
    check.type = "checkbox";
    check.checked = [...selectedParts.values()].some(item => item.name === name);
    check.onchange = () => {
      if (check.checked) selectPart(name);
      else {
        for (const [key, item] of selectedParts) if (item.name === name) selectedParts.delete(key);
        const active = selectedParts.get(selectionKey(selectedPart, clickedShape)) || [...selectedParts.values()].at(-1);
        selectPart(active?.name, active?.shape);
      }
    };
    label.append(check, " " + name.replaceAll("_", " "));
    return label;
  });
  byId("named-part-options").replaceChildren(...rows);
}
byId("edit-part").onclick = () => {
  setSelectionMode(true);
  renderNamedParts();
  byId("named-parts").showModal();
};
byId("named-part-filter").oninput = renderNamedParts;
byId("close-named-parts").onclick = () => byId("named-parts").close();
byId("cad-form").elements.part.onchange = fillPartForm;
byId("cad-form").elements.kind.onchange = updateMotionFields;
byId("cancel-cad").onclick = () => byId("cad-part").close();
byId("select-named-part").onclick = () => {
  const name = byId("cad-form").elements.part.value;
  byId("cad-part").close();
  setSelectionMode(true);
  togglePart(name);
  byId("part-selection").scrollIntoView({block:"nearest"});
};
byId("cad-form").onsubmit = async event => {
  event.preventDefault();
  try {
    const e = event.currentTarget.elements;
    const name = e.part.value, kind = e.kind.value;
    if (kind === "belt") {
      if (byId("setup-powered-belt").disabled) throw Error("Set up two pulley hinges before assigning belt motion.");
      byId("cad-part").close();
      startBeltPicking({body:name});
      return;
    }
    const names = e.group.checked ? selectedBodyNames() : [name];
    let next = files;
    for (const body of names) {
      const id = partId(body);
      const joint = model.body_jntadr[id];
      const pivot = !e.group.checked ? e.pivot.value : joint >= 0
        ? model.jnt_pos.slice(joint * 3, joint * 3 + 3).join(" ") : "0 0 0";
      const proxy = editableParts.get(body)?.body.querySelector(':scope > geom[type="box"][mass]');
      const mass = e.group.checked ? Number(proxy?.getAttribute("mass")) : Number(e.mass.value);
      try { next = setJoint(next, entry, body, partKind(id), kind, e.axis.value, pivot, mass); }
      catch (error) { throw Error(body + ". " + error.message); }
    }
    byId("cad-part").close();
    if (await rebuildProject(next, "Updating part motion")) {
      selectPart(name);
      message(names.length > 1 ? "Motion applied to " + names.length + " bodies." : "Part motion applied. Press Run to test.");
    } else {
      byId("cad-part").showModal();
    }
  } catch (error) {
    const modal = byId("cad-part");
    if (!modal.open) modal.showModal();
    byId("cad-error").textContent = String(error);
  }
};
byId("motor-form").elements.source.onchange = event => {
  const fields = event.target.form.elements;
  fields.name.value = event.target.value === "__new_kraken__" ? "Kraken_new"
    : event.target.value ? selectedMotorName(event.target.value) : "";
};

let motorToRename;
function openRenameMotor(name, joint, gear) {
  motorToRename = name;
  const fields = byId("rename-motor-form").elements;
  fields.name.value = name;
  byId("motor-edit-heading").textContent = joint ? "Edit motor" : "Rename motor";
  byId("motor-drive-edit").hidden = !joint;
  fields.joint.disabled = fields.gear.disabled = !joint;
  fields.joint.replaceChildren(...[...ratioForm.elements.driver.options].map(option => option.cloneNode(true)));
  fields.joint.value = joint || "";
  fields.gear.value = joint ? gear : "";
  byId("rename-motor-error").textContent = "";
  byId("rename-motor").showModal();
}
byId("cancel-motor-rename").onclick = () => byId("rename-motor").close();
byId("delete-motor").onclick = async () => {
  const dialog = byId("rename-motor");
  try {
    const next = deleteMotor(files, entry, motorToRename);
    dialog.close();
    if (await rebuildProject(next, "Deleting the motor")) message("Motor deleted.");
    else dialog.showModal();
  } catch (error) {
    if (!dialog.open) dialog.showModal();
    byId("rename-motor-error").textContent = error.message || String(error);
  }
};
byId("rename-motor-form").onsubmit = async event => {
  event.preventDefault();
  const dialog = byId("rename-motor");
  const fields = event.currentTarget.elements;
  const name = fields.name.value.trim();
  try {
    const edited = fields.joint.disabled ? files : retargetMotor(files, entry, motorToRename, fields.joint.value, Number(fields.gear.value));
    const next = renameMotor(edited, entry, motorToRename, name);
    dialog.close();
    if (next === files) return;
    if (await rebuildProject(next, "Updating the motor")) message("Motor settings saved.");
    else dialog.showModal();
  } catch (error) {
    if (!dialog.open) dialog.showModal();
    byId("rename-motor-error").textContent = error.message || String(error);
  }
};

function selectedDriveJoints() {
  return [...new Set(selectedBodyNames().map(drivingHinge).filter(Boolean))];
}

function checkUnassignedDrivenJoints(joints) {
  for (const document of modelDocuments(files, entry).values()) {
    for (const relation of document.querySelectorAll("equality > joint[joint1]")) {
      const joint = relation.getAttribute("joint1");
      if (joints.includes(joint)) throw Error(joint + " already has a transmission. Remove it from the group to preserve the existing link.");
    }
  }
}

const motorFields = byId("motor-form").elements;
motorFields.separate.onchange = () => {
  if (motorFields.separate.checked) motorFields.group.checked = false;
  motorFields.shaft.disabled = motorFields.separate.checked;
};
motorFields.group.onchange = () => {
  if (motorFields.group.checked) motorFields.separate.checked = false;
  motorFields.shaft.disabled = motorFields.separate.checked;
};

function openMotorForm(shaft, source) {
  byId("motor-error").textContent = "";
  const controls = byId("motor-form").elements;
  const joints = selectedDriveJoints();
  byId("motor-group-option").hidden = byId("motor-separate-option").hidden = joints.length < 2;
  controls.group.checked = joints.length > 1;
  controls.separate.checked = false;
  controls.shaft.disabled = false;
  controls.shaft.value = shaft || joints[0] || "";
  controls.reduction.value = "";
  controls.limit.value = "";
  controls.source.value = [...controls.source.options].some(option => option.value === source)
    ? source : controls.source.options.length === 2 ? "__new_kraken__" : "";
  if (source) {
    if (shaft) controls.shaft.value = shaft;
    controls.name.value = selectedMotorName(source);
  } else {
    controls.name.value = "Kraken_new";
  }
  byId("motor").showModal();
}
byId("add-motor").onclick = () => openMotorForm();
byId("drive-selected").onclick = () => openMotorForm(drivingHinge(selectedPart), selectedPart);
for (const role of ["driver", "driven"]) {
  byId("selected-" + role).onclick = () => {
    const joint = drivingHinge(selectedPart);
    if (!joint) return;
    ratioForm.elements[role].value = joint;
    message(joint + " set as " + role + " in Transmission.");
  };
}
byId("cancel-motor").onclick = () => byId("motor").close();
byId("motor-form").onsubmit = async event => {
  event.preventDefault();
  try {
    const e = event.currentTarget.elements;
    let next = files;
    const targets = e.separate.checked ? selectedDriveJoints() : [e.shaft.value];
    for (const [index, joint] of targets.entries()) {
      const name = targets.length > 1 ? e.name.value.trim() + "_" + (index + 1) : e.name.value;
      next = addKraken(next, entry, joint, name, Number(e.reduction.value), e.limit.value ? Number(e.limit.value) : 40);
    }
    const driven = e.group.checked ? selectedDriveJoints().filter(name => name !== e.shaft.value) : [];
    if (driven.length) {
      checkUnassignedDrivenJoints(driven);
      const id = name => physics.mj_name2id(model, physics.mjtObj.mjOBJ_JOINT.value, name);
      const axis = name => new THREE.Vector3().fromArray(data.xaxis, id(name) * 3);
      for (const name of driven) {
        next = changeRatio(next, entry, e.shaft.value, name, "1:1", axis(e.shaft.value).dot(axis(name)) < -.99);
      }
    }
    byId("motor").close();
    if (await rebuildProject(next, "Adding a Kraken motor")) {
      message(driven.length ? "One Kraken now drives " + (driven.length + 1) + " linked hinges."
        : targets.length > 1 ? "Added " + targets.length + " Krakens to selected hinges." : "Motor added. Set its voltage and press Run.");
    }
    else byId("motor").showModal();
  } catch (error) {
    if (!byId("motor").open) byId("motor").showModal();
    byId("motor-error").textContent = String(error);
  }
};
try {
  renderer = new THREE.WebGLRenderer({antialias: true});
  renderer.setPixelRatio(Math.min(devicePixelRatio, 1.6));
  const startupError = byId("startup-error");
  renderer.domElement.addEventListener("webglcontextlost", event => {
    event.preventDefault();
    pause();
    startupError.textContent = "The browser paused the 3D display. Close extra simulator tabs to free memory. The display can resume when graphics are available.";
    startupError.hidden = false;
  });
  renderer.domElement.addEventListener("webglcontextrestored", () => {
    startupError.hidden = true;
    needsRender = true;
  });
  viewport.append(renderer.domElement);
  orbit = new OrbitControls(camera, renderer.domElement);
  orbit.addEventListener("change", () => { needsRender = true; });
  new ResizeObserver(() => {
    camera.aspect = viewport.clientWidth / Math.max(1, viewport.clientHeight);
    camera.updateProjectionMatrix();
    renderer.setSize(viewport.clientWidth, viewport.clientHeight, false);
    needsRender = true;
  }).observe(viewport);
  physics = await loadEngine();
  starterModel();
  requestAnimationFrame(animate);
} catch (error) {
  const startupError = byId("startup-error");
  startupError.textContent = "The browser simulator could not start. " + String(error);
  startupError.hidden = false;
}
