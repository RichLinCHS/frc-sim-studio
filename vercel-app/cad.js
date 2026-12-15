import {STLLoader} from "three/addons/loaders/STLLoader.js";
import {GLTFLoader} from "three/addons/loaders/GLTFLoader.js";
import {OBJLoader} from "three/addons/loaders/OBJLoader.js";
import {strFromU8, strToU8} from "fflate";
import {entryFile, modelDocuments} from "./model.js";

const baseName = path => path.split("/").at(-1);
const stem = path => baseName(path).replace(/\.[^.]+$/, "");
const CAD = /\.(?:step|stp|igs|iges|stl|obj|glb)$/i;

function safeName(value, fallback) {
  return value.replace(/[^a-zA-Z0-9_]/g, "_").slice(0, 50) || fallback;
}

function joinRelative(base, target) {
  const parts = [...base.split("/").slice(0,-1), ...target.split("/")];
  const clean = [];
  for (const part of parts) {
    if (part === "..") {
      if (!clean.length) return null;
      clean.pop();
    } else if (part && part !== ".") clean.push(part);
  }
  return clean.join("/");
}

async function readCad(path, bytes, stepReader) {
  if (/\.stl$/i.test(path)) {
    const model = new STLLoader().parse(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength));
    return [{name: stem(path), positions: model.attributes.position.array}];
  }
  if (/\.obj$/i.test(path)) {
    const model = new OBJLoader().parse(strFromU8(bytes));
    return model.children.filter(child => child.isMesh).map(child => ({
      name: child.name || stem(path), positions: child.geometry.attributes.position.array,
      indices: child.geometry.index?.array
    }));
  }
  if (/\.glb$/i.test(path)) {
    const gltf = await new GLTFLoader().parseAsync(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength), "");
    gltf.scene.updateMatrixWorld(true);
    const parts = [];
    gltf.scene.traverse(child => {
      if (!child.isMesh) return;
      const geometry = child.geometry.clone().applyMatrix4(child.matrixWorld).rotateX(Math.PI / 2);
      parts.push({name: child.name || stem(path), positions: geometry.attributes.position.array,
                  indices: geometry.index?.array});
    });
    return parts;
  }
  if (!stepReader) {
    const [{default: factory}, {default: wasm}] = await Promise.all([
      import("@sunbox/occt-import-js"),
      import("@sunbox/occt-import-js/dist/occt-import-js.wasm?url"),
    ]);
    stepReader = await factory({locateFile: () => wasm});
  }
  const options = {linearUnit: "meter", linearDeflectionType: "bounding_box_ratio",
    linearDeflection: .002, angularDeflection: .35};
  const result = /\.(?:igs|iges)$/i.test(path) ? stepReader.ReadIgesFile(bytes, options)
    : stepReader.ReadStepFile(bytes, options);
  if (!result.success || !result.meshes.length) throw Error("The CAD file has no usable solid or surface meshes.");
  return result.meshes.map(mesh => ({
    name: mesh.name || stem(path), positions: mesh.attributes.position.array, indices: mesh.index.array
  }));
}

function meshPart(part, scale) {
  const p = part.positions;
  const points = [];
  const ids = new Map();
  const corners = [];
  const min = [Infinity, Infinity, Infinity], max = [-Infinity, -Infinity, -Infinity];
  const facets = part.indices ?? {length: p.length / 3};
  for (let i = 0; i < facets.length; i++) {
    const offset = (part.indices ? facets[i] : i) * 3;
    const point = [p[offset] * scale, p[offset+1] * scale, p[offset+2] * scale];
    if (!point.every(Number.isFinite)) throw Error("A CAD mesh contains invalid coordinates.");
    const key = point.join(",");
    if (!ids.has(key)) {
      points.push(point);
      ids.set(key, points.length);
      point.forEach((v, axis) => {min[axis] = Math.min(min[axis], v); max[axis] = Math.max(max[axis], v);});
    }
    corners.push(ids.get(key));
  }
  if (points.length < 3 || corners.length < 3) return null;
  const center = min.map((v, i) => (v + max[i]) / 2);
  const half = min.map((v, i) => Math.max(.0005, (max[i] - v) / 2));
  const vertices = points.map(point => "v " + point.map((v,i) => (v-center[i]).toPrecision(9)).join(" "));
  for (let index = 0; index + 2 < corners.length; index += 3) {
    const a = corners[index], b = corners[index+1], c = corners[index+2];
    if (a !== b && b !== c && a !== c) vertices.push(`f ${a} ${b} ${c}`);
  }
  return {center, half, obj: strToU8(vertices.join("\n") + "\n"), floor: min[2]};
}

function buildCadScene(parts) {
  const files = {};
  const assets = [], bodies = [];
  const floor = Math.min(...parts.map(part => part.floor));
  for (const [index, part] of parts.entries()) {
    const name = `cad_${index+1}_${safeName(part.name, "part")}`;
    const path = `meshes/part-${index+1}.obj`;
    files[path] = part.obj;
    const position = [...part.center];
    position[2] -= floor;
    assets.push(`<mesh name="${name}" file="${path}"/>`);
    bodies.push(`<body name="${name}" pos="${position.join(" ")}">
      <geom name="${name}_visual" type="mesh" mesh="${name}" rgba=".62 .72 .82 1" contype="0" conaffinity="0" density="0"/>
      <geom name="${name}_collision" type="box" size="${part.half.join(" ")}" rgba="0 0 0 0" mass="1" contype="2" conaffinity="1"/>
    </body>`);
  }
  files["scene.xml"] = strToU8(`<mujoco model="CAD assembly"><compiler angle="radian"/>
    <option timestep=".002"/><asset>${assets.join("")}</asset><worldbody>
    <geom name="floor" type="plane" size="0 0 .05" rgba=".22 .28 .35 1" contype="1" conaffinity="2"/>
    ${bodies.join("")}</worldbody></mujoco>`);
  return {files, entry: "scene.xml", notice: `Imported ${parts.length} part(s). Add a hinge, slide, or free body to test motion. Each part has a 1 kg starting mass and a box collision proxy.`};
}

export function prepareUrdf(files, path) {
  const xml = new DOMParser().parseFromString(strFromU8(files[path]), "application/xml");
  const root = xml.documentElement;
  if (root.tagName !== "robot" || xml.querySelector("parsererror")) throw Error("The URDF is invalid.");
  let extension = root.querySelector(":scope > mujoco");
  if (!extension) extension = root.appendChild(xml.createElement("mujoco"));
  let compiler = extension.querySelector("compiler");
  if (!compiler) compiler = extension.appendChild(xml.createElement("compiler"));
  compiler.setAttribute("discardvisual", "false");
  compiler.setAttribute("strippath", "false");
  compiler.setAttribute("fusestatic", "false");
  // Keep all referenced meshes in the browser's virtual filesystem.
  for (const mesh of root.querySelectorAll("mesh[filename]")) {
    const reference = mesh.getAttribute("filename").replaceAll("\\","/");
    const relative = joinRelative(path, reference);
    const candidates = Object.keys(files).filter(item => baseName(item) === baseName(reference));
    const found = files[relative] ? relative : candidates.length === 1 ? candidates[0] : null;
    if (!found) throw Error(`Missing mesh ${baseName(reference)}. Open the Onshape URDF ZIP with its meshes.`);
    mesh.setAttribute("filename", found);
  }
  const normalized = {...files, "source.urdf": strToU8(new XMLSerializer().serializeToString(xml))};
  return normalized;
}

export function finishUrdf(engine, normalized, path, model) {
  if (!engine.mj_saveLastXML("/converted.xml", model)) throw Error("MuJoCo could not convert the URDF.");
  const converted = new Uint8Array(engine.FS.readFile("/converted.xml"));
  engine.FS.unlink("/converted.xml");
  delete normalized["source.urdf"];
  delete normalized[path];
  normalized["scene.xml"] = converted;
  return {files: normalized, entry: "scene.xml", notice: `Imported URDF with ${model.njnt} joints. Assign motors to the joints you want to drive.`};
}

export async function importProject(engine, files, units, stepReader, chosenEntry) {
  const names = Object.keys(files);
  const urdfs = names.filter(name => /\.urdf$/i.test(name));
  if (chosenEntry && !Object.hasOwn(files, chosenEntry)) throw Error("The selected model file is missing.");
  if (chosenEntry && /\.urdf$/i.test(chosenEntry)) throw Error("Prepare the URDF on the import page.");
  if (chosenEntry || names.some(name => /(?:^|\/)scene\.xml$/i.test(name)) ||
      (!urdfs.length && names.some(name => /\.xml$/i.test(name)))) {
    return {files, entry: chosenEntry || entryFile(files), notice: "MuJoCo project loaded."};
  }
  if (urdfs.length === 1) throw Error("Select the URDF on the import page.");
  if (urdfs.length > 1) throw Error("Choose the main URDF assembly.");
  const paths = Object.keys(files).filter(name => CAD.test(name));
  if (!paths.length) throw Error("Choose MJCF, URDF, STEP, IGES, STL, OBJ, GLB, or a ZIP containing one of these exports.");
  const parts = [];
  for (const path of paths) {
    const isMesh = /\.(?:stl|obj)$/i.test(path);
    for (const part of await readCad(path, files[path], stepReader)) {
      const converted = meshPart(part, isMesh ? (units === "mm" ? .001 : units === "in" ? .0254 : 1) : 1);
      if (converted) parts.push({...converted, name: part.name});
    }
  }
  if (!parts.length || parts.length > 1500) throw Error("Choose a CAD project with 1–1500 mesh parts.");
  return buildCadScene(parts);
}


export function jointEditParts(files, entry) {
  const parts = new Map();
  for (const [path, xml] of modelDocuments(files, entry)) {
    for (const body of xml.querySelectorAll("body[name]")) {
      const joints = [...body.children].filter(item => ["joint", "freejoint"].includes(item.tagName));
      parts.set(body.getAttribute("name"), {path, body, joints});
    }
  }
  return parts;
}

export function setJoint(files, entry, name, current, kind, axis, pivot, mass) {
  const {path, body, joints} = jointEditParts(files, entry).get(name) || {};
  if (!body || joints.length > 1) throw Error("Choose a part with at most one joint.");
  if (!["fixed", "hinge", "slide", "free"].includes(kind)) throw Error("Choose a valid joint.");
  if (kind === "free" && body.parentElement.closest("body")) {
    throw Error("Free fall requires a top-level body. Choose a hinge, slider, or fixed connection.");
  }
  const xml = body.ownerDocument;
  const proxy = name.startsWith("cad_") && body.querySelector(':scope > geom[type="box"][mass]');
  if (proxy) {
    if (!Number.isFinite(mass) || mass <= 0) throw Error("Enter a positive mass.");
    proxy.setAttribute("mass", mass);
  }
  const existing = joints[0];
  const originalName = existing?.getAttribute("name");
  if (originalName && current !== kind) {
    for (const document of modelDocuments(files, entry).values()) {
      if ([...document.querySelectorAll("[joint], [joint1], [joint2]")].some(item =>
        ["joint", "joint1", "joint2"].some(key => item.getAttribute(key) === originalName))) {
        throw Error("This joint is linked to a motor, transmission, or other constraint. Its type must stay the same while that link exists.");
      }
    }
  }
  if (kind === "fixed") {
    existing?.remove();
  } else if (kind === "free") {
    if (current !== "free") {
      existing?.remove();
      const joint = xml.createElement("freejoint");
      if (originalName) joint.setAttribute("name", originalName);
      body.prepend(joint);
    }
  } else {
    const numbers = text => text.trim().split(/[\s,]+/).map(Number);
    const a = numbers(axis), p = numbers(pivot);
    if (a.length !== 3 || p.length !== 3 || ![...a, ...p].every(Number.isFinite) || Math.hypot(...a) < 1e-9) {
      throw Error("Enter a nonzero axis and a three-number local pivot.");
    }
    const joint = existing?.tagName === "joint" ? existing : xml.createElement("joint");
    if (joint !== existing) {
      existing?.remove();
      body.prepend(joint);
      joint.setAttribute("damping", ".0001");
      joint.setAttribute("frictionloss", ".02");
    }
    if (current !== kind) {
      for (const attr of ["range", "ref", "springref", "actuatorfrcrange", "actuatorfrclimited"]) joint.removeAttribute(attr);
      joint.setAttribute("limited", "false");
    }
    joint.setAttribute("name", originalName || name + "_joint");
    joint.setAttribute("type", kind);
    joint.setAttribute("axis", a.join(" "));
    joint.setAttribute("pos", p.join(" "));
  }
  return {...files, [path]: strToU8(new XMLSerializer().serializeToString(xml))};
}
