import loadMujoco from "@mujoco/mujoco";
import { unzipSync, zipSync, strFromU8, strToU8 } from "fflate";

export const loadEngine = loadMujoco;
export const MAX_IMPORT_BYTES = 100 * 1024 * 1024;
export function entryFile(files) {
  const paths = Object.keys(files).filter(name => /\.xml$/i.test(name));
  const preferred = paths.filter(name => /(?:^|\/)(scene|Intake-compliant-wheels|Intake-CAD-drivetrain)\.xml$/.test(name));
  const candidate = preferred.length === 1 ? preferred[0] : paths.length === 1 ? paths[0] : null;
  if (!candidate) throw Error("Use a ZIP with one MJCF entry point, or name the main file scene.xml.");
  return candidate;
}

export function unpack(bytes, name) {
  if (bytes.byteLength > MAX_IMPORT_BYTES) throw Error("Choose a model under 100 MiB.");
  const files = /\.(?:zip|mjz)$/i.test(name) ? unzipSync(bytes, {
    filter: item => !item.name.endsWith("/") && /\.(?:xml|urdf|step|stp|igs|iges|stl|obj|glb|msh|png|jpg|jpeg|hfield|bin|mtl)$/i.test(item.name)
  }) : {[name]: bytes};
  for (const path of Object.keys(files)) {
    if (path.split("/").includes("..") || path.includes("\\") || path.startsWith("/") || path.includes(":")) {
      throw Error("The project contains an invalid asset path.");
    }
  }
  return files;
}

export function compile(engine, files, entry) {
  const vfs = new engine.MjVFS();
  try {
    for (const [path, value] of Object.entries(files)) vfs.addBuffer(path, value);
    return engine.MjModel.from_xml_path(entry, vfs);
  } finally {
    vfs.delete();
  }
}

export function loadCompiled(engine, bytes) {
  const vfs = new engine.MjVFS();
  try {
    vfs.addBuffer("import.mjb", bytes);
    return engine.MjModel.from_binary_path("import.mjb", vfs);
  } finally {
    vfs.delete();
  }
}

export function saveZip(files, entry) {
  const root = entry && !entry.includes("/") && entry !== "model.xml";
  const modelIsIncluded = root && Object.hasOwn(files, "model.xml") && modelDocuments(files, entry).has("model.xml");
  const archive = root && !modelIsIncluded ? {...files, "model.xml": files[entry]} : files;
  return zipSync(archive, {level: 3});
}

export function changeRatio(files, entry, driver, driven, ratio, reverse) {
  if (driver === driven || !driver || !driven) throw Error("Choose two different shafts.");
  const parts = /^\s*(\d+(?:\.\d+)?)\s*:\s*(\d+(?:\.\d+)?)\s*$/.exec(ratio);
  const multiplier = parts ? Number(parts[1]) / Number(parts[2]) : NaN;
  if (!Number.isFinite(multiplier) || multiplier < .001 || multiplier > 1000) throw Error("Enter a ratio such as 16:32.");
  const parser = new DOMParser();
  const xml = parser.parseFromString(strFromU8(files[entry]), "application/xml");
  const root = xml.documentElement;
  if (root.tagName !== "mujoco") throw Error("Open an MJCF model to edit transmissions.");
  let equality = root.querySelector(":scope > equality");
  if (!equality) equality = root.appendChild(xml.createElement("equality"));
  const existing = [...equality.children].filter(node => node.tagName === "joint");
  const edges = new Map(existing.map(node => [node.getAttribute("joint1"), node.getAttribute("joint2")]));
  const seen = new Set();
  for (let cursor = driver; cursor && !seen.has(cursor); cursor = edges.get(cursor)) {
    if (cursor === driven) throw Error("This ratio would create a transmission loop.");
    seen.add(cursor);
  }
  existing.filter(node => node.getAttribute("joint1") === driven).forEach(node => node.remove());
  const joint = equality.appendChild(xml.createElement("joint"));
  joint.setAttribute("joint1", driven);
  joint.setAttribute("joint2", driver);
  joint.setAttribute("polycoef", "0 " + (reverse ? -multiplier : multiplier) + " 0 0 0");
  joint.setAttribute("solref", ".004 1");
  return {...files, [entry]: strToU8(new XMLSerializer().serializeToString(xml))};
}

export function addKraken(files, entry, shaft, name, reduction, currentLimit) {
  name = name.trim().replace(/\s+/g, "_");
  if (!shaft) throw Error("Choose a powered joint.");
  if (!/^[A-Za-z][A-Za-z0-9_]*$/.test(name)) throw Error("Start the motor name with a letter. Use letters, numbers, spaces, or underscores.");
  if (!Number.isFinite(reduction) || reduction <= 0 || !Number.isFinite(currentLimit) ||
      currentLimit <= 0 || currentLimit > 366) throw Error("Enter a positive reduction and a current limit up to 366 A.");
  const xml = new DOMParser().parseFromString(strFromU8(files[entry]), "application/xml");
  const root = xml.documentElement;
  let actuators = root.querySelector(":scope > actuator");
  if (!actuators) actuators = root.appendChild(xml.createElement("actuator"));
  if ([...actuators.children].some(item => item.getAttribute("name") === name)) {
    throw Error("That motor name already exists.");
  }
  const motor = actuators.appendChild(xml.createElement("general"));
  const attributes = krakenAttributes(shaft, name, reduction, currentLimit);
  for (const [key, value] of Object.entries(attributes)) motor.setAttribute(key, value);
  return {...files, [entry]: strToU8(new XMLSerializer().serializeToString(xml))};
}

export function modelDocuments(files, entry) {
  const parser = new DOMParser();
  const documents = new Map();
  const base = entry.split("/").slice(0, -1).join("/");
  function visit(path) {
    if (!Object.hasOwn(files, path) || documents.has(path)) return;
    const xml = parser.parseFromString(strFromU8(files[path]), "application/xml");
    documents.set(path, xml);
    for (const include of xml.querySelectorAll("include[file]")) {
      const requested = include.getAttribute("file").replace(/^\.\//, "");
      const relative = base ? base + "/" + requested : requested;
      visit(Object.hasOwn(files, relative) ? relative : requested);
    }
  }
  visit(entry);
  return documents;
}

export function krakenAttributes(shaft, name, reduction, currentLimit) {
  const resistance = 12 / 366, kt = 7.09 / 366;
  const gain = kt / resistance, ke = (12 - 2 * resistance) / (6000 * 2 * Math.PI / 60);
  const cap = currentLimit * kt;
  return {name, joint: shaft, gear: reduction, gaintype: "fixed", gainprm: gain,
    biastype: "affine", biasprm: "0 0 " + (-gain * ke), ctrllimited: "true", ctrlrange: "-12 12",
    forcelimited: "true", forcerange: -cap + " " + cap};
}

export function motorRenames(xml) {
  const record = xml.querySelector('custom > text[name="frc_motor_renames"]');
  try { return new Map(JSON.parse(record?.getAttribute("data") || "[]")); }
  catch { return new Map(); }
}

export function retargetMotor(files, entry, name, joint, gear) {
  if (!joint || !Number.isFinite(gear) || !gear) throw Error("Choose a powered hinge and enter a nonzero ratio.");
  for (const [path, xml] of modelDocuments(files, entry)) {
    const motor = [...xml.querySelectorAll("actuator > [name][joint]")].find(node => node.getAttribute("name") === name);
    if (!motor) continue;
    const components = (motor.getAttribute("gear") || "").trim().split(/\s+/);
    components[0] = String(gear);
    motor.setAttribute("joint", joint);
    motor.setAttribute("gear", components.join(" "));
    return {...files, [path]: strToU8(new XMLSerializer().serializeToString(xml))};
  }
  throw Error("Could not find a motor with an explicit joint in the project XML.");
}

export function disabledAutoMotors(xml) {
  const record = xml.querySelector('custom > text[name="frc_disabled_auto_motors"]');
  try { return new Set(JSON.parse(record?.getAttribute("data") || "[]")); }
  catch { return new Set(); }
}

export function deleteMotor(files, entry, name) {
  const documents = modelDocuments(files, entry);
  const changed = new Set();
  for (const [path, xml] of documents) {
    const references = [...xml.querySelectorAll("[actuator], [actuator1], [actuator2], [objtype=actuator], [reftype=actuator], key[ctrl], key[act]")];
    if (references.some(node => node.tagName === "key" || ["actuator", "actuator1", "actuator2", "objname", "refname"]
      .some(attr => node.getAttribute(attr) === name))) {
      throw Error("This motor is used by a sensor, constraint, or keyframe. Remove that reference first.");
    }
    const motor = [...xml.querySelectorAll("actuator > [name]")].find(node => node.getAttribute("name") === name);
    if (motor) { motor.remove(); changed.add(path); }
  }
  if (!changed.size) throw Error("Could not find that motor in the project XML.");
  const xml = documents.get(entry);
  const disabled = disabledAutoMotors(xml);
  disabled.add(name);
  for (const [original, current] of motorRenames(xml)) if (current === name) disabled.add(original);
  const root = xml.documentElement;
  const custom = root.querySelector(":scope > custom") || root.appendChild(xml.createElement("custom"));
  const record = custom.querySelector('text[name="frc_disabled_auto_motors"]') || custom.appendChild(xml.createElement("text"));
  record.setAttribute("name", "frc_disabled_auto_motors");
  record.setAttribute("data", JSON.stringify([...disabled]));
  changed.add(entry);
  const next = {...files}, writer = new XMLSerializer();
  for (const path of changed) next[path] = strToU8(writer.serializeToString(documents.get(path)));
  return next;
}

export function renameMotor(files, entry, before, after) {
  if (!/^[A-Za-z][A-Za-z0-9_]*$/.test(after)) throw Error("Start the name with a letter and use only letters, numbers, or underscores.");
  const documents = modelDocuments(files, entry);
  const actuators = [...documents].flatMap(([path, xml]) =>
    [...xml.querySelectorAll("actuator > [name]")].map(node => ({path, node})));
  const source = actuators.find(({node}) => node.getAttribute("name") === before);
  if (!source) throw Error("Could not find that motor in the project XML.");
  if (before === after) return files;
  if (actuators.some(({node}) => node.getAttribute("name") === after)) throw Error("That motor name already exists.");
  source.node.setAttribute("name", after);
  const changed = new Set([source.path, entry]);
  for (const [path, xml] of documents) {
    for (const element of xml.querySelectorAll("[actuator], [actuator1], [actuator2], [objname], [refname]")) {
      for (const attr of ["actuator", "actuator1", "actuator2"]) {
        if (element.getAttribute(attr) === before) { element.setAttribute(attr, after); changed.add(path); }
      }
      for (const [ref, type] of [["objname", "objtype"], ["refname", "reftype"]]) {
        if (element.getAttribute(type) === "actuator" && element.getAttribute(ref) === before) {
          element.setAttribute(ref, after);
          changed.add(path);
        }
      }
    }
  }
  const xml = documents.get(entry);
  const root = xml.documentElement;
  const aliases = motorRenames(xml);
  for (const [original, current] of aliases) if (current === before) aliases.set(original, after);
  if (!aliases.has(before)) aliases.set(before, after);
  const custom = root.querySelector(":scope > custom") || root.appendChild(xml.createElement("custom"));
  const record = custom.querySelector('text[name="frc_motor_renames"]') || custom.appendChild(xml.createElement("text"));
  record.setAttribute("name", "frc_motor_renames");
  record.setAttribute("data", JSON.stringify([...aliases]));
  const saved = {...files};
  const writer = new XMLSerializer();
  for (const path of changed) saved[path] = strToU8(writer.serializeToString(documents.get(path)));
  return saved;
}
