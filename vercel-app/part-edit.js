import {strToU8} from "fflate";
import {modelDocuments} from "./model.js";

const orientations = ["quat", "euler", "axisangle", "xyaxes", "zaxis"];

function saveDocuments(files, documents, paths) {
  const next = {...files};
  const serializer = new XMLSerializer();
  for (const path of paths) next[path] = strToU8(serializer.serializeToString(documents.get(path)));
  return next;
}

function locateBody(documents, name) {
  for (const [path, xml] of documents) {
    const body = [...xml.querySelectorAll("body[name]")].find(node => node.getAttribute("name") === name);
    if (body) return {path, body};
  }
  throw Error("The selected body cannot be edited in the project XML.");
}

export function reframeShaft(files, entry, name, pose) {
  const documents = modelDocuments(files, entry);
  const {path, body} = locateBody(documents, name);
  if (body.parentElement.tagName === "frame" || !["worldbody", "body"].includes(body.parentElement.tagName)) {
    throw Error(name + " is already inside a separate frame. Adjust it in Set motion.");
  }
  for (const xml of documents.values()) {
    if ([...xml.querySelectorAll("equality > [body1], equality > [body2]")].some(node =>
      node.getAttribute("body1") === name || node.getAttribute("body2") === name)) {
      throw Error(name + " has a body constraint. Set its axis individually.");
    }
  }
  const xml = body.ownerDocument;
  for (const key of orientations) body.removeAttribute(key);
  body.setAttribute("quat", pose.bodyQuaternion.join(" "));
  const frame = xml.createElement("frame");
  frame.setAttribute("quat", pose.inverseQuaternion.join(" "));
  for (const element of [...body.children]) {
    if (["inertial", "joint", "freejoint"].includes(element.tagName)) continue;
    frame.appendChild(element);
  }
  body.appendChild(frame);
  const inertial = body.querySelector(":scope > inertial");
  if (inertial) {
    for (const key of orientations) inertial.removeAttribute(key);
    inertial.removeAttribute("fullinertia");
    inertial.setAttribute("diaginertia", pose.inertiaDiagonal.join(" "));
    inertial.setAttribute("pos", pose.inertiaPosition.join(" "));
    inertial.setAttribute("quat", pose.inertiaQuaternion.join(" "));
  }
  return saveDocuments(files, documents, [path]);
}

export function deletePart(files, entry, name) {
  const documents = modelDocuments(files, entry);
  const {body, path} = locateBody(documents, name);
  const changed = new Set([path]);
  const removed = new Set([name, ...[...body.querySelectorAll("[name]")].map(node => node.getAttribute("name"))]);
  const references = [
    "actuator", "actuator1", "actuator2", "body", "body1", "body2", "camera", "cranksite", "geom",
    "geom1", "geom2", "joint", "joint1", "joint2", "objname", "refname", "refsite", "sidesite",
    "site", "site1", "site2", "slidersite", "target", "tendon", "tendon1", "tendon2"
  ];
  const selector = references.map(attr => "[" + attr + "]").join(",");
  body.remove();
  let found;
  do {
    found = false;
    for (const [file, xml] of documents) {
      for (const element of xml.querySelectorAll(selector)) {
        if (!xml.contains(element) || !references.some(attr => removed.has(element.getAttribute(attr)))) continue;
        const root = element.closest("actuator > *, sensor > *, equality > *, contact > *, tendon > *");
        if (!root) {
          if (element.matches("camera[target], light[target]")) {
            element.removeAttribute("target");
            element.removeAttribute("mode");
            changed.add(file);
            continue;
          }
          throw Error("This part is referenced by " + element.tagName + ". Remove that reference before deleting it.");
        }
        if (root.hasAttribute("name")) removed.add(root.getAttribute("name"));
        root.remove();
        changed.add(file);
        found = true;
      }
    }
  } while (found);
  return saveDocuments(files, documents, changed);
}

export function deleteClickedShape(files, entry, selection) {
  return deleteSelectedShapes(files, entry, [selection]);
}

export function deleteSelectedShapes(files, entry, selections) {
  if (!selections.length) return files;
  const documents = modelDocuments(files, entry);
  const targets = selections.map(selection => {
    const {body, path} = locateBody(documents, selection.body);
    const geoms = [...body.querySelectorAll("geom")].filter(node => node.closest("body") === body);
    const shape = (selection.name && geoms.find(node => node.getAttribute("name") === selection.name)) ||
      (geoms.length === selection.count && !geoms[selection.index]?.hasAttribute("name") ? geoms[selection.index] : null);
    if (!shape) throw Error("Could not match the clicked shape to editable geometry.");
    const proxy = selection.proxy && geoms.find(node => node.getAttribute("name") === selection.proxy);
    return {shape, proxy, path};
  });
  const names = new Set(targets.flatMap(({shape, proxy}) => [shape.getAttribute("name"), proxy?.getAttribute("name")]).filter(Boolean));
  if (names.size) for (const xml of documents.values()) {
    if ([...xml.querySelectorAll("[geom], [geom1], [geom2], [objname][objtype=geom], [refname][reftype=geom]")]
      .some(node => ["geom", "geom1", "geom2", "objname", "refname"].some(key => names.has(node.getAttribute(key))))) {
      throw Error("This shape is used by a contact, tendon, or sensor. Remove that reference first.");
    }
  }
  for (const {shape, proxy} of targets) {
    shape.remove();
    proxy?.remove();
  }
  return saveDocuments(files, documents, new Set(targets.map(target => target.path)));
}

export function detachClickedShape(files, entry, selection, pose) {
  const documents = modelDocuments(files, entry);
  const {body, path} = locateBody(documents, selection.body);
  const geoms = [...body.querySelectorAll("geom")].filter(node => node.closest("body") === body);
  const shape = (selection.name && geoms.find(node => node.getAttribute("name") === selection.name)) ||
    (geoms.length === selection.count && !geoms[selection.index]?.hasAttribute("name") ? geoms[selection.index] : null);
  if (!shape) throw Error("Could not match the clicked shape to editable geometry.");
  if (geoms.length === 1 && !body.querySelector("body")) {
    throw Error("This shape already has its own body. You can delete it directly.");
  }
  const proxy = selection.proxy && geoms.find(node => node.getAttribute("name") === selection.proxy);
  const main = documents.get(entry);
  const root = main.documentElement;
  const world = root.querySelector(":scope > worldbody") || root.appendChild(main.createElement("worldbody"));
  const names = new Set([...documents.values()].flatMap(xml =>
    [...xml.querySelectorAll("body[name]")].map(node => node.getAttribute("name"))));
  const label = (shape.getAttribute("name") || shape.getAttribute("mesh") || shape.getAttribute("type") || "shape")
    .replace(/[^a-z0-9_]/gi, "_");
  let name = "detached_" + label, index = 2;
  while (names.has(name)) name = "detached_" + label + "_" + index++;
  const detached = world.appendChild(main.createElement("body"));
  detached.setAttribute("name", name);
  detached.setAttribute("pos", pose.pos.join(" "));
  detached.setAttribute("quat", pose.quat.join(" "));
  const classOwner = body.closest("body[childclass], frame[childclass]");
  if (classOwner) detached.setAttribute("childclass", classOwner.getAttribute("childclass"));
  for (const geom of [shape, proxy].filter(Boolean)) {
    const frames = [];
    for (let parent = geom.parentElement; parent !== body; parent = parent.parentElement) {
      if (parent.tagName !== "frame") throw Error("The clicked shape uses a structure the app cannot detach.");
      frames.unshift(parent);
    }
    let target = detached;
    for (const frame of frames) target = target.appendChild(main.importNode(frame, false));
    target.appendChild(main.importNode(geom, true));
    geom.remove();
  }
  return {name, files:saveDocuments(files, documents, new Set([path, entry]))};
}

export function seedShaftInertia(files, entry, name, mass, center, diagonal) {
  const documents = modelDocuments(files, entry);
  const {body, path} = locateBody(documents, name);
  const inertial = body.querySelector(":scope > inertial") || body.appendChild(body.ownerDocument.createElement("inertial"));
  for (const key of [...orientations, "fullinertia"]) inertial.removeAttribute(key);
  inertial.setAttribute("mass", mass);
  inertial.setAttribute("pos", center.join(" "));
  inertial.setAttribute("diaginertia", diagonal.join(" "));
  return saveDocuments(files, documents, [path]);
}
