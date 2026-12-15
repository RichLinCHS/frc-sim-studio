import {strToU8} from "fflate";
import {modelDocuments} from "./model.js";

export function attachHardware(files, entry, source, target, position, quaternion, {keepChildren = false, lockHinge = false} = {}) {
  const documents = modelDocuments(files, entry);
  const bodies = new Map();
  for (const [path, xml] of documents) {
    for (const body of xml.querySelectorAll("body[name]")) bodies.set(body.getAttribute("name"), {path, body});
  }
  const from = bodies.get(source), to = bodies.get(target);
  if (!from || !to || source === target) throw Error("Choose a different parent body.");
  if (from.body.contains(to.body)) {
    if (keepChildren) return files;
    throw Error("A part cannot attach to one of its own children.");
  }
  const joints = [...from.body.querySelectorAll(":scope > joint, :scope > freejoint")];
  if (joints.length) {
    const joint = joints[0];
    const name = joint.getAttribute("name");
    const canLock = lockHinge && joints.length === 1 && joint.tagName === "joint";
    const referenced = name && [...documents.values()].some(xml =>
      [...xml.querySelectorAll("[joint], [joint1], [joint2], [objtype=joint], [reftype=joint], key[qpos], key[qvel]")].some(node =>
        node.tagName === "key" || ["joint", "joint1", "joint2", "objname", "refname"].some(key => node.getAttribute(key) === name)));
    if (!canLock || referenced) {
      if (keepChildren) return files;
      throw Error(referenced ? "This part's joint is used by a motor, constraint, sensor, or keyframe."
        : "Fix the hardware's own joint before attaching it.");
    }
    joint.remove();
  }
  if (keepChildren) {
    const children = [...from.body.children].filter(node => node.tagName === "body");
    if (children.length) {
      const frame = from.body.ownerDocument.createElement("frame");
      for (const attr of ["pos", "quat", "euler", "axisangle", "xyaxes", "zaxis"]) {
        if (from.body.hasAttribute(attr)) frame.setAttribute(attr, from.body.getAttribute(attr));
      }
      from.body.before(frame);
      frame.append(...children);
    }
  }
  const destination = to.body.ownerDocument;
  const body = from.body.ownerDocument === destination ? from.body : destination.importNode(from.body, true);
  if (body !== from.body) from.body.remove();
  for (const key of ["euler", "axisangle", "xyaxes", "zaxis"]) body.removeAttribute(key);
  body.setAttribute("pos", position.join(" "));
  body.setAttribute("quat", quaternion.join(" "));
  to.body.appendChild(body);
  const next = {...files};
  const writer = new XMLSerializer();
  for (const path of new Set([from.path, to.path])) next[path] = strToU8(writer.serializeToString(documents.get(path)));
  return next;
}


export function stabilizeIntakeFixtures(files, entry) {
  const documents = modelDocuments(files, entry);
  const jointsInUse = new Set();
  for (const xml of documents.values()) {
    for (const node of xml.querySelectorAll("[joint], [joint1], [joint2], [objtype=joint]")) {
      for (const key of ["joint", "joint1", "joint2", "objname"]) jointsInUse.add(node.getAttribute(key));
    }
  }
  const repaired = {...files};
  const writer = new XMLSerializer();
  let count = 0;
  for (const [path, xml] of documents) {
    let changed = false;
    for (const body of xml.querySelectorAll("body[name]")) {
      const name = body.getAttribute("name");
      if (/loop_closure/i.test(name) ||
          !/bearing_retention_plate|pivot_belt_guard|time_of_flight_sensor|(?:^|_)\d+(?:t|_links)__?.*?(?:_wide_belt|_chain)(?:_|$)/i.test(name)) continue;
      const wrapper = body.parentElement;
      const mate = wrapper.getAttribute("name") || "";
      if (wrapper.tagName !== "body" || !/^(?:cylindrical|pin_slot)_\d+$/.test(mate)) continue;
      const outer = wrapper.querySelectorAll(":scope > joint, :scope > freejoint");
      const inner = body.querySelectorAll(":scope > joint, :scope > freejoint");
      if (outer.length !== 1 || inner.length !== 1 ||
          outer[0].getAttribute("name") !== mate || inner[0].getAttribute("name") !== mate + "_1" ||
          jointsInUse.has(mate) || jointsInUse.has(mate + "_1") ||
          wrapper.querySelectorAll(":scope > body").length !== 1 || wrapper.querySelector(":scope > geom, :scope > frame")) continue;
      outer[0].remove();
      inner[0].remove();
      changed = true;
      count++;
    }
    if (changed) repaired[path] = strToU8(writer.serializeToString(xml));
  }
  return {files:count ? repaired : files, count};
}
