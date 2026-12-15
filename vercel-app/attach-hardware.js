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


function mountChainOutsideSprocket(chain) {
  if (chain.querySelector(":scope > joint, :scope > freejoint")) return false;
  let mount = chain;
  const wrapper = chain.parentElement;
  if (/^cylindrical_\d+$/.test(wrapper?.getAttribute("name") || "")) {
    if (wrapper.querySelector(":scope > joint, :scope > freejoint")) return false;
    mount = wrapper;
  }
  const path = [];
  for (let ancestor = mount.parentElement; ancestor && ancestor.tagName !== "worldbody"; ancestor = ancestor.parentElement) {
    path.unshift(ancestor);
    const joint = ancestor.querySelector(":scope > joint, :scope > freejoint");
    if (!joint) continue;
    if (!/sprocket/i.test(ancestor.getAttribute("name") || "")) return false;
    let parent = ancestor.parentElement;
    for (const original of path) {
      const frame = chain.ownerDocument.createElement("frame");
      for (const attr of ["pos", "quat", "euler", "axisangle", "xyaxes", "zaxis", "childclass"]) {
        if (original.hasAttribute(attr)) frame.setAttribute(attr, original.getAttribute(attr));
      }
      parent.appendChild(frame);
      parent = frame;
    }
    parent.appendChild(mount);
    return true;
  }
  return false;
}

export function stabilizeIntakeFixtures(files, entry) {
  const documents = modelDocuments(files, entry);
  const jointsInUse = new Set();
  for (const xml of documents.values()) {
    for (const node of xml.querySelectorAll("[joint], [joint1], [joint2], [objtype=joint], [reftype=joint]")) {
      for (const key of ["joint", "joint1", "joint2", "objname", "refname"]) jointsInUse.add(node.getAttribute(key));
    }
  }
  const repaired = {...files};
  const writer = new XMLSerializer();
  let count = 0;
  for (const [path, xml] of documents) {
    let changed = false;
    for (const body of xml.querySelectorAll("body[name]")) {
      const name = body.getAttribute("name");
      const bearingHat = /bearing_hat/i.test(name);
      const sprocket = /sprocket/i.test(name);
      const chain = /(?:^|_)\d+_links_+.*_chain(?:_|$)/i.test(name);
      const fixture = bearingHat || chain ||
        /bearing_retention_plate|pivot_belt_guard|time_of_flight_sensor|(?:^|_)\d+t_+.*_wide_belt(?:_|$)/i.test(name);
      if ((!fixture && !sprocket) || (/loop_closure/i.test(name) && !bearingHat)) continue;
      const wrapper = body.parentElement;
      const mate = wrapper.getAttribute("name") || "";
      const inner = body.querySelectorAll(":scope > joint, :scope > freejoint");
      const innerName = inner[0]?.getAttribute("name") || "";
      const outer = wrapper.querySelectorAll(":scope > joint, :scope > freejoint");
      const generatedPair = wrapper.tagName === "body" && /^(?:cylindrical|pin_slot)_\d+(?:_loop_closure)?$/.test(mate) &&
        inner.length === 1 && outer.length === 1 && outer[0].getAttribute("name") === mate &&
        outer[0].getAttribute("type") === "slide" && innerName === mate + "_1" &&
        wrapper.querySelectorAll(":scope > body").length === 1 && !wrapper.querySelector(":scope > geom, :scope > frame");
      let secured = false;
      if (generatedPair && !jointsInUse.has(mate) && (sprocket || !jointsInUse.has(innerName))) {
        outer[0].remove();
        if (!sprocket) inner[0].remove();
        secured = true;
      } else if (bearingHat && inner.length === 1 && /^revolute_\d+$/.test(innerName) && !jointsInUse.has(innerName)) {
        inner[0].remove();
        secured = true;
      }
      if (chain && mountChainOutsideSprocket(body)) secured = true;
      if (!secured) continue;
      changed = true;
      count++;
    }
    if (changed) repaired[path] = strToU8(writer.serializeToString(xml));
  }
  return {files:count ? repaired : files, count};
}
