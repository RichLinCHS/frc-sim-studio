import {strToU8} from "fflate";
import {modelDocuments} from "./model.js";

export function attachHardware(files, entry, source, target, position, quaternion, {keepChildren = false, lockHinge = false, lockFree = false} = {}) {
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
  const changed = new Set([from.path, to.path]);
  const joints = [...from.body.querySelectorAll(":scope > joint, :scope > freejoint")];
  if (joints.length) {
    const joint = joints[0];
    const name = joint.getAttribute("name");
    const free = joint.tagName === "freejoint" || joint.getAttribute("type") === "free";
    const canLock = joints.length === 1 && (free ? lockFree : lockHinge && joint.tagName === "joint");
    const referenced = [...documents.values()].some(xml =>
      [...xml.querySelectorAll("[joint], [joint1], [joint2], [objtype=joint], [reftype=joint], key[qpos], key[qvel]")].some(node =>
        node.tagName === "key" || (name && ["joint", "joint1", "joint2", "objname", "refname"].some(key => node.getAttribute(key) === name))));
    if (!canLock || referenced) {
      if (keepChildren) return files;
      throw Error(referenced ? "This part's joint is used by a motor, constraint, sensor, or keyframe."
        : "Fix the hardware's own joint before attaching it.");
    }
    joint.remove();
    if (free) {
      let wasGamePiece = ["foam_piece", "game_piece", "example_foam_piece"].includes(source);
      for (const [path, xml] of documents) {
        const marker = xml.querySelector('custom > text[name="frc_imported_game_piece"]');
        if (marker?.getAttribute("data") !== source) continue;
        marker.remove();
        changed.add(path);
        wasGamePiece = true;
      }
      if (wasGamePiece) {
        for (const geom of from.body.querySelectorAll("geom")) {
          if (!(Number(geom.getAttribute("contype")) || Number(geom.getAttribute("conaffinity")))) continue;
          geom.setAttribute("contype", "8");
          geom.setAttribute("conaffinity", "1");
        }
      }
    }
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
  for (const path of changed) next[path] = strToU8(writer.serializeToString(documents.get(path)));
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

function mountReferences(documents) {
  const jointsInUse = new Set();
  for (const xml of documents.values()) {
    for (const node of xml.querySelectorAll("[joint], [joint1], [joint2], [objtype=joint], [reftype=joint], [body1], [body2], key[qpos], key[qvel]")) {
      if (node.tagName === "key") jointsInUse.add(node);
      for (const key of ["joint", "joint1", "joint2", "objname", "refname", "body1", "body2"]) jointsInUse.add(node.getAttribute(key));
    }
  }
  return jointsInUse;
}

function importedMate(body) {
  const wrapper = body.parentElement;
  const mate = wrapper?.getAttribute("name") || "";
  if (wrapper?.tagName !== "body" || !/^(?:cylindrical|pin_slot)_\d+(?:_loop_closure)?$/.test(mate) ||
      wrapper.querySelectorAll(":scope > body").length !== 1 || wrapper.querySelector(":scope > geom, :scope > frame")) return null;
  const inner = body.querySelectorAll(":scope > joint, :scope > freejoint");
  const outer = wrapper.querySelectorAll(":scope > joint, :scope > freejoint");
  if (inner.length !== 1 || inner[0].getAttribute("name") !== mate + "_1" || outer.length > 1 ||
      (outer.length && (outer[0].getAttribute("name") !== mate || outer[0].getAttribute("type") !== "slide"))) return null;
  return {wrapper, inner:inner[0], outer:outer[0]};
}

function mountReferenced(used, body, mate, includeHinge = true) {
  return used.has(body.getAttribute("name")) || used.has(mate.wrapper.getAttribute("name")) ||
    (mate.outer && used.has(mate.outer.getAttribute("name"))) ||
    (includeHinge && used.has(mate.inner.getAttribute("name"))) ||
    [...used].some(value => value?.tagName === "key");
}

export function fastenImportedMate(files, entry, name) {
  const documents = modelDocuments(files, entry);
  const used = mountReferences(documents);
  for (const [path, xml] of documents) {
    const selected = [...xml.querySelectorAll("body[name]")].find(body => body.getAttribute("name") === name);
    if (!selected) continue;
    const body = importedMate(selected) ? selected : selected.querySelector(":scope > body");
    const mate = body && importedMate(body);
    if (!mate) break;
    if (mountReferenced(used, body, mate)) throw Error("This mate is referenced by a motor, constraint, sensor, or keyframe.");
    mate.outer?.remove();
    mate.inner.remove();
    return {...files, [path]:strToU8(new XMLSerializer().serializeToString(xml))};
  }
  throw Error("Select the part or helper body of an imported cylindrical or pin-slot mate.");
}

export function stabilizeIntakeFixtures(files, entry) {
  const documents = modelDocuments(files, entry);
  const jointsInUse = mountReferences(documents);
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
      const motorHousing = /^kraken_x60_brushless_motor(?:_\d+)?$/i.test(name) &&
        body.querySelector(':scope > geom[mesh="Kraken_X60_Brushless_Motor"]');
      const gearboxMount = /^maxplanetary_output_slice(?:_\d+)?$/i.test(name) &&
        body.querySelector('body[name^="kraken_x60_brushless_motor"] geom[mesh="Kraken_X60_Brushless_Motor"]');
      const fixture = bearingHat || chain || motorHousing || gearboxMount ||
        /bearing_retention_plate|pivot_belt_guard|time_of_flight_sensor|(?:^|_)\d+t_+.*_wide_belt(?:_|$)/i.test(name);
      const retentionPlate = /bearing_retention_plate/i.test(name);
      if ((!fixture && !sprocket) || (/loop_closure/i.test(name) && !bearingHat && !retentionPlate)) continue;
      const inner = body.querySelectorAll(":scope > joint, :scope > freejoint");
      const innerName = inner[0]?.getAttribute("name") || "";
      const mate = importedMate(body);
      let secured = false;
      if (mate && (!sprocket || mate.outer) && !mountReferenced(jointsInUse, body, mate, !sprocket)) {
        mate.outer?.remove();
        if (!sprocket) mate.inner.remove();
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
