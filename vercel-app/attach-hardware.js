import {strToU8} from "fflate";
import {modelDocuments} from "./model.js";

export function attachHardware(files, entry, source, target, position, quaternion, keepChildren = false) {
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
  if (from.body.querySelector(":scope > joint, :scope > freejoint")) {
    throw Error("Fix the hardware's own joint before attaching it.");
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
