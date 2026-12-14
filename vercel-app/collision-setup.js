import {strToU8} from "fflate";
import {modelDocuments} from "./model.js";

export function addCollisionShapes(files, entry, shapes) {
  const documents = modelDocuments(files, entry);
  const bodies = new Map();
  const usedNames = new Set();
  for (const [path, xml] of documents) {
    for (const node of xml.querySelectorAll("body[name]")) bodies.set(node.getAttribute("name"), {path, node});
    for (const node of xml.querySelectorAll("geom[name]")) usedNames.add(node.getAttribute("name"));
  }
  const modified = new Set();
  let suffix = 1;
  for (const shape of shapes) {
    const body = bodies.get(shape.body);
    if (!body) throw Error("Could not find the selected body in the model files.");
    const geom = body.node.ownerDocument.createElement("geom");
    let name;
    do { name = "frc_collider_" + suffix++; } while (usedNames.has(name));
    const attrs = {
      name, type: shape.type, pos: shape.center.map(value => value / 1000).join(" "),
      contype: "8", conaffinity: "1", rgba: "0 0 0 0", group: "3", density: "0"
    };
    if (shape.type === "box") {
      attrs.size = shape.dimensions.map(value => value / 2000).join(" ");
    } else {
      attrs.size = shape.dimensions[0] / 2000 + " " + shape.dimensions[1] / 2000;
      const axis = [[1, 0, 0], [0, 1, 0], [0, 0, 1]][shape.axis];
      attrs.zaxis = axis.join(" ");
    }
    for (const [key, value] of Object.entries(attrs)) geom.setAttribute(key, value);
    body.node.appendChild(geom);
    modified.add(body.path);
  }
  const next = {...files};
  const serializer = new XMLSerializer();
  for (const path of modified) next[path] = strToU8(serializer.serializeToString(documents.get(path)));
  return next;
}
