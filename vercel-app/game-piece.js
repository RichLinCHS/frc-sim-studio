import {addFoamFlex} from "./deformable-parts.js";
import {strToU8} from "fflate";
import {modelDocuments} from "./model.js";
import {solidShapeAttributes} from "./solid-shapes.js";

export function importedPieceName(xml) {
  return xml.querySelector('custom > text[name="frc_imported_game_piece"]')?.getAttribute("data");
}

export function saveGamePieceSpawn(files, entry, name, pose) {
  for (const [path, xml] of modelDocuments(files, entry)) {
    const body = [...xml.querySelectorAll("body[name]")].find(node => node.getAttribute("name") === name);
    if (!body) continue;
    // A free joint is world-relative. Move it outside any authored placement frames.
    let mount = body;
    let inheritedClass;
    while (mount.parentElement?.tagName === "frame") {
      mount = mount.parentElement;
      inheritedClass ||= mount.getAttribute("childclass");
    }
    if (mount !== body) {
      if (inheritedClass && !body.hasAttribute("childclass")) body.setAttribute("childclass", inheritedClass);
      mount.after(body);
    }
    for (const attr of ["euler", "axisangle", "xyaxes", "zaxis"]) body.removeAttribute(attr);
    body.setAttribute("pos", pose.slice(0, 3).join(" "));
    body.setAttribute("quat", pose.slice(3, 7).join(" "));
    return {...files, [path]:strToU8(new XMLSerializer().serializeToString(xml))};
  }
  throw Error("The game piece could not be found in the project XML.");
}

export function designateGamePiece(files, entry, name, placement, shape) {
  const documents = modelDocuments(files, entry);
  const main = documents.get(entry);
  if (!main) throw Error("The project model file could not be found.");
  const root = main.documentElement;
  let source, path;
  for (const [key, xml] of documents) {
    const body = [...xml.querySelectorAll("body[name]")].find(node => node.getAttribute("name") === name);
    if (body) { source = body; path = key; break; }
  }
  if (!source) throw Error("The selected part could not be found in the model XML.");
  const free = source.querySelector(':scope > freejoint, :scope > joint[type="free"]');
  const joints = [...source.querySelectorAll("joint, freejoint")].filter(joint => joint !== free);
  if (joints.some(joint => joint.parentElement !== source)) {
    throw Error("This part contains moving child bodies. Select the individual game piece.");
  }
  const jointNames = new Set(joints.map(joint => joint.getAttribute("name")).filter(Boolean));
  for (const xml of documents.values()) {
    for (const ref of xml.querySelectorAll("[joint], [joint1], [joint2], [objname][objtype=joint], [refname][reftype=joint]")) {
      if (["joint", "joint1", "joint2", "objname", "refname"].some(attr => jointNames.has(ref.getAttribute(attr)))) {
        throw Error("This joint is used by a motor, transmission, or sensor. Select a loose part or disconnect the joint first.");
      }
    }
    if ([...xml.querySelectorAll("equality > [body1], equality > [body2]")].some(node =>
      node.getAttribute("body1") === name || node.getAttribute("body2") === name)) {
      throw Error("This part is constrained to the assembly. Select a loose game piece.");
    }
  }
  const world = root.querySelector(":scope > worldbody") || root.appendChild(main.createElement("worldbody"));
  const body = source.ownerDocument === main ? source : main.importNode(source, true);
  if (body !== source) source.remove();
  world.appendChild(body);
  for (const attr of ["euler", "axisangle", "xyaxes", "zaxis"]) body.removeAttribute(attr);
  body.setAttribute("pos", placement.position.join(" "));
  body.setAttribute("quat", placement.rotation.join(" "));
  for (const joint of body.querySelectorAll(':scope > joint:not([type="free"])')) joint.remove();
  if (!free) body.prepend(main.createElement("freejoint"));
  const replaced = new Set();
  for (const geom of body.querySelectorAll("geom")) {
    const key = geom.getAttribute("name");
    if (key) replaced.add(key);
    geom.setAttribute("contype", "0");
    geom.setAttribute("conaffinity", "0");
  }
  const changed = new Set([entry, path]);
  for (const [key, xml] of documents) {
    for (const pair of xml.querySelectorAll("contact > pair")) {
      if (replaced.has(pair.getAttribute("geom1")) || replaced.has(pair.getAttribute("geom2"))) {
        pair.remove();
        changed.add(key);
      }
    }
  }
  const used = new Set([...documents.values()].flatMap(xml =>
    [...xml.querySelectorAll("geom[name]")].map(node => node.getAttribute("name"))));
  let suffix = 1;
  while (used.has("frc_game_piece_contact_" + suffix)) suffix++;
  const collider = body.appendChild(main.createElement("geom"));
  const attrs = {...solidShapeAttributes(shape, "frc_game_piece_contact_" + suffix),
    contype:"1", conaffinity:"15", friction:"1.1 .015 .004", condim:"4"};
  if (!body.querySelector(":scope > inertial")) {
    delete attrs.density;
    attrs.mass = ".22";
    for (const geom of body.querySelectorAll("geom")) if (geom !== collider) {
      geom.removeAttribute("mass");
      geom.setAttribute("density", "0");
    }
  }
  for (const [key, value] of Object.entries(attrs)) collider.setAttribute(key, value);
  if (shape.type === "cylinder") {
    for (const geom of body.querySelectorAll("geom")) {
      if (geom === collider) continue;
      geom.setAttribute("group","4");
      geom.setAttribute("rgba","0 0 0 0");
      geom.removeAttribute("material");
    }
    addFoamFlex(root, body, collider);
  }
  const custom = root.querySelector(":scope > custom") || root.appendChild(main.createElement("custom"));
  const record = custom.querySelector('text[name="frc_imported_game_piece"]') || custom.appendChild(main.createElement("text"));
  record.setAttribute("name", "frc_imported_game_piece");
  record.setAttribute("data", name);
  const serializer = new XMLSerializer();
  const next = {...files};
  for (const key of changed) next[key] = strToU8(serializer.serializeToString(documents.get(key)));
  return next;
}
