import {strFromU8, strToU8} from "fflate";
import {compile, modelDocuments} from "./model.js";

const floorName = "frc_import_floor";
const floorTag = '<geom name="frc_import_floor" type="plane" size="0 0 .05" pos="0 0 0" rgba=".22 .28 .35 1" contype="1" conaffinity="7" priority="3" solref=".004 1"/>';

export function stageImportFloor(imported, model) {
  for (let i = 0; i < model.ngeom; i++) {
    if (model.geom_type[i] === 0 && model.geom_bodyid[i] === 0 &&
        (model.geom_contype[i] || model.geom_conaffinity[i])) return false;
  }
  const xml = strFromU8(imported.files[imported.entry]);
  if (!/<worldbody\b[^>]*>/.test(xml)) return false;
  imported.files[imported.entry] = strToU8(xml.replace(/<worldbody\b[^>]*>/, tag => tag + floorTag));
  return true;
}

export function placeImportFloor(engine, imported, model) {
  const id = engine.mj_name2id(model, engine.mjtObj.mjOBJ_GEOM.value, floorName);
  if (id < 0) return;
  const data = new engine.MjData(model);
  const lower = [Infinity, Infinity, Infinity];
  const upper = [-Infinity, -Infinity, -Infinity];
  try {
    engine.mj_forward(model, data);
    for (let i = 0; i < model.ngeom; i++) {
      if (model.geom_type[i] === 0 || model.geom_group[i] === 3) continue;
      const aabb = i * 6;
      for (let axis = 0; axis < 3; axis++) {
        let center = data.geom_xpos[i * 3 + axis], half = 0;
        for (let j = 0; j < 3; j++) {
          const weight = data.geom_xmat[i * 9 + axis * 3 + j];
          center += weight * model.geom_aabb[aabb + j];
          half += Math.abs(weight) * model.geom_aabb[aabb + j + 3];
        }
        lower[axis] = Math.min(lower[axis], center - half);
        upper[axis] = Math.max(upper[axis], center + half);
      }
    }
  } finally {
    data.delete();
  }
  const height = Number.isFinite(lower[2]) ? lower[2] - .002 : 0;
  const xml = strFromU8(imported.files[imported.entry]);
  const updated = floorTag.replace('pos="0 0 0"', 'pos="0 0 ' + height.toFixed(6) + '"');
  let framed = xml.replace(floorTag, updated);
  if (lower.every(Number.isFinite) && !/<statistic\b/.test(framed)) {
    const center = lower.map((value, i) => (upper[i] + value) / 2);
    const extent = Math.max(.1, ...lower.map((value, i) => upper[i] - value));
    const stat = '<statistic center="' + center.join(" ") + '" extent="' + extent + '"/>';
    framed = framed.replace(/<worldbody\b/, stat + "<worldbody");
    const stats = model.stat;
    stats.center.set(center);
    stats.extent = extent;
    stats.delete();
  }
  imported.files[imported.entry] = strToU8(framed);
  model.geom_pos[id * 3 + 2] = height;
  imported.notice += " Added a floor below the assembly.";
}

export function compileFloorModel(engine, imported) {
  const model = compile(engine, imported.files, imported.entry);
  try {
    placeImportFloor(engine, imported, model);
    return model;
  } catch (error) {
    model.delete();
    throw error;
  }
}

export function releaseImportedChassis(files, entry) {
  for (const [path, xml] of modelDocuments(files, entry)) {
    const root = xml.querySelector('worldbody > body[name="root"]');
    if (!root || root.querySelector(":scope > joint, :scope > freejoint") ||
        !root.querySelector('body[name^="chassis_assembly"]') ||
        root.querySelectorAll('body[name^="sds_mk5n_top_assembly"]').length !== 4) continue;
    const free = xml.createElement("freejoint");
    free.setAttribute("name", "frc_chassis_free");
    root.prepend(free);
    const position = (root.getAttribute("pos") || "0 0 0").trim().split(/\s+/).map(Number);
    position[2] += .04;
    root.setAttribute("pos", position.join(" "));
    if (!root.querySelector(":scope > inertial, :scope > geom")) {
      // The export uses an empty root. Its chassis and other mass stay on the CAD bodies.
      const inertia = xml.createElement("inertial");
      inertia.setAttribute("pos", "0 0 0");
      inertia.setAttribute("mass", ".001");
      inertia.setAttribute("diaginertia", ".000001 .000001 .000001");
      root.prepend(inertia);
    }
    return {...files, [path]:strToU8(new XMLSerializer().serializeToString(xml))};
  }
  return files;
}
export function removeImportOriginCube(files, entry) {
  const docs = modelDocuments(files, entry);
  for (const [path, xml] of docs) {
    const cube = xml.querySelector('body[name="origin_cube"]');
    if (!cube?.querySelector(':scope > geom[mesh="Origin_Cube"]') ||
        cube.querySelector(":scope > joint, :scope > freejoint")) continue;
    const geoms = [...cube.querySelectorAll(":scope > geom")];
    if ([...docs.values()].some(doc => [...doc.querySelectorAll("[body], [body1], [body2], [objname], [refname], [geom1], [geom2]")].some(node =>
      ["body","body1","body2","objname","refname"].some(attr => node.getAttribute(attr) === "origin_cube") ||
      ["geom1","geom2"].some(attr => node.hasAttribute(attr) && geoms.some(geom => geom.getAttribute("name") === node.getAttribute(attr)))))) continue;
    const frame = xml.createElement("frame");
    for (const attr of ["pos","quat","euler","axisangle","xyaxes","zaxis","childclass"]) {
      if (cube.hasAttribute(attr)) frame.setAttribute(attr, cube.getAttribute(attr));
    }
    for (const child of [...cube.children]) {
      if (child.tagName !== "geom" && child.tagName !== "inertial") frame.append(child);
    }
    cube.replaceWith(frame);
    return {...files, [path]:strToU8(new XMLSerializer().serializeToString(xml))};
  }
  return files;
}