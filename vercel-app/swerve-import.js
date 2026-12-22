import {Quaternion, Vector3} from "three";
import {strToU8} from "fflate";
import {krakenAttributes, modelDocuments} from "./model.js";

const podName = /^sds_mk5n_top_assembly__a_(?:_\d+)?$/i;
const radius = .0508;
const halfWidth = .019;

function append(parent, tag, attrs) {
  const node = parent.appendChild(parent.ownerDocument.createElement(tag));
  for (const [name, value] of Object.entries(attrs)) node.setAttribute(name, value);
  return node;
}

function wheelPatch(model, pose, geom) {
  const mesh = model.geom_dataid[geom], first = model.mesh_vertadr[mesh];
  const count = model.mesh_vertnum[mesh], p = geom * 3, m = geom * 9;
  const verts = model.mesh_vert, matrix = pose.geom_xmat, position = pose.geom_xpos;
  let bottom = Infinity;
  for (let i = first * 3; i < (first + count) * 3; i += 3) {
    bottom = Math.min(bottom, position[p+2] + matrix[m+6]*verts[i] + matrix[m+7]*verts[i+1] + matrix[m+8]*verts[i+2]);
  }
  const low = [Infinity, Infinity], high = [-Infinity, -Infinity];
  for (let i = first * 3; i < (first + count) * 3; i += 3) {
    const z = position[p+2] + matrix[m+6]*verts[i] + matrix[m+7]*verts[i+1] + matrix[m+8]*verts[i+2];
    if (z > bottom + .012) continue;
    for (let axis = 0; axis < 2; axis++) {
      const row = m + axis * 3;
      const value = position[p+axis] + matrix[row]*verts[i] + matrix[row+1]*verts[i+1] + matrix[row+2]*verts[i+2];
      low[axis] = Math.min(value, low[axis]);
      high[axis] = Math.max(value, high[axis]);
    }
  }
  return new Vector3((low[0]+high[0])/2, (low[1]+high[1])/2, bottom+radius);
}

export function addSimplifiedSwerve(engine, model, files, entry) {
  const docs = modelDocuments(files, entry);
  const xml = docs.get(entry);
  const pods = [...docs.values()].flatMap(doc => [...doc.querySelectorAll("body[name]")])
    .filter(body => podName.test(body.getAttribute("name")));
  if (pods.length !== 4 || pods.some(body => body.querySelector("joint, freejoint"))) return files;
  const root = [...docs.values()].map(doc => doc.querySelector('worldbody > body[name="root"]')).find(Boolean);
  if (!root?.querySelector(':scope > freejoint[name="frc_chassis_free"]') ||
      pods.some(body => !root.contains(body))) return files;
  const state = new engine.MjData(model);
  try {
    engine.mj_kinematics(model, state);
    const geoms = new Map();
    for (let i = 0; i < model.ngeom; i++) if (model.geom_type[i] === 7 && !geoms.has(model.geom_bodyid[i])) {
      geoms.set(model.geom_bodyid[i], i);
    }
    const placements = pods.map(pod => {
      const id = engine.mj_name2id(model, engine.mjtObj.mjOBJ_BODY.value, pod.getAttribute("name"));
      const geom = geoms.get(id);
      return geom === undefined ? null : {pod, id, center:wheelPatch(model, state, geom)};
    });
    if (placements.some(item => !item || !item.center.toArray().every(Number.isFinite))) return files;
    const rootId = engine.mj_name2id(model, engine.mjtObj.mjOBJ_BODY.value, "root");
    const podIds = new Set(placements.map(({id}) => id));
    const floor = engine.mj_name2id(model, engine.mjtObj.mjOBJ_GEOM.value, "frc_import_floor");
    const skip = new Set(["origin_cube", "gb_pivot_plate", "intake_plate", "intake_plate_1"].map(name =>
      engine.mj_name2id(model, engine.mjtObj.mjOBJ_BODY.value, name)));
    let lowest = Math.min(...placements.map(({center}) => center.z - radius));
    if (floor >= 0) for (let i = 0; i < model.ngeom; i++) {
      const body = model.geom_bodyid[i];
      if (!body || podIds.has(body) || skip.has(body) ||
          !((model.geom_conaffinity[i] & model.geom_contype[floor]) ||
            (model.geom_contype[i] & model.geom_conaffinity[floor]))) continue;
      let ancestor = body;
      while (ancestor > 0 && ancestor !== rootId) ancestor = model.body_parentid[ancestor];
      if (ancestor !== rootId) continue;
      let bottom = state.geom_xpos[i * 3 + 2];
      for (let j = 0; j < 3; j++) {
        const axis = state.geom_xmat[i * 9 + 6 + j];
        bottom += axis * model.geom_aabb[i * 6 + j] - Math.abs(axis) * model.geom_aabb[i * 6 + j + 3];
      }
      lowest = Math.min(lowest, bottom);
    }
    // Equalize all four proxy treads and clear neighboring CAD collision boxes.
    for (const {center} of placements) center.z = lowest + radius - .008;
    const chassisCenter = placements.reduce((sum, item) => sum.add(item.center), new Vector3()).multiplyScalar(.25);
    const plates = ["intake_plate", "intake_plate_1"].map(name =>
      engine.mj_name2id(model, engine.mjtObj.mjOBJ_BODY.value, name));
    const forward = new Vector3(1, 0, 0);
    if (plates.every(id => id > 0)) {
      const front = new Vector3().fromArray(state.xpos, plates[0] * 3)
        .add(new Vector3().fromArray(state.xpos, plates[1] * 3)).multiplyScalar(.5).sub(chassisCenter);
      if (Math.abs(front.y) > Math.abs(front.x)) forward.set(0, Math.sign(front.y), 0);
      else if (Math.abs(front.x) > .01) forward.set(Math.sign(front.x), 0, 0);
    }
    const forwardAxle = new Vector3(-forward.y, forward.x, 0);
    const actuators = xml.documentElement.querySelector(":scope > actuator") ||
      append(xml.documentElement, "actuator", {});
    const changed = new Set([xml, root.ownerDocument]);
    for (const [index, {pod, id, center}] of placements.entries()) {
      changed.add(pod.ownerDocument);
      const q = state.xquat, m = id * 4;
      const inverse = new Quaternion(q[m+1], q[m+2], q[m+3], q[m]).invert();
      const vector = v => v.applyQuaternion(inverse).toArray().join(" ");
      const pos = vector(center.sub(new Vector3().fromArray(state.xpos, id * 3)));
      const up = vector(new Vector3(0, 0, 1)), axle = vector(forwardAxle.clone());
      const prefix = "Swerve_" + (index+1);
      const steering = append(pod, "body", {name:prefix+"_carrier", pos});
      append(steering, "inertial", {pos:"0 0 0", mass:".15", diaginertia:".0003 .0003 .0003"});
      append(steering, "joint", {name:prefix+"_steer", type:"hinge", axis:up, damping:".08"});
      const wheel = append(steering, "body", {name:prefix+"_wheel"});
      append(wheel, "joint", {name:prefix+"_drive", type:"hinge", axis:axle, damping:".008"});
      append(wheel, "geom", {name:prefix+"_tread", type:"cylinder", zaxis:axle, size:radius+" "+halfWidth,
        mass:".2", rgba:".18 .21 .25 1", contype:"8", conaffinity:"1", friction:"1 .008 .001", solref:".012 1"});
      for (const collider of pod.querySelectorAll(":scope > geom")) {
        collider.setAttribute("conaffinity", "0");
        collider.setAttribute("contype", "0");
        if (collider.getAttribute("group") === "3") collider.setAttribute("group", "4");
      }
      append(actuators, "general", krakenAttributes(prefix+"_drive", prefix+"_Drive_Kraken", 6.75, 40));
      append(actuators, "general", krakenAttributes(prefix+"_steer", prefix+"_Steer_Kraken", 12.8, 40));
    }
    const option = xml.documentElement.querySelector(":scope > option") || append(xml.documentElement, "option", {});
    if (!option.hasAttribute("integrator") || option.getAttribute("integrator") === "Euler") {
      option.setAttribute("integrator", "implicitfast");
    }
    const timestep = Number(option.getAttribute("timestep")) || .002;
    if (timestep > .001) option.setAttribute("timestep", ".001");
    const next = {...files}, writer = new XMLSerializer();
    for (const [path, doc] of docs) if (changed.has(doc)) next[path] = strToU8(writer.serializeToString(doc));
    return next;
  } finally {
    state.delete();
  }
}

export function usePlateMeshesForSwerveFloor(files, entry) {
  const docs = modelDocuments(files, entry);
  const all = [...docs.values()];
  if (!all.some(xml => xml.querySelector('joint[name="Swerve_1_drive"]'))) return files;
  const floor = all.map(xml => xml.querySelector('worldbody > geom[name="frc_import_floor"][contype="1"]')).find(Boolean);
  if (!floor) return files;
  const plates = all.flatMap(xml => [...xml.querySelectorAll('body[name="gb_pivot_plate"], body[name="intake_plate"], body[name="intake_plate_1"]')]);
  const targets = plates.flatMap(body => {
    const mesh = body.querySelector(':scope > geom[type="mesh"][mesh]');
    const boxes = [...body.querySelectorAll(':scope > geom[type="box"][group="3"][contype="8"]')]
      .filter(box => Number(box.getAttribute("conaffinity")) & 1);
    return mesh && boxes.length ? [{body, mesh, boxes}] : [];
  });
  if (!targets.length || (Number(floor.getAttribute("conaffinity")) & 8)) return files;

  const replaced = new Set(targets.flatMap(({boxes}) => boxes));
  const contacts = all.flatMap(xml => [...xml.querySelectorAll("[contype], [conaffinity]")]);
  const used = contacts.reduce((mask, node) =>
    mask | Number(node.getAttribute("contype")) | Number(node.getAttribute("conaffinity")), 0);
  let bit = 16;
  while ((used & bit) && bit < 0x40000000) bit *= 2;
  if (used & bit) return files;
  const changed = new Set([floor.ownerDocument]);
  floor.setAttribute("contype", bit);
  for (const node of contacts) {
    const affinity = Number(node.getAttribute("conaffinity"));
    if (replaced.has(node) || !(affinity & 1)) continue;
    node.setAttribute("conaffinity", affinity | bit);
    changed.add(node.ownerDocument);
  }
  for (const {body, mesh} of targets) {
    const contact = mesh.cloneNode(false);
    contact.setAttribute("name", "frc_floor_mesh_" + body.getAttribute("name"));
    contact.setAttribute("group", "4");
    contact.setAttribute("rgba", "0 0 0 0");
    contact.setAttribute("mass", "0");
    contact.removeAttribute("density");
    contact.setAttribute("contype", "0");
    contact.setAttribute("conaffinity", bit);
    body.appendChild(contact);
    changed.add(body.ownerDocument);
  }
  const next = {...files}, writer = new XMLSerializer();
  for (const [path, doc] of docs) if (changed.has(doc)) next[path] = strToU8(writer.serializeToString(doc));
  return next;
}