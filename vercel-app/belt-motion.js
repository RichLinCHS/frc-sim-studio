import * as THREE from "three";
import {strFromU8, strToU8} from "fflate";

const recordName = "frc_visible_belts";

function records(xml) {
  try {
    return JSON.parse(xml.querySelector('custom > text[name="' + recordName + '"]')?.getAttribute("data") || "[]");
  } catch { return []; }
}

export function saveBeltMotion(files, entry, driver, driven, diameter, body) {
  if (!Number.isFinite(diameter) || diameter <= 0) throw Error("Enter a positive driving pulley pitch diameter.");
  const xml = new DOMParser().parseFromString(strFromU8(files[entry]), "application/xml");
  const configured = records(xml).filter(item => item.driven !== driven || (item.driver === driver && item.body !== body));
  configured.push({driver, driven, radius:diameter / 2000, body});
  const root = xml.documentElement;
  const custom = root.querySelector(":scope > custom") || root.appendChild(xml.createElement("custom"));
  const record = custom.querySelector('text[name="' + recordName + '"]') || custom.appendChild(xml.createElement("text"));
  record.setAttribute("name", recordName);
  record.setAttribute("data", JSON.stringify(configured));
  return {...files, [entry]:strToU8(new XMLSerializer().serializeToString(xml))};
}

export function makeBeltMarkers(engine, model, bytes, group) {
  group.clear();
  const xml = new DOMParser().parseFromString(strFromU8(bytes), "application/xml");
  const jointId = name => engine.mj_name2id(model, engine.mjtObj.mjOBJ_JOINT.value, name);
  const relations = [...xml.querySelectorAll("equality > joint[joint2]")];
  return records(xml).flatMap(config => {
    const driver = jointId(config.driver), driven = jointId(config.driven);
    const relation = relations.find(node =>
      node.getAttribute("joint1") === config.driven && node.getAttribute("joint2") === config.driver);
    const ratio = Number(relation?.getAttribute("polycoef")?.trim().split(/\s+/)[1]);
    if (driver < 0 || driven < 0 || !Number.isFinite(ratio) || !ratio || !(config.radius > 0)) return [];
    const body = config.body ? engine.mj_name2id(model, engine.mjtObj.mjOBJ_BODY.value, config.body) : -1;
    const surface = new THREE.BufferGeometry();
    surface.setAttribute("position", new THREE.BufferAttribute(new Float32Array(97 * 6), 3));
    surface.setAttribute("uv", new THREE.BufferAttribute(new Float32Array(97 * 4), 2));
    const triangles = [];
    for (let i = 0; i < 192; i += 2) triangles.push(i,i+1,i+2,i+1,i+3,i+2);
    surface.setIndex(triangles);
    const texture = new THREE.DataTexture(new Uint8Array([
      48,51,54,255, 48,51,54,255, 66,69,72,255, 66,69,72,255,
      103,106,109,255, 89,92,95,255, 58,61,64,255, 48,51,54,255
    ]), 8, 1);
    texture.wrapS = THREE.RepeatWrapping;
    texture.magFilter = THREE.LinearFilter;
    texture.needsUpdate = true;
    const mesh = new THREE.Mesh(surface, new THREE.MeshBasicMaterial({map:texture, side:THREE.DoubleSide}));
    mesh.frustumCulled = false;
    group.add(mesh);
    const colliders = [];
    for (let i = 0; i < model.ngeom; i++) {
      if (model.geom_bodyid[i] !== body || !(model.geom_contype[i] || model.geom_conaffinity[i])) continue;
      colliders.push(i);
      model.geom_contype[i] = 8;
      model.geom_conaffinity[i] = 1;
      model.geom_condim[i] = 1;
      model.geom_priority[i] = Math.max(6, model.geom_priority[i]);
    }
    return [{driver, driven, ratio, body, radius:config.radius, mesh, colliders, path:null}];
  });
}

const point = new THREE.Vector3();

export function updateBeltMarkers(belts, model, data) {
  for (const belt of belts) {
    const {driver, driven, ratio, body, radius:r1, mesh} = belt;
    const a = new THREE.Vector3().fromArray(data.xanchor, driver * 3);
    const b = new THREE.Vector3().fromArray(data.xanchor, driven * 3);
    const axis = new THREE.Vector3().fromArray(data.xaxis, driver * 3);
    const alignment = axis.dot(new THREE.Vector3().fromArray(data.xaxis, driven * 3));
    const sign = Math.sign(ratio * alignment);
    const r2 = r1 / Math.abs(ratio);
    const plane = body >= 0 ? new THREE.Vector3().fromArray(data.xpos, body * 3) : a.clone().lerp(b, .5);
    a.addScaledVector(axis, plane.clone().sub(a).dot(axis));
    b.addScaledVector(axis, plane.clone().sub(b).dot(axis));
    const u = b.clone().sub(a), distance = u.length();
    const k = (r1 - sign * r2) / distance;
    mesh.visible = Math.abs(alignment) > .98 && distance > r1 + r2 && Math.abs(k) < 1;
    if (!mesh.visible) { belt.path = null; continue; }
    u.divideScalar(distance);
    const v = new THREE.Vector3().crossVectors(axis, u);
    const theta = Math.acos(k);
    const normal = angle => u.clone().multiplyScalar(Math.cos(angle)).addScaledVector(v, Math.sin(angle));
    const n1 = normal(theta), n2 = normal(-theta);
    const start = a.clone().addScaledVector(n1, r1), end = b.clone().addScaledVector(n1, sign * r2);
    const backStart = b.clone().addScaledVector(n2, sign * r2), backEnd = a.clone().addScaledVector(n2, r1);
    const straight = start.distanceTo(end);
    const arcB = (sign > 0 ? 2 * theta : 2 * Math.PI - 2 * theta) * r2;
    const arcA = (2 * Math.PI - 2 * theta) * r1;
    const length = 2 * straight + arcB + arcA;
    const travel = -data.qpos[model.jnt_qposadr[driver]] * r1;
    let halfWidth = .0045;
    for (const geom of belt.colliders) {
      const m = geom * 9, rotation = data.geom_xmat, h = geom * 6 + 3;
      const half = [0,1,2].reduce((sum, j) => sum + model.geom_aabb[h+j] *
        Math.abs(axis.x*rotation[m+j] + axis.y*rotation[m+j+3] + axis.z*rotation[m+j+6]),0);
      halfWidth = Math.max(halfWidth,half);
    }
    const positions = mesh.geometry.attributes.position, uv = mesh.geometry.attributes.uv;
    for (let i = 0; i <= 96; i++) {
      const arcLength = i * length / 96;
      let s = arcLength;
      if (s < straight) point.copy(start).lerp(end, s / straight);
      else if ((s -= straight) < arcB) {
        const angle = theta + (sign < 0 ? Math.PI : 0) - sign * s / r2;
        point.copy(b).addScaledVector(normal(angle),r2);
      } else if ((s -= arcB) < straight) point.copy(backStart).lerp(backEnd, s / straight);
      else point.copy(a).addScaledVector(normal(-theta - (s - straight) / r1),r1);
      positions.setXYZ(i*2, point.x-axis.x*halfWidth, point.y-axis.y*halfWidth, point.z-axis.z*halfWidth);
      positions.setXYZ(i*2+1, point.x+axis.x*halfWidth, point.y+axis.y*halfWidth, point.z+axis.z*halfWidth);
      const textureU = (arcLength - travel) / .0075;
      uv.setXY(i*2, textureU, 0);
      uv.setXY(i*2+1, textureU, 1);
    }
    positions.needsUpdate = uv.needsUpdate = true;
    belt.path = {a,b,axis,u,v,theta,sign};
  }
}

export function stepWithBeltTraction(model, data, belts, piece, step) {
  if (piece < 0 || !belts.some(belt => belt.path && belt.colliders.length)) return step();
  const contacts = data.contact;
  const restored = new Map();
  const add = (array, i, force) => {
    if (!restored.has(array)) restored.set(array,new Map());
    const original = restored.get(array);
    if (!original.has(i)) original.set(i,array[i]);
    array[i] += force;
  };
  const external = data.xfrc_applied, generalized = data.qfrc_applied;
  const pieceDof = model.jnt_dofadr[model.body_jntadr[piece]];
  const linear = new THREE.Vector3().fromArray(data.qvel,pieceDof);
  try {
    for (let i = 0; i < data.ncon; i++) {
      const contact = contacts.get(i);
      if (!contact) continue;
      try {
        const normalForce = data.efc_force[contact.efc_address];
        if (!(normalForce > 0)) continue;
        const [g1,g2] = contact.geom;
        const belt = belts.find(item => item.path && (item.colliders.includes(g1) || item.colliders.includes(g2)));
        if (!belt) continue;
        const side = belt.colliders.includes(g1) ? 1 : 0;
        const geom = side ? g2 : g1, flex = contact.flex[side];
        const root = geom >= 0 ? model.geom_bodyid[geom] :
          flex >= 0 ? model.flex_vertbodyid[model.flex_vertadr[flex]] : -1;
        if (root !== piece) continue;
        const {a,axis,u,v,theta} = belt.path;
        const p = new THREE.Vector3().fromArray(contact.pos);
        const direction = p.clone().sub(a).dot(v) >= 0 ? 1 : -1;
        const tangent = u.clone().multiplyScalar(direction*Math.sin(theta)).addScaledVector(v,-Math.cos(theta));
        const arm = p.sub(new THREE.Vector3().fromArray(data.xipos,piece*3));
        const joint = model.jnt_dofadr[belt.driver];
        const speed = -data.qvel[joint]*belt.radius;
        const force = THREE.MathUtils.clamp(20*(speed-linear.dot(tangent)),-normalForce,normalForce);
        const vector = tangent.multiplyScalar(force);
        const torque = arm.cross(vector);
        for (let j = 0; j < 3; j++) {
          add(external,piece*6+j,vector.getComponent(j));
          add(external,piece*6+j+3,torque.getComponent(j));
        }
        add(generalized,joint,force*belt.radius);
      } finally { contact.delete(); }
    }
    return step();
  } finally {
    contacts.delete();
    for (const [array, values] of restored) for (const [i, value] of values) array[i]=value;
  }
}
