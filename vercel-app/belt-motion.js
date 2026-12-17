import * as THREE from "three";
import {strFromU8, strToU8} from "fflate";

const recordName = "frc_visible_belts";

function records(xml) {
  try {
    return JSON.parse(xml.querySelector('custom > text[name="' + recordName + '"]')?.getAttribute("data") || "[]");
  } catch { return []; }
}

export function existingBeltSetup(bytes, driver, driven, body) {
  const xml = new DOMParser().parseFromString(strFromU8(bytes), "application/xml");
  const relation = [...xml.querySelectorAll("equality > joint[joint2]")].find(node =>
    node.getAttribute("joint1") === driven && node.getAttribute("joint2") === driver);
  const ratio = Number(relation?.getAttribute("polycoef")?.trim().split(/\s+/)[1]);
  const surface = records(xml).find(item => item.driver === driver && item.driven === driven && item.body === body);
  return {ratio, diameter:surface?.radius * 2000};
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

export function buildBeltSurfaces(engine, model, bytes, drawn) {
  const xml = new DOMParser().parseFromString(strFromU8(bytes), "application/xml");
  const jointId = name => engine.mj_name2id(model, engine.mjtObj.mjOBJ_JOINT.value, name);
  const relations = [...xml.querySelectorAll("equality > joint[joint2]")];
  return records(xml).flatMap(config => {
    const driver = jointId(config.driver), driven = jointId(config.driven);
    const relation = relations.find(node =>
      node.getAttribute("joint1") === config.driven && node.getAttribute("joint2") === config.driver);
    const ratio = Number(relation?.getAttribute("polycoef")?.trim().split(/\s+/)[1]);
    const body = config.body ? engine.mj_name2id(model, engine.mjtObj.mjOBJ_BODY.value, config.body) : -1;
    if (driver < 0 || driven < 0 || body < 1 || !Number.isFinite(ratio) || !ratio || !(config.radius > 0)) return [];
    const belongs = id => {
      while (id > 0 && id !== body && !model.body_jntnum[id]) id = model.body_parentid[id];
      return id === body;
    };
    const uniforms = {
      beltA:{value:new THREE.Vector3()}, beltU:{value:new THREE.Vector3()}, beltV:{value:new THREE.Vector3()},
      beltSpan:{value:0}, beltPhase:{value:0}, beltActive:{value:0}
    };
    for (const item of drawn) {
      if (belongs(item.body) && model.geom_group[item.i] !== 3) animateMaterial(item.object.material, uniforms);
    }
    const colliders = [];
    for (let i = 0; i < model.ngeom; i++) {
      if (!belongs(model.geom_bodyid[i]) || !(model.geom_contype[i] || model.geom_conaffinity[i])) continue;
      colliders.push(i);
      model.geom_contype[i] = 8;
      model.geom_conaffinity[i] = 1;
      model.geom_condim[i] = 1;
      model.geom_priority[i] = Math.max(6, model.geom_priority[i]);
    }
    return [{driver, driven, ratio, body, radius:config.radius, uniforms, colliders, path:null}];
  });
}

function animateMaterial(material, uniforms) {
  material.customProgramCacheKey = () => "frc-cad-belt";
  material.onBeforeCompile = shader => {
    Object.assign(shader.uniforms, uniforms);
    shader.vertexShader = "varying vec3 vBeltPoint;\n" + shader.vertexShader.replace("#include <project_vertex>",
      "#include <project_vertex>\nvBeltPoint = (modelMatrix * vec4(transformed, 1.0)).xyz;");
    shader.fragmentShader = `
      varying vec3 vBeltPoint;
      uniform vec3 beltA, beltU, beltV;
      uniform float beltSpan, beltPhase, beltActive;
    ` + shader.fragmentShader.replace("#include <color_fragment>", `
      #include <color_fragment>
      vec3 offset = vBeltPoint - beltA;
      float x = dot(offset, beltU);
      float y = dot(offset, beltV);
      float track = y >= 0.0 ? x : 2.0 * beltSpan - x;
      float rib = cos(6.2831853 * (track - beltPhase) / 0.008);
      diffuseColor.rgb *= 1.0 - beltActive * (0.12 + 0.10 * rib);
    `);
  };
  material.needsUpdate = true;
}

export function updateBeltSurfaces(belts, model, data) {
  for (const belt of belts) {
    const {driver, driven, ratio, body, radius, uniforms} = belt;
    const a = new THREE.Vector3().fromArray(data.xanchor, driver * 3);
    const b = new THREE.Vector3().fromArray(data.xanchor, driven * 3);
    const axis = new THREE.Vector3().fromArray(data.xaxis, driver * 3);
    const alignment = axis.dot(new THREE.Vector3().fromArray(data.xaxis, driven * 3));
    const plane = new THREE.Vector3().fromArray(data.xpos, body * 3);
    a.addScaledVector(axis, plane.clone().sub(a).dot(axis));
    b.addScaledVector(axis, plane.sub(b).dot(axis));
    const u = b.sub(a), span = u.length();
    const k = (radius - Math.sign(ratio * alignment) * radius / Math.abs(ratio)) / span;
    if (Math.abs(alignment) <= .98 || !span || Math.abs(k) >= 1) {
      belt.path = null;
      uniforms.beltActive.value = 0;
      continue;
    }
    u.divideScalar(span);
    const v = new THREE.Vector3().crossVectors(axis, u);
    uniforms.beltA.value.copy(a);
    uniforms.beltU.value.copy(u);
    uniforms.beltV.value.copy(v);
    uniforms.beltSpan.value = span;
    uniforms.beltPhase.value = (-data.qpos[model.jnt_qposadr[driver]] * radius) % .008;
    uniforms.beltActive.value = 1;
    belt.path = {a,u,v,theta:Math.acos(k)};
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
  const q = data.xquat, m = piece * 4;
  const omega = new THREE.Vector3().fromArray(data.qvel, pieceDof + 3)
    .applyQuaternion(new THREE.Quaternion(q[m+1], q[m+2], q[m+3], q[m]));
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
        const {a,u,v,theta} = belt.path;
        const p = new THREE.Vector3().fromArray(contact.pos);
        const direction = p.clone().sub(a).dot(v) >= 0 ? 1 : -1;
        const tangent = u.clone().multiplyScalar(direction*Math.sin(theta)).addScaledVector(v,-Math.cos(theta));
        const normal = new THREE.Vector3().fromArray(contact.frame);
        tangent.addScaledVector(normal, -tangent.dot(normal)).normalize();
        const arm = p.sub(new THREE.Vector3().fromArray(data.xipos,piece*3));
        const joint = model.jnt_dofadr[belt.driver];
        const speed = -data.qvel[joint]*belt.radius;
        const surfaceVelocity = linear.clone().add(omega.clone().cross(arm)).dot(tangent);
        const force = THREE.MathUtils.clamp(20*(speed-surfaceVelocity),-normalForce,normalForce);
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
