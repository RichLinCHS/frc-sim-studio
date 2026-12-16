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
  const configured = records(xml).filter(item => item.driven !== driven);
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
    const mesh = new THREE.InstancedMesh(
      new THREE.BoxGeometry(.005, .0025, .0025),
      new THREE.MeshBasicMaterial({color:0x7be9d0}), 32);
    mesh.frustumCulled = false;
    group.add(mesh);
    return [{driver, driven, ratio, body, radius:config.radius, mesh}];
  });
}

const point = new THREE.Vector3(), tangent = new THREE.Vector3(), transform = new THREE.Matrix4();
const rotation = new THREE.Quaternion(), markerAxis = new THREE.Vector3(1, 0, 0);

export function updateBeltMarkers(belts, model, data) {
  for (const {driver, driven, ratio, body, radius:r1, mesh} of belts) {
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
    if (!mesh.visible) continue;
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
    for (let i = 0; i < mesh.count; i++) {
      let s = ((i * length / mesh.count + travel) % length + length) % length;
      if (s < straight) {
        point.copy(start).lerp(end, s / straight);
        tangent.copy(end).sub(start);
      } else if ((s -= straight) < arcB) {
        const angle = theta + (sign < 0 ? Math.PI : 0) - sign * s / r2;
        point.copy(b).addScaledVector(normal(angle), r2);
        tangent.copy(normal(angle - sign * Math.PI / 2));
      } else if ((s -= arcB) < straight) {
        point.copy(backStart).lerp(backEnd, s / straight);
        tangent.copy(backEnd).sub(backStart);
      } else {
        const angle = -theta - (s - straight) / r1;
        point.copy(a).addScaledVector(normal(angle), r1);
        tangent.copy(normal(angle - Math.PI / 2));
      }
      rotation.setFromUnitVectors(markerAxis, tangent.normalize());
      transform.makeRotationFromQuaternion(rotation).setPosition(point);
      mesh.setMatrixAt(i, transform);
    }
    mesh.instanceMatrix.needsUpdate = true;
  }
}
