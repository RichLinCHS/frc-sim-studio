import {strToU8} from "fflate";
import {partContacts} from "./compliance.js";
import {modelDocuments} from "./model.js";

function cylinderMesh(radius, halfLength, sides, segments, core) {
  const vertices = [], pins = [], elements = [];
  const stride = 1 + 2 * sides;
  for (let layer = 0; layer <= segments; layer++) {
    const z = -halfLength + 2 * halfLength * layer / segments;
    pins.push(vertices.length);
    vertices.push([0, 0, z]);
    for (const scale of [core, 1]) {
      for (let j = 0; j < sides; j++) {
        const angle = 2 * Math.PI * j / sides;
        if (scale === core) pins.push(vertices.length);
        vertices.push([radius * scale * Math.cos(angle), radius * scale * Math.sin(angle), z]);
      }
    }
  }
  const triangles = [];
  for (let j = 0; j < sides; j++) {
    const a = 1 + j, b = 1 + (j + 1) % sides;
    triangles.push([0, a, b], [a, a + sides, b + sides], [a, b + sides, b]);
  }
  function tetrahedron(ids) {
    const [a, b, c, d] = ids.map(id => vertices[id]);
    const u = b.map((value, i) => value - a[i]);
    const v = c.map((value, i) => value - a[i]);
    const w = d.map((value, i) => value - a[i]);
    const determinant = u[0] * (v[1] * w[2] - v[2] * w[1]) -
      u[1] * (v[0] * w[2] - v[2] * w[0]) + u[2] * (v[0] * w[1] - v[1] * w[0]);
    if (determinant < 0) [ids[0], ids[1]] = [ids[1], ids[0]];
    elements.push(...ids);
  }
  for (let layer = 0; layer < segments; layer++) {
    for (const triangle of triangles) {
      const [a, b, c] = [...triangle].sort((x, y) => x - y).map(i => i + layer * stride);
      const A = a + stride, B = b + stride, C = c + stride;
      tetrahedron([a, b, c, C]);
      tetrahedron([a, b, B, C]);
      tetrahedron([a, A, B, C]);
    }
  }
  return {point: vertices.flat().map(value => Number(value.toFixed(8))).join(" "),
    element: elements.join(" "), pins: pins.join(" ")};
}

export function deformableCylinders(model, body) {
  return partContacts(model, body).colliders.filter(i => model.geom_type[i] === 5);
}

function addElement(parent, tag, attributes) {
  const node = parent.appendChild(parent.ownerDocument.createElement(tag));
  for (const [key, value] of Object.entries(attributes)) node.setAttribute(key, value);
  return node;
}

export function addFoamFlex(root, body, collider, modulus = 42000) {
  const [radius, half] = collider.getAttribute("size").trim().split(/\s+/).map(Number);
  const mass = Number(collider.getAttribute("mass")) || .22;
  const mesh = cylinderMesh(radius, half, 12, 4, .20);
  const flex = addElement(body, "flexcomp", {
    name:"frc_foam_" + body.getAttribute("name") + "_" + body.querySelectorAll("flexcomp").length, type:"direct", dim:3, radius:".0004",
    mass:mass*.8, rgba:".95 .45 .07 1", pos:collider.getAttribute("pos") || "0 0 0",
    quat:collider.getAttribute("quat") || "1 0 0 0",
    point:mesh.point, element:mesh.element
  });
  addElement(flex, "elasticity", {young:modulus, poisson:".25", damping:".002"});
  addElement(flex, "contact", {contype:"1", conaffinity:"15", condim:"3", selfcollide:"none",
    friction:"1.1 .01 .001", solref:".004 1", solimp:".99 .999 .001 .5 2"});
  addElement(flex, "pin", {id:mesh.pins});
  collider.setAttribute("size", radius*.20 + " " + half*.90);
  if (collider.hasAttribute("mass")) collider.setAttribute("mass", mass*.2);
  for (const [key,value] of Object.entries({contype:"1", conaffinity:"15", group:"4", rgba:"0 0 0 0",
    priority:"3", solref:".004 1", solimp:".99 .999 .001 .5 2"})) collider.setAttribute(key,value);
  configureFlexModel(root, .001);
}

export function optimizeSavedFoam(files, entry) {
  const docs = modelDocuments(files, entry);
  const xml = docs.get(entry);
  const marked = xml.querySelector('custom > text[name="frc_imported_game_piece"]')?.getAttribute("data");
  if (!marked) return files;
  const flexes = [...docs.values()].flatMap(doc => [...doc.querySelectorAll("flexcomp")]);
  for (const flex of flexes) {
    const body = flex.parentElement;
    if (body.getAttribute("name") !== marked || !flex.getAttribute("name")?.startsWith("frc_foam_") ||
        flex.getAttribute("type") !== "direct" || flex.getAttribute("dim") !== "3") continue;
    const source = flex.getAttribute("point")?.trim().split(/\s+/).map(Number);
    if (source?.length !== 33 * 8 * 3) continue;
    const radius = Math.hypot(source[51], source[52]), half = Math.abs(source[2]);
    if (!(radius > 0 && half > 0)) continue;
    const legacy = cylinderMesh(radius, half, 16, 7, .20);
    const pin = flex.querySelector(":scope > pin");
    if (flex.getAttribute("point") !== legacy.point || flex.getAttribute("element") !== legacy.element ||
        pin?.getAttribute("id") !== legacy.pins) continue;
    const fast = cylinderMesh(radius, half, 12, 4, .20);
    flex.setAttribute("point", fast.point);
    flex.setAttribute("element", fast.element);
    pin.setAttribute("id", fast.pins);
    const option = xml.querySelector('option[integrator="discrete"]');
    const material = flex.querySelector(":scope > elasticity");
    const defaultFoam = Number(material?.getAttribute("young")) === 42000;
    if (flexes.length === 1 && defaultFoam && Number(option?.getAttribute("timestep")) === .00025) {
      option.setAttribute("timestep", ".001");
    }
    const writer = new XMLSerializer();
    const next = {...files};
    for (const [path, doc] of docs) {
      if (doc === xml || doc === flex.ownerDocument) next[path] = strToU8(writer.serializeToString(doc));
    }
    return next;
  }
  return files;
}

function configureFlexModel(root, maxStep) {
  const option = root.querySelector(":scope > option") || addElement(root, "option", {});
  option.setAttribute("integrator", "discrete");
  const timestep = Number(option.getAttribute("timestep"));
  option.setAttribute("timestep", timestep > 0 ? Math.min(timestep, maxStep) : maxStep);
}

// Gent's estimate for solid elastomer. Wheel geometry affects the assembled stiffness.
export function shoreAToModulus(shore) {
  if (!Number.isFinite(shore) || shore < 20 || shore > 80) return NaN;
  return 1000 * .0981 * (56 + 7.62336 * shore) / (.137505 * (254 - 2.54 * shore));
}

function wheelElasticities(body) {
  return body ? [...body.querySelectorAll(':scope > flexcomp[name^="frc_flex_"] > elasticity')] : [];
}

export function wheelElasticModulus(body) {
  const [first] = wheelElasticities(body);
  return first ? Number(first.getAttribute("young")) / 1000 : null;
}

export function makeDeformable(engine, model, files, entry, body, foam, modulus) {
  if (!Number.isFinite(modulus) || modulus <= 0) throw Error("Enter a positive elastic modulus.");
  const cylinders = deformableCylinders(model, body);

  const docs = modelDocuments(files, entry);
  const name = engine.mj_id2name(model, engine.mjtObj.mjOBJ_BODY.value, body);
  let authored, bodyPath;
  for (const [path, xml] of docs) {
    const match = [...xml.querySelectorAll("body[name]")].find(node => node.getAttribute("name") === name);
    if (match) { authored = match; bodyPath = path; break; }
  }
  if (!authored) throw Error("Could not match this part to a body in the model files.");
  const existing = foam ? [] : wheelElasticities(authored);
  if (existing.length) {
    for (const material of existing) material.setAttribute("young", modulus);
    return {...files, [bodyPath]:strToU8(new XMLSerializer().serializeToString(docs.get(bodyPath)))};
  }
  if (!cylinders.length) throw Error("Add a cylindrical collision shape before making this part deformable.");
  const authoredGeoms = [...authored.querySelectorAll("geom")].filter(node => node.closest("body") === authored);
  const all = partContacts(model, body).all;
  const visuals = authoredGeoms.filter(node => foam || node.getAttribute("type") === "mesh" &&
    (authoredGeoms.length === 2 || /wheel|tire|tread|foam/i.test(
      [node.getAttribute("name"), node.getAttribute("mesh")].join(" "))));
  const changed = new Set([entry, bodyPath]);
  for (const id of cylinders) {
    const geomName = engine.mj_id2name(model, engine.mjtObj.mjOBJ_GEOM.value, id);
    const ordinal = authoredGeoms.length === all.length ? authoredGeoms[all.indexOf(id)] : null;
    const collider = authoredGeoms.find(node => node.getAttribute("name") === geomName)
      || (ordinal && !ordinal.hasAttribute("name") ? ordinal : null);
    if (!collider) throw Error("Could not match the cylinder to its editable XML geometry.");
    const radius = model.geom_size[id * 3], half = model.geom_size[id * 3 + 1];
    if (Math.min(radius, half) < .001) throw Error("Deformable cylinders need a radius and half-length of at least 1 mm.");
    if (foam) {
      collider.setAttribute("size", radius + " " + half);
      for (const attr of ["fromto","euler","axisangle","xyaxes","zaxis"]) collider.removeAttribute(attr);
      // The compiled pose is body-relative, while a geom inside a frame is frame-relative.
      authored.appendChild(collider);
      collider.setAttribute("pos", model.geom_pos.slice(id*3,id*3+3).join(" "));
      collider.setAttribute("quat", model.geom_quat.slice(id*4,id*4+4).join(" "));
      addFoamFlex(docs.get(entry).documentElement, authored, collider, modulus);
      const visualIndex = visuals.indexOf(collider);
      if (visualIndex >= 0) visuals.splice(visualIndex, 1);
      continue;
    }
    const core = .58;
    const mesh = cylinderMesh(radius, half, 12, 1, core);
    const mass = Number(collider.getAttribute("mass")) || .055;
    const flex = addElement(authored, "flexcomp", {
      name: "frc_flex_" + name + "_" + id, type: "direct", dim: 3, radius: ".0004", mass: mass * .8,
      rgba: ".13 .25 .66 1",
      pos: model.geom_pos.slice(id * 3, id * 3 + 3).join(" "),
      quat: model.geom_quat.slice(id * 4, id * 4 + 4).join(" "),
      point: mesh.point, element: mesh.element
    });
    addElement(flex, "elasticity", {young: modulus, poisson: ".25", damping: ".002"});
    addElement(flex, "contact", {contype: model.geom_contype[id], conaffinity: model.geom_conaffinity[id],
      selfcollide: "none", condim: "3", friction: "1.1 .01 .001", solref: ".004 1", solimp: ".99 .999 .001 .5 2"});
    addElement(flex, "pin", {id: mesh.pins});
    for (const sibling of authoredGeoms) {
      if (sibling !== collider && sibling.getAttribute("type") === "cylinder" &&
          sibling.getAttribute("group") === "1" && sibling.getAttribute("size") === collider.getAttribute("size") &&
          sibling.getAttribute("pos") === collider.getAttribute("pos")) visuals.push(sibling);
    }
    collider.setAttribute("contype", "0");
    collider.setAttribute("conaffinity", "0");
    collider.setAttribute("group", "4");
    collider.setAttribute("rgba", "0 0 0 0");
    collider.setAttribute("size", radius * core + " " + half);
    if (collider.hasAttribute("mass")) collider.setAttribute("mass", mass * .2);
    if (geomName) for (const [path, document] of docs) {
      for (const pair of document.querySelectorAll("contact > pair")) {
        if (pair.getAttribute("geom1") === geomName || pair.getAttribute("geom2") === geomName) {
          pair.remove();
          changed.add(path);
        }
      }
    }
  }
  for (const geom of visuals) {
    geom.setAttribute("group", "4");
    geom.setAttribute("rgba", "0 0 0 0");
    geom.removeAttribute("material");
  }
  if (!foam) configureFlexModel(docs.get(entry).documentElement, .0005);
  const next = {...files};
  const serializer = new XMLSerializer();
  for (const path of changed) next[path] = strToU8(serializer.serializeToString(docs.get(path)));
  return next;
}
