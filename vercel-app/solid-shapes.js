export function missingSolidShapes(engine, model) {
  const activeBodies = new Set();
  for (let i = 0; i < model.ngeom; i++) {
    if (model.geom_contype[i] && model.geom_conaffinity[i] ||
        (model.geom_contype[i] & 3) || (model.geom_conaffinity[i] & 3)) {
      activeBodies.add(model.geom_bodyid[i]);
    }
  }
  for (let i = 0; i < model.npair; i++) {
    activeBodies.add(model.geom_bodyid[model.pair_geom1[i]]);
    activeBodies.add(model.geom_bodyid[model.pair_geom2[i]]);
  }
  for (let i = 0; i < model.nflex; i++) {
    activeBodies.add(model.flex_vertbodyid[model.flex_vertadr[i]]);
  }
  const geomNames = engine.mjtObj.mjOBJ_GEOM.value;
  const bodyNames = engine.mjtObj.mjOBJ_BODY.value;
  const meshNames = engine.mjtObj.mjOBJ_MESH.value;
  const shapes = [];
  for (let i = 0; i < model.ngeom; i++) {
    const id = model.geom_bodyid[i], type = model.geom_type[i], group = model.geom_group[i];
    if (id < 1 || activeBodies.has(id) || type < 2 || type > 7 || group === 3 || group === 4) continue;
    const material = model.geom_matid[i];
    const alpha = material >= 0 ? model.mat_rgba[material * 4 + 3] : model.geom_rgba[i * 4 + 3];
    if (alpha <= .03) continue;
    const body = engine.mj_id2name(model, bodyNames, id);
    if (!body || body === "emsc") continue;
    const center = Array.from(model.geom_pos.slice(i * 3, i * 3 + 3));
    const rotation = Array.from(model.geom_quat.slice(i * 4, i * 4 + 4));
    const aabb = model.geom_aabb.slice(i * 6, i * 6 + 6);
    const [w, x, y, z] = rotation;
    const [a, b, c] = aabb;
    const u = 2 * (y * c - z * b), v = 2 * (z * a - x * c), t = 2 * (x * b - y * a);
    center[0] += a + w * u + y * t - z * v;
    center[1] += b + w * v + z * u - x * t;
    center[2] += c + w * t + x * v - y * u;
    const spans = Array.from(aabb.slice(3), half => Math.max(.001, 2 * half));
    let shape = {body, type:"box", dimensions:spans.map(value => value * 1000), center:center.map(value => value * 1000), rotation, markedSolid:true};
    if (type === 5) {
      shape = {...shape, type:"cylinder", axis:2, dimensions:Array.from(model.geom_size.slice(i * 3, i * 3 + 2), value => 2000 * value)};
    } else if (type === 7) {
      const label = [body, engine.mj_id2name(model, geomNames, i),
        engine.mj_id2name(model, meshNames, model.geom_dataid[i])].join(" ");
      const order = [0, 1, 2].sort((p, q) => spans[p] - spans[q]);
      const wheel = /wheel|tread|tire/i.test(label) && spans[order[2]] / spans[order[1]] < 1.4;
      const shaft = /shaft/i.test(label) && spans[order[2]] > 3 * spans[order[1]];
      if (wheel || shaft) {
        const axis = wheel ? order[0] : order[2];
        shape = {...shape, type:"cylinder", axis,
          dimensions:[Math.max(...spans.filter((_, index) => index !== axis)) * 1000, spans[axis] * 1000]};
      }
    }
    shapes.push(shape);
  }
  return shapes;
}

export function solidShapeAttributes(shape, name) {
  const attributes = {
    name, type: shape.type, pos: shape.center.map(value => value / 1000).join(" "),
    contype:"8", conaffinity:"1", rgba:"0 0 0 0", group:"3", density:"0",
    priority:"3", solref:".004 1", solimp:".99 .999 .001 .5 2"
  };
  const rotation = shape.rotation || [1, 0, 0, 0];
  if (shape.type === "box") {
    attributes.size = shape.dimensions.map(value => value / 2000).join(" ");
    attributes.quat = rotation.join(" ");
  } else {
    attributes.size = shape.dimensions.map(value => value / 2000).join(" ");
    const [w,x,y,z] = rotation, s = Math.SQRT1_2;
    attributes.quat = (shape.axis === 0 ? [s*(w-y),s*(x-z),s*(w+y),s*(z+x)] :
      shape.axis === 1 ? [s*(w+x),s*(x-w),s*(y-z),s*(z+y)] : rotation).join(" ");
  }
  return attributes;
}

export function insertImportedSolids(engine, imported, model) {
  const shapes = missingSolidShapes(engine, model);
  if (!shapes.length) return false;
  const byBody = new Map();
  const xml = new TextDecoder().decode(imported.files[imported.entry]);
  let count = 0;
  const escape = value => String(value).replaceAll("&", "&amp;").replaceAll('"', "&quot;").replaceAll("<", "&lt;");
  const used = new Set(Array.from(xml.matchAll(/\bname="([^"]+)"/g), match => match[1]));
  let suffix = 1;
  for (const shape of shapes) {
    const key = escape(shape.body);
    if (!byBody.has(key)) byBody.set(key, []);
    let name;
    do { name = "frc_solid_" + suffix++; } while (used.has(name));
    const attrs = solidShapeAttributes(shape, name);
    byBody.get(key).push("<geom " + Object.entries(attrs).map(([key, value]) => key + '="' + escape(value) + '"').join(" ") + "/>");
  }
  const updated = xml.replace(/<body\b[^>]*\bname="([^"]+)"[^>]*>/g, (tag, key) => {
    const tags = byBody.get(key);
    if (!tags?.length) return tag;
    count += tags.length;
    return /\/\s*>$/.test(tag) ? tag.replace(/\/\s*>$/, ">") + tags.join("") + "</body>" : tag + tags.join("");
  });
  if (!count) return false;
  imported.files[imported.entry] = new TextEncoder().encode(updated);
  imported.notice += " Added " + count + " solid contact shapes for the floor and game piece.";
  return true;
}
