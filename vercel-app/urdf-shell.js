import {strFromU8, strToU8} from "fflate";
import {compile} from "./model.js";
import {finishUrdf} from "./cad.js";

const meshError = /mesh volume is too small/i;
const vertices = [[-1,-1,-1],[1,-1,-1],[1,1,-1],[-1,1,-1],[-1,-1,1],[1,-1,1],[1,1,1],[-1,1,1]];
const faces = [[0,2,1],[0,3,2],[4,5,6],[4,6,7],[0,1,5],[0,5,4],[1,2,6],[1,6,5],[2,3,7],[2,7,6],[3,0,4],[3,4,7]];

function proxy(path) {
  // Used only to let MuJoCo produce MJCF with the original URDF joints.
  if (/\.obj$/i.test(path)) return strToU8(vertices.map(v => "v " + v.map(x => x * .01).join(" ")).join("\n") + "\n" +
    faces.map(f => "f " + f.map(i => i+1).join(" ")).join("\n") + "\n");
  const bytes = new Uint8Array(84 + 50 * faces.length);
  const view = new DataView(bytes.buffer);
  view.setUint32(80, faces.length, true);
  faces.forEach((face, i) => face.forEach((point, j) => vertices[point].forEach((value, axis) =>
    view.setFloat32(84 + i * 50 + 12 + j * 12 + axis * 4, value * .01, true))));
  return bytes;
}

function meshPaths(urdf, files) {
  const paths = new Set();
  for (const match of urdf.matchAll(/<mesh\b[^>]*\bfilename="([^"]+)"/g)) {
    const path = match[1].replace(/&(?:amp|lt|gt|quot|apos);/g, entity =>
      ({"&amp;":"&", "&lt;":"<", "&gt;":">", "&quot;":'"', "&apos;":"'"}[entity]));
    if (Object.hasOwn(files, path) && /\.(?:obj|stl)$/i.test(path)) paths.add(path);
  }
  return paths;
}

function shellAssets(xml) {
  let count = 0;
  const patched = xml.replace(/<mesh\b[^>]*\bfile="[^"]+\.(?:obj|stl)"[^>]*>/gi, asset => {
    count++;
    return asset.replace(/\s+inertia="[^"]*"/, "").replace(/\s*\/?>$/, ' inertia="shell"$&');
  });
  if (!count) throw Error("Could not locate the mesh assets for shell inertia.");
  return {patched, count};
}

const massError = /mass and inertia of moving bodies must be larger than mjMINVAL[\s\S]*?Element name ['"]([^'"]+)['"]/i;

function repairLink(xml, name) {
  let changed = false;
  const patched = xml.replace(/<link\b([^>]*?)\s*(\/>|>[\s\S]*?<\/link>)/g, (link, attributes, tail) => {
    if (/\bname=(["'])(.*?)\1/.exec(attributes)?.[2] !== name) return link;
    const authored = /<inertial\b[^>]*(?:\/>|>[\s\S]*?<\/inertial>)/.exec(tail)?.[0];
    const givenMass = Number(/<mass\b[^>]*\bvalue=(["'])(.*?)\1/.exec(authored || "")?.[2]);
    const mass = Number.isFinite(givenMass) && givenMass > 1e-12 ? givenMass : .001;
    const inertia = Math.max(1e-9, .4 * mass * .01 ** 2);
    const origin = /<origin\b[^>]*\/>/.exec(authored || "")?.[0] || "";
    const inertial = `<inertial>${origin}<mass value="${mass}"/><inertia ixx="${inertia}" iyy="${inertia}" izz="${inertia}" ixy="0" ixz="0" iyz="0"/></inertial>`;
    changed = true;
    if (authored) return link.replace(authored, inertial);
    if (tail === "/>") return `<link${attributes}>${inertial}</link>`;
    return `<link${attributes}>${inertial}${tail.slice(1)}`;
  });
  return changed ? patched : null;
}
function emptyCylindricalLinks(xml) {
  const links = [];
  for (const match of xml.matchAll(/<link\b([^>]*?)\s*(\/>|>[\s\S]*?<\/link>)/g)) {
    const name = /\bname=(["'])(cylindrical_\d+)\1/i.exec(match[1])?.[2];
    if (name && !/<(?:inertial|visual|collision)\b/.test(match[2])) links.push(name);
  }
  return links;
}
export function compileUrdf(engine, files, entry, progress) {
  const working = {...files};
  let proxies = null;
  const estimatedLinks = new Set();
  let model;
  for (;;) {
    try {
      model = compile(engine, working, "source.urdf");
      break;
    } catch (error) {
      const message = error?.message || String(error);
      const link = massError.exec(message)?.[1];
      if (link && estimatedLinks.size < 64 && !estimatedLinks.has(link)) {
        const original = strFromU8(working["source.urdf"]);
        let repairedUrdf = repairLink(original, link);
        if (repairedUrdf) {
          estimatedLinks.add(link);
          if (/^cylindrical_\d+$/i.test(link)) {
            for (const similar of emptyCylindricalLinks(repairedUrdf)) {
              if (estimatedLinks.size >= 64 || estimatedLinks.has(similar)) continue;
              const next = repairLink(repairedUrdf, similar);
              if (next) {repairedUrdf = next; estimatedLinks.add(similar);}
            }
          }
          working["source.urdf"] = strToU8(repairedUrdf);
          progress("Estimating missing moving-link inertia (" + estimatedLinks.size + ")…");
          continue;
        }
      }
      if (proxies || !meshError.test(message)) throw error;
      proxies = meshPaths(strFromU8(working["source.urdf"]), files);
      if (!proxies.size) throw error;
      progress("Preparing shell inertia in one batch for " + proxies.size + " mesh files…");
      for (const path of proxies) working[path] = proxy(path);
    }
  }
  try {
    const imported = finishUrdf(engine, working, entry, model);
    if (estimatedLinks.size) {
      imported.notice += ` Estimated inertia for ${[...estimatedLinks].join(", ")}. Verify these before using torque results.`;
    }
    if (!proxies) return {imported, model};
    for (const path of proxies) imported.files[path] = files[path];
    const {patched, count} = shellAssets(strFromU8(imported.files[imported.entry]));
    imported.files[imported.entry] = strToU8(patched);
    progress("Compiling the original meshes with shell inertia…");
    const restored = compile(engine, imported.files, imported.entry);
    imported.notice += ` Applied shell inertia to ${count} mesh assets in one batch. Verify mass properties inferred from meshes before using torque results.`;
    model.delete();
    return {imported, model: restored};
  } catch (error) {
    model.delete();
    throw error;
  }
}
