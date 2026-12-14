import {strFromU8, strToU8} from "fflate";
import {compile} from "./model.js";
import {finishUrdf} from "./cad.js";

const simpleName = value => value.toLowerCase().replace(/[^a-z0-9]/g, "");
const stem = path => path.split("/").at(-1).replace(/\.[^.]+$/, "");
const meshError = /mesh volume is too small:\s*([^\r\n]+?)(?:\.\s*Try|\r?\n|$)/i;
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

function shellAssets(xml, repaired) {
  const changed = new Set();
  const patched = xml.replace(/<mesh\b[^>]*>/g, asset => {
    const file = /\bfile="([^"]+)"/.exec(asset)?.[1];
    const name = /\bname="([^"]+)"/.exec(asset)?.[1];
    const key = repaired.find(item => item.path === file || simpleName(stem(item.path)) === simpleName(stem(file || name || "")));
    if (!key) return asset;
    changed.add(key.path);
    return asset.replace(/\s+inertia="[^"]*"/, "").replace(/\s*\/?>$/, ' inertia="shell"$&');
  });
  if (changed.size !== repaired.length) throw Error("Could not map every thin mesh to a MuJoCo asset.");
  return patched;
}

export function compileUrdf(engine, files, entry, progress) {
  const working = {...files};
  const repaired = [];
  let model;
  for (;;) {
    try {
      model = compile(engine, working, "source.urdf");
      break;
    } catch (error) {
      const name = meshError.exec(error?.message || String(error))?.[1]?.trim();
      if (!name || repaired.length >= 64) throw error;
      const matches = Object.keys(files).filter(path => /\.(?:obj|stl)$/i.test(path)
        && simpleName(stem(path)) === simpleName(name));
      if (matches.length !== 1 || repaired.some(item => item.path === matches[0])) throw error;
      const path = matches[0];
      repaired.push({name, path});
      working[path] = proxy(path);
      progress("Applying shell inertia to thin meshes (" + repaired.length + ")…");
    }
  }
  try {
    const imported = finishUrdf(engine, working, entry, model);
    if (!repaired.length) return {imported, model};
    for (const {path} of repaired) imported.files[path] = files[path];
    imported.files[imported.entry] = strToU8(shellAssets(strFromU8(imported.files[imported.entry]), repaired));
    progress("Compiling with the original thin meshes…");
    const restored = compile(engine, imported.files, imported.entry);
    imported.notice += ` Used shell inertia for ${repaired.length} thin ${repaired.length === 1 ? "mesh" : "meshes"}.`;
    model.delete();
    return {imported, model: restored};
  } catch (error) {
    model.delete();
    throw error;
  }
}
