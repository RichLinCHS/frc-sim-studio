import {strFromU8, strToU8} from "fflate";

export function mergeObjSections(files) {
  let count = 0;
  for (const [path, bytes] of Object.entries(files)) {
    if (!/\.obj$/i.test(path)) continue;
    const original = strFromU8(bytes);
    // MuJoCo imports only the first shape of an OBJ. Keep the common vertex
    // and face lists intact while removing the directives that split shapes.
    const combined = original.replace(/^[ \t]*(?:o|g)[ \t][^\r\n]*(?:\r?\n|$)/gm, "");
    if (combined === original) continue;
    files[path] = strToU8(combined);
    count++;
  }
  return count;
}
