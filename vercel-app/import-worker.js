import {compile, loadEngine} from "./model.js";
import {importProject} from "./cad.js";
import {mergeObjSections} from "./obj-sections.js";
import {compileUrdf} from "./urdf-shell.js";

self.onmessage = async ({data}) => {
  let model;
  const progress = stage => self.postMessage({stage});
  try {
    progress("Starting the import engine…");
    const engine = await loadEngine();
    const {files, entry, units, urdf} = data;
    let imported;
    progress(urdf ? "Compiling URDF joints and meshes…" : "Reading model and converting geometry…");
    let merged = 0;
    if (urdf) {
      progress("Joining OBJ mesh sections…");
      merged = mergeObjSections(files);
      ({model, imported} = compileUrdf(engine, files, entry, progress));
    } else {
      imported = await importProject(engine, files, units, undefined, entry);
      merged = mergeObjSections(imported.files);
      progress("Compiling the model in MuJoCo…");
      model = compile(engine, imported.files, imported.entry);
    }
    if (merged) imported.notice += " Preserved all OBJ sections in " + merged + " mesh files.";
    progress("Preparing the compiled model…");
    engine.mj_saveModel(model, "/import.mjb", null);
    const binary = engine.FS.readFile("/import.mjb");
    const transfers = new Set([binary.buffer]);
    for (const bytes of Object.values(imported.files)) transfers.add(bytes.buffer);
    self.postMessage({imported, binary}, [...transfers]);
  } catch (error) {
    self.postMessage({error: error?.message || String(error)});
  } finally {
    model?.delete();
  }
};
