import {compile, loadEngine} from "./model.js";
import {finishUrdf, importProject} from "./cad.js";

self.onmessage = async ({data}) => {
  let model;
  const progress = stage => self.postMessage({stage});
  try {
    progress("Starting the import engine…");
    const engine = await loadEngine();
    const {files, entry, units, urdf} = data;
    let imported;
    progress(urdf ? "Compiling URDF joints and meshes…" : "Reading model and converting geometry…");
    if (urdf) {
      model = compile(engine, files, "source.urdf");
      imported = finishUrdf(engine, files, entry, model);
    } else {
      imported = await importProject(engine, files, units, undefined, entry);
      progress("Compiling the model in MuJoCo…");
      model = compile(engine, imported.files, imported.entry);
    }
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
