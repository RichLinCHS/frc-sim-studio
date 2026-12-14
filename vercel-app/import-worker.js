import {loadEngine} from "./model.js";
import {compileImport} from "./import-pipeline.js";

self.onmessage = async ({data}) => {
  let model;
  const progress = stage => self.postMessage({stage});
  try {
    progress("Starting the import engine…");
    const engine = await loadEngine();
    const result = await compileImport(engine, data, progress);
    model = result.model;
    const {imported} = result;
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
