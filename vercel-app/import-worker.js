import {loadEngine} from "./model.js";
import {compileImport} from "./import-pipeline.js";

self.onmessage = async ({data}) => {
  let model;
  const progress = stage => self.postMessage({stage});
  try {
    progress("Starting the import engine…");
    const engine = await loadEngine();
    const source = {...data.files};
    const result = await compileImport(engine, data, progress);
    model = result.model;
    const {imported} = result;
    progress("Preparing the compiled model…");
    engine.mj_saveModel(model, "/import.mjb", null);
    const binary = engine.FS.readFile("/import.mjb");
    const files = Object.fromEntries(Object.entries(imported.files)
      .filter(([path, bytes]) => bytes !== source[path]));
    const removed = Object.keys(source).filter(path => !Object.hasOwn(imported.files, path));
    const transfers = new Set([binary.buffer]);
    for (const bytes of Object.values(files)) transfers.add(bytes.buffer);
    self.postMessage({imported: {...imported, files}, removed, binary}, [...transfers]);
  } catch (error) {
    self.postMessage({error: error?.message || String(error)});
  } finally {
    model?.delete();
  }
};
