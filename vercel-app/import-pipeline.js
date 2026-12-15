import {compile} from "./model.js";
import {importProject} from "./cad.js";
import {mergeObjSections} from "./obj-sections.js";
import {insertImportedSolids} from "./solid-shapes.js";
import {compileFloorModel, stageImportFloor} from "./import-floor.js";
import {compileUrdf} from "./urdf-shell.js";

export async function compileImport(engine, {files, entry, units, urdf, drives, addSolids, deferSolids}, progress) {
  let model;
  try {
    let imported;
    let merged;
    if (urdf) {
      progress("Joining OBJ mesh sections…");
      merged = mergeObjSections(files);
      ({model, imported} = compileUrdf(engine, files, entry, progress, drives));
    } else {
      progress("Reading model and converting geometry…");
      imported = await importProject(engine, files, units, undefined, entry);
      merged = mergeObjSections(imported.files);
      progress("Compiling the model in MuJoCo…");
      model = compile(engine, imported.files, imported.entry);
    }
    const floorAdded = !urdf && addSolids && stageImportFloor(imported, model);
    const solidsAdded = !deferSolids && (urdf || addSolids) && insertImportedSolids(engine, imported, model);
    if (floorAdded || solidsAdded) {
      progress("Building solid contacts for the assembly…");
      model.delete();
      model = null;
      model = floorAdded ? compileFloorModel(engine, imported) : compile(engine, imported.files, imported.entry);
    }
    if (merged) imported.notice += " Preserved all OBJ sections in " + merged + " mesh files.";
    return {imported, model};
  } catch (error) {
    model?.delete();
    throw error;
  }
}
