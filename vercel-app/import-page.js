import {strFromU8} from "fflate";
import {unpack} from "./model.js";

const geometry = /\.(?:step|stp|igs|iges|stl|obj|glb)$/i;
const modelFile = /\.(?:xml|urdf)$/i;
const archiveFile = /\.(?:zip|mjz)$/i;
const supported = /\.(?:zip|mjz|xml|urdf|step|stp|igs|iges|stl|obj|glb|msh|png|jpg|jpeg|hfield|bin|mtl)$/i;
const basename = value => value.split("/").at(-1);

function resolvePath(...values) {
  const result = [];
  for (const value of values.join("/").replaceAll("\\","/").split("/")) {
    if (!value || value === ".") continue;
    if (value === "..") {
      if (!result.length) return null;
      result.pop();
    } else result.push(value);
  }
  return result.join("/");
}

function addLooseAliases(files, entry, loose) {
  if (!entry || !/\.xml$/i.test(entry) || !loose.size) return files;
  const all = {...files};
  const mainDir = entry.slice(0, entry.lastIndexOf("/") + 1);
  const seen = new Set();
  const readXml = path => new DOMParser().parseFromString(strFromU8(all[path]), "application/xml");
  const aliasesFor = (expected, reference) => {
    if (!expected || Object.hasOwn(all, expected)) return;
    const options = [...loose].filter(name => basename(name) === basename(reference.replaceAll("\\","/")));
    if (options.length === 1) all[expected] = files[options[0]];
  };
  const visit = (path, inherited) => {
    if (seen.has(path) || !all[path]) return;
    seen.add(path);
    const xml = readXml(path);
    const directory = path.slice(0, path.lastIndexOf("/") + 1);
    const compiler = xml.querySelector("compiler");
    const dirs = compiler ? {
      mesh: compiler.getAttribute("meshdir") ?? compiler.getAttribute("assetdir") ?? inherited.mesh,
      texture: compiler.getAttribute("texturedir") ?? compiler.getAttribute("assetdir") ?? inherited.texture,
    } : inherited;
    for (const node of xml.querySelectorAll("[file]")) {
      const reference = node.getAttribute("file");
      if (!reference || reference.includes(":") || reference.startsWith("/")) continue;
      if (node.tagName === "include") {
        for (const expected of new Set([resolvePath(directory, reference), resolvePath(mainDir, reference)])) {
          aliasesFor(expected, reference);
          if (expected) visit(expected, dirs);
        }
      } else if (["mesh", "texture", "hfield", "skin"].includes(node.tagName)) {
        const kind = node.tagName === "texture" ? "texture" : "mesh";
        for (const base of new Set([mainDir, directory])) aliasesFor(resolvePath(base, dirs[kind], reference), reference);
      }
    }
  };
  visit(entry, {mesh:"", texture:""});
  return all;
}

export function mountImportPage({open, pause, ready}) {
  const get = id => document.getElementById(id);
  const fileInput = get("open");
  const entry = get("import-entry");
  const status = get("import-status");
  const batches = new Map();
  let busy = false;

  function announce(text, error = false) {
    status.textContent = text;
    status.classList.toggle("error", error);
  }

  function setBusy(value) {
    busy = value;
    fileInput.disabled = value;
    get("back-to-studio").disabled = value;
    get("clear-import").disabled = value || !batches.size;
    get("import-run").disabled = value || ![...batches.values()].some(batch => batch.paths.some(path => modelFile.test(path) || geometry.test(path)));
  }

  function displayGuidance() {
    const isGeometry = entry.value === "" && !entry.disabled && [...entry.options].some(option => option.value === "");
    const useUnits = isGeometry && [...batches.values()].some(batch => batch.paths.some(path => /\.(?:obj|stl)$/i.test(path)));
    get("import-units-label").hidden = !useUnits;
    get("import-guidance").textContent = !batches.size
      ? "Add a MuJoCo project, an Onshape URDF with its meshes, or one or more CAD files."
      : isGeometry
        ? "Geometry opens as fixed parts. Select parts in the simulator to give them motion."
        : entry.value
          ? "The simulator will load the joints in the main model. Add any meshes it references."
          : "Add a main model or a supported CAD file.";
  }

  function render() {
    const old = entry.value;
    const rows = [];
    const models = new Set();
    let hasGeometry = false, total = 0;
    for (const [name, batch] of batches) {
      total += batch.paths.length;
      for (const path of batch.paths) {
        if (modelFile.test(path)) models.add(path);
        else if (geometry.test(path)) hasGeometry = true;
      }
      const row = document.createElement("li");
      const label = document.createElement("div");
      const displayName = document.createElement("strong");
      displayName.textContent = name;
      const details = document.createElement("small");
      details.textContent = archiveFile.test(name) ? batch.paths.length + " files in archive"
        : modelFile.test(name) ? "Model file" : geometry.test(name) ? "Geometry or mesh" : "Supporting asset";
      label.append(displayName, details);
      const remove = document.createElement("button");
      remove.type = "button";
      remove.textContent = "Remove";
      remove.setAttribute("aria-label", "Remove " + name);
      remove.onclick = () => { if (!busy) { batches.delete(name); announce(""); render(); } };
      row.append(label, remove);
      rows.push(row);
    }
    get("import-files").replaceChildren(...rows);
    const options = [...models].sort().map(path => new Option(path, path));
    if (hasGeometry && !models.size) options.push(new Option("All geometry files", ""));
    entry.replaceChildren(...(options.length ? options : [new Option("Add a model to begin", "")]));
    entry.disabled = !options.length;
    if (old && models.has(old)) entry.value = old;
    else if ([...models].some(path => basename(path) === "scene.xml")) entry.value = [...models].find(path => basename(path) === "scene.xml");
    get("file-summary").textContent = total ? total + (total === 1 ? " file ready" : " files ready") : "No files added yet.";
    setBusy(false);
    displayGuidance();
  }

  async function addFiles(selection) {
    if (busy || !selection.length) return;
    setBusy(true);
    announce("Reading files…");
    const issues = [];
    for (const file of selection) {
      if (!supported.test(file.name)) { issues.push(file.name + " is not a supported file."); continue; }
      if (batches.has(file.name)) { issues.push(file.name + " is already on the list."); continue; }
      try {
        if (file.size > 80_000_000) throw Error("Choose a file under 80 MB.");
        const files = unpack(new Uint8Array(await file.arrayBuffer()), file.name);
        const paths = Object.keys(files);
        if (!paths.length) throw Error("No supported model or mesh files were found.");
        const occupied = new Set([...batches.values()].flatMap(batch => batch.paths));
        const duplicate = paths.find(path => occupied.has(path));
        if (duplicate) throw Error(duplicate + " is already included. Remove the earlier file or archive to replace it.");
        batches.set(file.name, {files, paths, loose: !archiveFile.test(file.name)});
      } catch (error) {
        issues.push(file.name + " — " + error.message);
      }
    }
    render();
    announce(issues.join(" "), issues.length > 0);
  }

  function showPage() {
    const importing = location.hash === "#import";
    get("import-page").hidden = !importing;
    get("studio-page").hidden = importing;
    get("save").hidden = importing;
    get("starter").hidden = importing;
    get("open-project").hidden = importing;
    if (importing) {
      pause();
      render();
      get("back-to-studio").focus();
    }
  }

  get("open-project").onclick = () => { location.hash = "import"; };
  get("back-to-studio").onclick = () => { location.hash = ""; };
  window.addEventListener("hashchange", showPage);
  showPage();
  fileInput.onchange = event => {
    const selection = [...event.target.files];
    event.target.value = "";
    addFiles(selection);
  };
  const drop = get("drop-files");
  drop.addEventListener("dragover", event => { event.preventDefault(); drop.classList.add("dragging"); });
  drop.addEventListener("dragleave", event => { if (!drop.contains(event.relatedTarget)) drop.classList.remove("dragging"); });
  drop.addEventListener("drop", event => {
    event.preventDefault();
    drop.classList.remove("dragging");
    addFiles([...event.dataTransfer.files]);
  });
  get("clear-import").onclick = () => { batches.clear(); announce(""); render(); };
  entry.onchange = displayGuidance;
  get("import-run").onclick = async () => {
    if (busy) return;
    if (!ready()) { announce("The simulator is still loading. Try again in a moment."); return; }
    const files = Object.assign(Object.create(null), ...[...batches.values()].map(batch => batch.files));
    const loose = new Set([...batches.values()].filter(batch => batch.loose).flatMap(batch => batch.paths));
    const chosen = entry.value || null;
    const title = basename(chosen || batches.keys().next().value).replace(/\.[^.]+$/, "");
    setBusy(true);
    announce("Opening model…");
    try {
      await open(addLooseAliases(files, chosen, loose), chosen, get("mesh-units").value, title);
      location.hash = "";
      announce("");
    } catch (error) {
      announce(error.message || String(error), true);
    } finally {
      setBusy(false);
    }
  };
}
