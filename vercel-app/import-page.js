import {strFromU8} from "fflate";
import {unpack, MAX_IMPORT_BYTES} from "./model.js";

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

function inspectModel(files, entry, loose) {
  const result = {files: {...files}, resolved: new Set(), missing: new Map(), error: ""};
  if (!entry) return result;
  const all = result.files;
  const mainDir = entry.slice(0, entry.lastIndexOf("/") + 1);
  const seen = new Set();
  const isUrdf = /\.urdf$/i.test(entry);

  function findReference(expected, reference, supportingFile) {
    const candidates = [...new Set(expected.filter(Boolean))];
    const exact = candidates.find(path => Object.hasOwn(all, path));
    if (exact) {
      result.resolved.add(exact);
      return exact;
    }
    const name = basename(reference.replaceAll("\\", "/"));
    const options = [...(isUrdf ? Object.keys(files) : loose)].filter(path => basename(path) === name);
    if (options.length === 1 && (candidates.length || isUrdf)) {
      const path = options[0];
      if (!isUrdf) for (const expectedPath of candidates) all[expectedPath] = files[path];
      result.resolved.add(path);
      return isUrdf ? path : candidates[0];
    }
    const expectedPath = candidates[0] || name || reference;
    result.missing.set(expectedPath, {
      path: expectedPath,
      kind: supportingFile,
      ambiguous: options.length > 1,
    });
    return null;
  }

  function visit(path, inherited) {
    if (!path || seen.has(path)) return;
    seen.add(path);
    const xml = new DOMParser().parseFromString(strFromU8(all[path]), "application/xml");
    if (xml.querySelector("parsererror")) {
      result.error = "Could not read " + path + ". Add a valid model XML file.";
      return;
    }
    if (path === entry && xml.documentElement.tagName !== (isUrdf ? "robot" : "mujoco")) {
      result.error = "Choose a URDF robot or a MuJoCo scene XML as the main model.";
      return;
    }
    const directory = path.slice(0, path.lastIndexOf("/") + 1);
    if (isUrdf) {
      for (const node of xml.querySelectorAll("mesh[filename], texture[filename]")) {
        const reference = node.getAttribute("filename");
        const expected = /^(?:[a-z]+:|[/\\])/i.test(reference) ? null : resolvePath(directory, reference);
        findReference([expected], reference, node.tagName === "mesh" ? "Mesh" : "Texture");
      }
      return;
    }
    const compiler = xml.querySelector("compiler");
    const dirs = compiler ? {
      mesh: compiler.getAttribute("meshdir") ?? compiler.getAttribute("assetdir") ?? inherited.mesh,
      texture: compiler.getAttribute("texturedir") ?? compiler.getAttribute("assetdir") ?? inherited.texture,
    } : inherited;
    for (const node of xml.querySelectorAll("include, mesh, texture, hfield, skin")) {
      const attributes = node.tagName === "texture" ? ["file", "fileup", "filedown", "fileleft", "fileright", "filefront", "fileback"] : ["file"];
      for (const attribute of attributes) {
        const reference = node.getAttribute(attribute);
        if (!reference) continue;
        const absolute = /^(?:[a-z]+:|[/\\])/i.test(reference);
        if (node.tagName === "include") {
          const included = findReference(absolute ? [] : [resolvePath(directory, reference), resolvePath(mainDir, reference)],
                                          reference, "Included XML");
          visit(included, dirs);
        } else {
          const kind = node.tagName === "texture" ? "texture" : "mesh";
          const paths = absolute ? [] : [resolvePath(mainDir, dirs[kind], reference), resolvePath(directory, dirs[kind], reference)];
          findReference(paths, reference, {mesh: "Mesh", texture: "Texture", hfield: "Height field", skin: "Skin"}[node.tagName]);
        }
      }
    }
  }
  visit(entry, {mesh: "", texture: ""});
  return result;
}

function importEstimate(files, chosen) {
  const signature = JSON.stringify([chosen, Object.entries(files).sort().map(([name, file]) => [name, file.byteLength])]);
  let hash = 2166136261;
  for (let i = 0; i < signature.length; i++) hash = Math.imul(hash ^ signature.charCodeAt(i), 16777619);
  const key = "frc-import-time-v2:" + (hash >>> 0).toString(16);
  let measured;
  try { measured = Number(localStorage.getItem(key)); } catch {}
  const mib = [...new Set(Object.values(files))].reduce((sum, file) => sum + file.byteLength, 0) / 1048576;
  const urdf = /\.urdf$/i.test(chosen || "");
  const seconds = measured > 0 ? measured : 4 + mib * (urdf ? 3.7 : 1.8);
  return {
    seconds,
    measured: measured > 0,
    record(duration) {
      try { localStorage.setItem(key, String(measured > 0 ? measured * .4 + duration * .6 : duration)); } catch {}
    },
  };
}

function readableTime(seconds) {
  const whole = Math.max(0, Math.ceil(seconds));
  return whole < 60 ? whole + " s" : Math.floor(whole / 60) + " min " + whole % 60 + " s";
}
export function mountImportPage({open, pause, ready}) {
  const get = id => document.getElementById(id);
  const fileInput = get("open");
  const entry = get("import-entry");
  const status = get("import-status");
  const batches = new Map();
  let busy = false;
  let inspection = null;
  let currentImport = null;

  function announce(text, error = false) {
    status.textContent = text;
    status.classList.toggle("error", error);
  }

  function setBusy(value) {
    busy = value;
    fileInput.disabled = value;
    get("auto-intake-motors").disabled = value;
    get("import-free-chassis").disabled = value;
    get("import-swerve-proxy").disabled = value;
    get("import-lightweight").disabled = value;
    get("import-pivot-ratio").disabled = value || !get("auto-intake-motors").checked;
    get("back-to-studio").disabled = value;
    get("clear-import").disabled = value || !batches.size;
    get("import-run").disabled = value || entry.disabled || !!inspection?.error || !!inspection?.missing.size;
  }

  function displayGuidance() {
    const chosen = entry.value || null;
    const isGeometry = !chosen && !entry.disabled;
    const useUnits = isGeometry && [...batches.values()].some(batch => batch.paths.some(path => /\.(?:obj|stl)$/i.test(path)));
    get("import-units-label").hidden = !useUnits;
    get("import-guidance").textContent = isGeometry
      ? "Geometry opens as fixed parts. Select parts in the simulator to give them motion."
      : chosen ? "The simulator uses the joints defined in the main model." : "";
    get("import-requirements").hidden = !!batches.size && !entry.disabled;
    const files = Object.assign(Object.create(null), ...[...batches.values()].map(batch => batch.files));
    const loose = new Set([...batches.values()].filter(batch => batch.loose).flatMap(batch => batch.paths));
    inspection = inspectModel(files, chosen, loose);
    const checklist = get("dependency-list");
    checklist.replaceChildren();
    checklist.hidden = !chosen;
    get("dependency-heading").hidden = !chosen;
    const count = inspection.missing.size;
    const summary = get("dependency-summary");
    summary.classList.toggle("missing", !!count || !!inspection.error);
    summary.textContent = inspection.error || (count
      ? `Add ${count} missing ${count === 1 ? "file" : "files"}`
      : chosen ? (inspection.resolved.size
        ? `Ready · all ${inspection.resolved.size} referenced files found`
        : "Ready · this model needs no extra files")
        : isGeometry ? "Ready · geometry only" : "");
    for (const item of inspection.missing.values()) {
      const row = document.createElement("li");
      const filename = document.createElement("strong");
      filename.textContent = item.path;
      const kind = document.createElement("small");
      kind.textContent = item.ambiguous ? "Multiple files with this name. Add the ZIP with its original folders." : item.kind;
      row.append(filename, kind);
      checklist.append(row);
    }
    setBusy(busy);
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
        if (file.size > MAX_IMPORT_BYTES) throw Error("Choose a file under 100 MiB.");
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
  const interruptedKey = "frc-import-in-progress";
  const rememberImport = active => {
    try {
      if (active) sessionStorage.setItem(interruptedKey, "1");
      else sessionStorage.removeItem(interruptedKey);
    } catch {}
  };
  try {
    if (sessionStorage.getItem(interruptedKey)) {
      get("import-lightweight").checked = true;
      announce("The previous import was interrupted. Lightweight display is enabled for this retry.");
      rememberImport(false);
    }
  } catch {}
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
  get("cancel-import").onclick = () => currentImport?.abort();
  get("auto-intake-motors").onchange = () => setBusy(busy);
  get("import-run").onclick = async () => {
    if (busy || get("import-run").disabled) return;
    if (!ready()) { announce("The simulator is still loading. Try again in a moment."); return; }
    const chosen = entry.value || null;
    const ratio = get("import-pivot-ratio");
    if (!ratio.disabled && !ratio.reportValidity()) return;
    const title = basename(chosen || batches.keys().next().value).replace(/\.[^.]+$/, "");
    setBusy(true);
    rememberImport(true);
    currentImport = new AbortController();
    get("cancel-import").hidden = false;
    announce("Opening model… Large assemblies may take a while.");
    const estimate = importEstimate(inspection.files, chosen);
    const started = performance.now();
    const timerDisplay = get("import-time");
    timerDisplay.hidden = false;
    const updateTime = () => {
      const elapsed = (performance.now() - started) / 1000;
      const allowance = Math.max(1, Math.min(20, estimate.seconds * .08));
      const countdown = estimate.seconds - elapsed;
      const remaining = countdown > 0 ? countdown : allowance - ((-countdown) % allowance);
      const label = countdown <= 0 ? "Revised rough ETA" : estimate.measured ? "ETA" : "Rough ETA";
      timerDisplay.textContent = "Elapsed " + readableTime(elapsed) + " · " + label + " " + readableTime(remaining);
    };
    updateTime();
    const timer = setInterval(updateTime, 500);
    try {
      const startImport = () => open(inspection.files, chosen, get("mesh-units").value, title, announce, currentImport.signal);
      if (navigator.locks) {
        await navigator.locks.request("frc-sim-studio-import", {ifAvailable:true}, lock => {
          if (!lock) throw Error("Another FRC Sim Studio tab is importing. Wait for it to finish, or cancel it in that tab and retry here.");
          return startImport();
        });
      } else {
        await startImport();
      }
      estimate.record((performance.now() - started) / 1000);
      location.hash = "";
      announce("");
    } catch (error) {
      if (error.name === "AbortError") announce("Import cancelled. Your files are still here.");
      else announce(error.message || String(error), true);
    } finally {
      clearInterval(timer);
      rememberImport(false);
      timerDisplay.hidden = true;
      currentImport = null;
      get("cancel-import").hidden = true;
      setBusy(false);
    }
  };
}
