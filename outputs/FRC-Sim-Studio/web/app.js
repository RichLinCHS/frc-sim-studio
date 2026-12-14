const get = id => document.getElementById(id);
let state;
let signature = "";
let transmissionSignature = "";
let editingStage = null;
let selectedShaft = "";
let shaftKeySignature = "";
const shaftMarkers = new Map();
let previousFrame = "";
const inputs = new Map();

function message(text, error = false) {
  get("message").textContent = text;
  get("message").classList.toggle("error", error);
}

async function request(url, options) {
  const response = await fetch(url, options);
  if (!response.ok) {
    const error = await response.json().catch(() => ({}));
    throw new Error(error.error || "The local simulator did not respond.");
  }
  return response;
}

const post = async (action, values = {}) => {
  const response = await request("/api/action", {
    method: "POST",
    headers: {"Content-Type": "application/json", "X-FRC-Studio": "1"},
    body: JSON.stringify({action, ...values})
  });
  update(await response.json());
};

function controlTitle(name) {
  const names = {Rollers_Kraken_3_V: "Intake rollers", Pivot_Kraken_1_V: "Pivot Kraken 1",
    Pivot_Kraken_4_V: "Pivot Kraken 4", Foam_push_N: "Foam push"};
  return names[name] || name.replaceAll("_", " ");
}

function buildControls(controls) {
  const container = get("controls");
  container.replaceChildren();
  inputs.clear();
  if (!controls.length) {
    const empty = document.createElement("p");
    empty.className = "empty";
    empty.textContent = "This model has no drives. Add a joint or motor to start.";
    container.append(empty);
  }
  for (const control of controls) {
    const card = document.createElement("div");
    card.className = "control";
    const heading = document.createElement("div");
    heading.className = "control-top";
    const label = document.createElement("label");
    label.textContent = controlTitle(control.name);
    label.htmlFor = "control-" + control.id;
    const value = document.createElement("output");
    const slider = document.createElement("input");
    slider.type = "range";
    slider.id = label.htmlFor;
    slider.min = control.min;
    slider.max = control.max;
    slider.step = "0.1";
    slider.value = control.value;
    const readings = document.createElement("div");
    readings.className = "readings";
    let timer;
    slider.addEventListener("input", () => {
      value.textContent = Number(slider.value).toFixed(1) + (control.name === "Foam_push_N" ? " N" : " V");
      clearTimeout(timer);
      timer = setTimeout(() => post("control", {id: control.id, value: Number(slider.value)})
        .catch(error => message(error.message, true)), 45);
    });
    heading.append(label, value);
    card.append(heading, slider, readings);
    container.append(card);
    inputs.set(control.id, {slider, value, readings});
  }
}

function update(data) {
  state = data;
  get("project-title").textContent = data.title;
  get("clock").textContent = data.time.toFixed(2) + " s";
  get("run-state").textContent = data.running ? "Running" : "Paused";
  get("lamp").classList.toggle("active", data.running);
  get("run").textContent = data.running ? "Pause" : "Run";
  get("replay").hidden = !data.controls.some(control => control.name === "Rollers_Kraken_3_V");
  get("add-motor").disabled = data.hinges.length === 0;
  get("test-torque").disabled = data.controls.length === 0;
  get("add-transmission").disabled = data.hinges.length < 2;
  updateTransmissions(data.transmissions || []);
  updateShaftLabels();
  get("add-joint").disabled = data.editable.length === 0;
  for (const key of ["bodies", "joints", "contacts", "warnings"]) get(key).textContent = data[key];
  const next = JSON.stringify(data.controls.map(item => [item.name, item.min, item.max]));
  if (signature !== next) {
    buildControls(data.controls);
    signature = next;
  }
  for (const item of data.controls) {
    const {slider, value, readings} = inputs.get(item.id);
    const force = item.name === "Foam_push_N";
    if (document.activeElement !== slider) slider.value = item.value;
    value.textContent = Number(slider.value).toFixed(1) + (force ? " N" : " V");
    readings.textContent = item.amps === null
      ? (force ? "External force on the game piece" : "Control input")
      : item.torque.toFixed(3) + " N·m · " + Math.round(item.rpm) + " RPM · " + item.amps.toFixed(1) + " A est.";
  }
}

async function refresh() {
  try {
    const [frame, info] = await Promise.all([request("/api/frame"), request("/api/state")]);
    const next = URL.createObjectURL(await frame.blob());
    get("frame").src = next;
    if (previousFrame) URL.revokeObjectURL(previousFrame);
    previousFrame = next;
    get("frame-error").hidden = true;
    update(await info.json());
  } catch (error) {
    get("frame-error").textContent = error.message;
    get("frame-error").hidden = false;
    try { update(await (await request("/api/state")).json()); } catch {}
  } finally {
    setTimeout(refresh, state?.running ? 70 : 140);
  }
}

async function handle(action, values) {
  try {
    await post(action, values);
    message("");
  } catch (error) {
    message(error.message, true);
  }
}

get("run").addEventListener("click", () => handle(state?.running ? "pause" : "run"));
get("reset").addEventListener("click", () => handle("reset"));
get("replay").addEventListener("click", () => handle("replay"));
get("preset").addEventListener("change", event => handle("preset", {name: event.target.value}));
get("open-file").addEventListener("click", () => get("file").click());
get("file").addEventListener("change", async event => {
  const file = event.target.files[0];
  if (!file) return;
  message("Loading " + file.name + "...");
  try {
    const response = await request("/api/upload", {method: "POST", body: file,
      headers: {"X-FRC-Studio": "1", "X-Project-Filename": encodeURIComponent(file.name)}});
    update(await response.json());
    message("Project loaded.");
  } catch (error) {
    message(error.message, true);
  } finally {
    event.target.value = "";
  }
});

let drag;
const viewport = get("viewport");
viewport.addEventListener("pointerdown", event => {
  drag = [event.clientX, event.clientY];
  viewport.setPointerCapture(event.pointerId);
});
viewport.addEventListener("pointerup", () => { drag = undefined; });
viewport.addEventListener("pointercancel", () => { drag = undefined; });
viewport.addEventListener("pointermove", event => {
  if (!drag) return;
  const dx = (drag[0] - event.clientX) * .4;
  const dy = (event.clientY - drag[1]) * .35;
  if (Math.abs(dx) + Math.abs(dy) < 1) return;
  drag = [event.clientX, event.clientY];
  post("orbit", {dx, dy}).catch(error => message(error.message, true));
});
viewport.addEventListener("wheel", event => {
  event.preventDefault();
  post("orbit", {zoom: event.deltaY / 1200}).catch(error => message(error.message, true));
}, {passive: false});

const showDialog = (dialog, select, choices) => {
  if (!choices?.length) return;
  get(select).replaceChildren(...choices.map(choice => new Option(select === "shafts" ? shaftName(choice) : choice, choice)));
  get(dialog).querySelector(".error").textContent = "";
  get(dialog).showModal();
};
get("add-motor").addEventListener("click", () => showDialog("motor-dialog", "shafts", state?.hinges));
get("add-joint").addEventListener("click", () => showDialog("joint-dialog", "body-options", state?.editable));
document.querySelectorAll("[data-close]").forEach(button =>
  button.addEventListener("click", () => button.closest("dialog").close()));
get("motor-preset").addEventListener("change", event => {
  if (event.target.value !== "Kraken X60") return;
  const form = get("motor-form");
  const preset = {volts: 12, rpm: 6000, torque: 7.09, stall: 366, free: 2, limit: 40};
  for (const [key, value] of Object.entries(preset)) form.elements[key].value = value;
});

function bindForm(id, action, read) {
  get(id).addEventListener("submit", async event => {
    event.preventDefault();
    const form = event.currentTarget;
    try {
      await post(action, read(Object.fromEntries(new FormData(form))));
      form.closest("dialog").close();
      message(action === "motor" ? "Drive added. Set its voltage under Controls and click Run." : "Joint added.");
    } catch (error) {
      form.querySelector(".error").textContent = error.message;
    }
  });
}

bindForm("motor-form", "motor", values => {
  const followers = Object.create(null);
  for (const line of values.followers.split("\n").filter(line => line.trim())) {
    const pieces = line.split("=").map(part => part.trim());
    if (pieces.length !== 2 || !pieces[0] || pieces[0] in followers) {
      throw new Error("Enter each driven joint once as joint_name = ratio.");
    }
    followers[pieces[0]] = Number(pieces[1]);
  }
  return {...values, followers, ratings: ["volts", "rpm", "torque", "stall", "free", "limit"].map(key => Number(values[key]))};
});

bindForm("joint-form", "joint", values => {
  const vector = text => {
    const result = text.trim().split(/\s+/).map(Number);
    if (result.length !== 3 || !result.every(Number.isFinite)) throw new Error("Enter three values for the axis and anchor.");
    return result;
  };
  return {...values, axis: vector(values.axis), anchor: vector(values.anchor)};
});
const transmissionDialog = get("transmission-dialog");
const transmissionForm = get("transmission-form");

function updateTransmissions(stages) {
  const next = JSON.stringify(stages);
  if (transmissionSignature === next) return;
  transmissionSignature = next;
  const list = get("transmission-list");
  list.replaceChildren();
  if (!stages.length) {
    const empty = document.createElement("p");
    empty.className = "empty";
    empty.textContent = "No shaft couplings configured.";
    list.append(empty);
  }
  for (const stage of stages) {
    const row = document.createElement("div");
    row.className = "stage";
    const name = document.createElement("div");
    name.textContent = shortShaftName(stage.source) + " : " + shortShaftName(stage.target);
    const info = document.createElement("small");
    info.textContent = formatRatio(stage.ratio) + (stage.ratio < 0 ? " · Reverse" : " · Same direction");
    row.append(name, info);
    if (stage.editable && stage.name) {
      const edit = document.createElement("button");
      edit.type = "button";
      edit.textContent = "Edit ratio";
      edit.onclick = () => openTransmission(stage);
      row.append(edit);
    }
    list.append(row);
  }
}

function openTransmission(stage = null) {
  if (!state || state.hinges.length < 2) return;
  editingStage = stage?.name || null;
  transmissionForm.reset();
  const elements = transmissionForm.elements;
  for (const select of [elements.source, elements.target]) {
    select.replaceChildren(...state.hinges.map(hinge => new Option(shaftName(hinge), hinge)));
  }
  if (selectedShaft && state.hinges.includes(selectedShaft)) elements.source.value = selectedShaft;
  elements.target.value = state.hinges.find(hinge => hinge !== elements.source.value);
  if (stage) {
    elements.source.value = stage.source;
    elements.target.value = stage.target;
    elements.ratio.value = formatRatio(stage.ratio);
    elements.reverse.checked = stage.ratio < 0;
    const kind = stage.name.match(/^studio_(gear|belt|chain)_/)?.[1] ||
      stage.name.match(/(?:^|_)(gear|belt|chain)(?:_|$)/)?.[1];
    if (kind) elements.kind.value = kind;
  }
  get("transmission-options").open = false;
  transmissionForm.querySelector("h2").textContent = stage ? "Edit transmission" : "Add transmission";
  transmissionForm.querySelector(".error").textContent = "";
  updateRatio();
  transmissionDialog.showModal();
}

function shortShaftName(name) {
  return shaftName(name).split(" · ", 1)[0];
}

function parseRatio(text) {
  const parts = text.trim().split(":").map(value => value.trim());
  const positiveDecimal = /^(?:\d+(?:\.\d+)?|\.\d+)$/;
  if (parts.length !== 2 || !parts.every(value => positiveDecimal.test(value) && Number(value) > 0)) {
    throw new Error("Enter a ratio such as 16:32, using two positive numbers.");
  }
  const ratio = Number(parts[0]) / Number(parts[1]);
  if (!Number.isFinite(ratio) || ratio < .001 || ratio > 1000) {
    throw new Error("The resulting speed ratio must be between 0.001 and 1000.");
  }
  return ratio;
}

function formatRatio(value) {
  const ratio = Math.abs(value);
  for (let driven = 1; driven <= 120; driven++) {
    const driver = Math.round(ratio * driven);
    if (driver > 0 && Math.abs(driver / driven - ratio) <= 1e-10) return driver + ":" + driven;
  }
  return ratio.toFixed(10).replace(/0+$/, "").replace(/\.$/, "") + ":1";
}

function updateRatio() {
  const e = transmissionForm.elements;
  const direction = e.reverse.checked ? "Reverse" : "Same direction";
  get("transmission-summary").textContent = e.kind.selectedOptions[0].textContent + " · " + direction;
  const source = shortShaftName(e.source.value);
  const target = shortShaftName(e.target.value);
  const preview = get("ratio-preview");
  if (e.source.value === e.target.value) {
    preview.textContent = "Choose two different shafts.";
    return;
  }
  try {
    const speed = parseRatio(e.ratio.value);
    const existing = !editingStage && state.transmissions.find(stage => stage.target === e.target.value && stage.editable && stage.name);
    preview.textContent = target + " turns at " + Number(speed.toPrecision(5)) + "× " + source +
      "'s speed, in " + (e.reverse.checked ? "the opposite direction." : "the same direction.") +
      (existing ? " Saving replaces " + target + "'s current drive connection." : "");
  } catch (error) {
    preview.textContent = error.message;
  }
}
transmissionForm.addEventListener("input", updateRatio);
transmissionForm.elements.kind.addEventListener("change", event => {
  transmissionForm.elements.reverse.checked = event.target.value === "gear";
  updateRatio();
});
get("add-transmission").onclick = () => openTransmission();

bindForm("transmission-form", "transmission", values => ({
  kind: values.kind, source: values.source, target: values.target,
  ratio: parseRatio(values.ratio),
  reverse: values.reverse === "on", replace: editingStage ||
    state.transmissions.find(stage => stage.target === values.target && stage.editable && stage.name)?.name || null
}));
function shaftName(name) {
  return state?.shaft_labels?.[name] || name;
}

function chooseShaft(name) {
  selectedShaft = selectedShaft === name ? "" : name;
  updateShaftLabels();
  if (selectedShaft) message(shaftName(name) + " selected as the default driver for a new stage.");
  else message("");
}

function createShaftButton(name, label, className) {
  const button = document.createElement("button");
  button.type = "button";
  button.className = className;
  button.textContent = label;
  button.title = shaftName(name);
  button.dataset.shaft = name;
  button.setAttribute("aria-label", shaftName(name));
  button.addEventListener("pointerdown", event => event.stopPropagation());
  button.addEventListener("click", () => chooseShaft(name));
  return button;
}

function updateShaftLabels() {
  if (!state) return;
  const labels = Object.entries(state.shaft_labels).filter(([name]) => /^roller_(?:[1-5]|shaft)$/.test(name));
  if (!labels.length) {
    for (const name of state.hinges) labels.push([name, shaftName(name)]);
  }
  const key = JSON.stringify(labels);
  if (key !== shaftKeySignature) {
    shaftKeySignature = key;
    get("shaft-key").replaceChildren(...labels.map(([name, label]) => createShaftButton(name, label, "shaft-key-button")));
  }
  const layer = get("shaft-markers");
  const viewport = get("viewport");
  const width = Math.min(viewport.clientWidth, viewport.clientHeight * 4 / 3);
  const height = width * 3 / 4;
  layer.style.width = width + "px";
  layer.style.height = height + "px";
  layer.style.left = (viewport.clientWidth - width) / 2 + "px";
  layer.style.top = (viewport.clientHeight - height) / 2 + "px";
  const markers = state.markers.filter(marker => get(marker.drive ? "show-drives" : "show-shafts").checked);
  for (const [name, element] of shaftMarkers) {
    if (!markers.some(marker => marker.name === name)) {
      element.remove();
      shaftMarkers.delete(name);
    }
  }
  for (const marker of markers) {
    if (!shaftMarkers.has(marker.name)) {
      const element = createShaftButton(marker.name, marker.short, "shaft-marker");
      layer.append(element);
      shaftMarkers.set(marker.name, element);
    }
    const element = shaftMarkers.get(marker.name);
    element.style.left = marker.x * 100 + "%";
    element.style.top = marker.y * 100 + "%";
  }
  document.querySelectorAll("[data-shaft]").forEach(element => {
    const active = element.dataset.shaft === selectedShaft;
    element.classList.toggle("selected", active);
    element.setAttribute("aria-pressed", String(active));
  });
}
get("show-shafts").addEventListener("change", updateShaftLabels);
get("show-drives").addEventListener("change", updateShaftLabels);
new ResizeObserver(updateShaftLabels).observe(get("viewport"));
const torqueDialog = get("torque-dialog");
const torqueForm = get("torque-form");
const torqueModes = {
  pivot: ["Deployment pivot · both motors", -6, 105, 2],
  pickup: ["Rollers · loaded foam pickup", 6, 420, 3.5],
  shaft: ["Single motor · shaft travel", 6, 360, 2]
};

function torqueDefaults() {
  const mode = torqueForm.elements.mode.value;
  const [, voltage, target, duration] = torqueModes[mode];
  Object.assign(torqueForm.elements.voltage, {value: voltage});
  Object.assign(torqueForm.elements.target, {value: target});
  Object.assign(torqueForm.elements.duration, {value: duration});
  get("torque-target-label").textContent = mode === "pickup" ? "Foam travel (mm)" : "Travel target (degrees)";
  get("torque-motor-field").hidden = mode !== "shaft";
}

get("test-torque").onclick = () => {
  if (!state) return;
  const names = state.controls.map(control => control.name);
  const options = ["shaft"];
  if (names.includes("Rollers_Kraken_3_V") && names.includes("Foam_push_N")) options.unshift("pickup");
  if (names.includes("Pivot_Kraken_1_V") && names.includes("Pivot_Kraken_4_V")) options.unshift("pivot");
  get("torque-mode").replaceChildren(...options.map(mode => new Option(torqueModes[mode][0], mode)));
  get("torque-motor").replaceChildren(...state.controls.filter(item => item.name !== "Foam_push_N")
    .map(item => new Option(controlTitle(item.name), item.id)));
  torqueDefaults();
  get("torque-results").replaceChildren();
  torqueForm.querySelector(".error").textContent = "";
  torqueDialog.showModal();
};
get("torque-mode").addEventListener("change", torqueDefaults);

function showTorque(result, mode) {
  const panel = get("torque-results");
  panel.replaceChildren();
  const summary = document.createElement("strong");
  const progress = result.progress.toFixed(0) + " " + result.units;
  summary.textContent = result.passed ? "Target met in " + result.time.toFixed(2) + " s"
    : "Target missed: " + progress + " in " + result.duration + " s";
  panel.append(summary);
  for (const motor of result.motors) {
    const line = document.createElement("p");
    line.textContent = controlTitle(motor.name) + ": " + motor.peak.toFixed(3) + " N·m peak at the motor shaft. "
      + (motor.lowest === null ? "Configured cap: " + motor.max.toFixed(3) + " N·m."
        : "Lowest passing cap tested: " + motor.lowest.toFixed(3) + " N·m.");
    panel.append(line);
  }
  if (mode === "pivot" && result.passed) {
    const cap = result.motors.reduce((total, motor) => total + motor.lowest * motor.gear, 0);
    const line = document.createElement("p");
    line.textContent = "At that tested limit, the two motors could deliver up to " +
      cap.toFixed(1) + " N·m combined at the pivot through the ideal gearboxes.";
    panel.append(line);
  }
  const scope = document.createElement("small");
  scope.textContent = "Simulation estimate for this pose, load, and time limit.";
  panel.append(scope);
}

torqueForm.addEventListener("submit", async event => {
  event.preventDefault();
  const values = Object.fromEntries(new FormData(torqueForm));
  const run = get("run-torque");
  run.disabled = true;
  const errorField = torqueForm.querySelector(".error");
  errorField.textContent = "";
  get("torque-results").textContent = "Testing configured torque and lower caps...";
  try {
    const response = await request("/api/torque", {method: "POST",
      headers: {"Content-Type": "application/json", "X-FRC-Studio": "1"},
      body: JSON.stringify({...values, motor: Number(values.motor)})});
    showTorque(await response.json(), values.mode);
  } catch (error) {
    get("torque-results").replaceChildren();
    errorField.textContent = error.message;
  } finally {
    run.disabled = false;
  }
});
const reduceDialog = get("reduce-dialog");
const reduceForm = get("reduce-form");
get("reduce-stl").onclick = () => reduceDialog.showModal();
reduceForm.addEventListener("submit", async event => {
  event.preventDefault();
  const data = new FormData(reduceForm);
  const mesh = data.get("mesh");
  const errorField = reduceForm.querySelector(".error");
  const result = get("reduce-result");
  const button = get("reduce-download");
  errorField.textContent = "";
  result.textContent = "Reducing mesh...";
  button.disabled = true;
  try {
    const response = await request("/api/reduce-stl", {
      method: "POST",
      body: mesh,
      headers: {"X-FRC-Studio": "1", "X-STL-Target": String(data.get("target"))}
    });
    const download = document.createElement("a");
    const url = URL.createObjectURL(await response.blob());
    download.href = url;
    download.download = mesh.name.replace(/\.stl$/i, "") + "-reduced.stl";
    download.textContent = "Download " + download.download;
    const before = Number(response.headers.get("X-STL-Input-Faces")).toLocaleString();
    const after = Number(response.headers.get("X-STL-Output-Faces")).toLocaleString();
    const shift = Number(response.headers.get("X-STL-Bounds-Shift")).toPrecision(3);
    result.replaceChildren(document.createTextNode(before + " → " + after +
      " triangles. Largest bounds shift: " + shift + " STL units. "), download);
    download.click();
  } catch (error) {
    result.textContent = "";
    errorField.textContent = error.message;
  } finally {
    button.disabled = false;
  }
});
refresh();
