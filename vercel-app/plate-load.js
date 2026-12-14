import {strFromU8, strToU8} from "fflate";

const settingsName = "frc_studio_plate_loads";

function settingsDocument(files, entry) {
  return new DOMParser().parseFromString(strFromU8(files[entry]), "application/xml");
}

function settingsNode(xml) {
  return xml.querySelector('mujoco > custom > text[name="frc_studio_plate_loads"]');
}

function plateSettings(xml) {
  try {
    return new Map(JSON.parse(settingsNode(xml)?.getAttribute("data") ?? "[]"));
  } catch {
    return new Map();
  }
}

export function readPlateSettings(files, entry, part) {
  return plateSettings(settingsDocument(files, entry)).get(part);
}

export function savePlateSettings(files, entry, part, settings) {
  const xml = settingsDocument(files, entry);
  const records = plateSettings(xml);
  records.set(part, settings);
  const root = xml.documentElement;
  const custom = root.querySelector(":scope > custom") || root.appendChild(xml.createElement("custom"));
  const node = settingsNode(xml) || custom.appendChild(xml.createElement("text"));
  node.setAttribute("name", settingsName);
  node.setAttribute("data", JSON.stringify([...records]));
  return {...files, [entry]: strToU8(new XMLSerializer().serializeToString(xml))};
}

export function plateEstimate({force, width, thickness, span, modulus, yieldStrength}) {
  const inertia = width * thickness ** 3 / 12;
  const stress = force * span * thickness / (2 * inertia);
  const deflection = force * span ** 3 / (3 * modulus * 1000 * inertia);
  const yieldLoad = yieldStrength * 2 * inertia / (thickness * span);
  return {stress, deflection, yieldLoad};
}

export function samplePlateContact(engine, model, data, body, axis) {
  let total = 0;
  const axes = data.xmat;
  const normal = [axes[body * 9 + axis], axes[body * 9 + 3 + axis], axes[body * 9 + 6 + axis]];
  const buffer = new engine.DoubleBuffer(6);
  const contacts = data.contact;
  try {
    for (let i = 0; i < data.ncon; i++) {
      const contact = contacts.get(i);
      if (!contact) continue;
      try {
        if (contact.efc_address < 0) continue;
        const first = model.geom_bodyid[contact.geom1] === body;
        const second = model.geom_bodyid[contact.geom2] === body;
        if (first === second) continue;
        engine.mj_contactForce(model, data, i, buffer);
        const force = buffer.GetView();
        const frame = contact.frame;
        for (let j = 0; j < 3; j++) {
          const projection = normal[0] * frame[j * 3] + normal[1] * frame[j * 3 + 1] + normal[2] * frame[j * 3 + 2];
          total += (second ? 1 : -1) * force[j] * projection;
        }
      } finally {
        contact.delete();
      }
    }
  } finally {
    contacts.delete();
    buffer.delete();
  }
  return Math.abs(total);
}
