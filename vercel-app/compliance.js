import {strFromU8, strToU8} from "fflate";

export const contactProfiles = {
  firm: {solref: [.004, 1], solimp: [.98, .999, .001, .5, 2]},
  wheel: {solref: [.025, 1], solimp: [.12, .7, .022, .5, 2]},
  foam: {solref: [.032, 1], solimp: [.15, .72, .035, .5, 2]}
};

export function partContacts(model, body) {
  const pairs = [];
  const explicit = new Set();
  for (let i = 0; i < model.npair; i++) {
    const first = model.pair_geom1[i], second = model.pair_geom2[i];
    if (model.geom_bodyid[first] === body || model.geom_bodyid[second] === body) pairs.push(i);
    explicit.add(first);
    explicit.add(second);
  }
  const all = [];
  const colliders = [];
  for (let i = 0; i < model.ngeom; i++) {
    if (model.geom_bodyid[i] !== body) continue;
    all.push(i);
    if (model.geom_contype[i] || model.geom_conaffinity[i] || explicit.has(i)) colliders.push(i);
  }
  return {all, colliders, pairs};
}

function contactDocuments(files, entry) {
  const parser = new DOMParser();
  const documents = new Map();
  const base = entry.split("/").slice(0, -1).join("/");
  function visit(path) {
    if (!Object.hasOwn(files, path) || documents.has(path)) return;
    const xml = parser.parseFromString(strFromU8(files[path]), "application/xml");
    documents.set(path, xml);
    for (const include of xml.querySelectorAll("include[file]")) {
      const requested = include.getAttribute("file").replace(/^\.\//, "");
      const relative = base ? base + "/" + requested : requested;
      visit(Object.hasOwn(files, relative) ? relative : requested);
    }
  }
  visit(entry);
  return documents;
}

export function changeCompliance(engine, model, files, entry, body, profile) {
  const {all, colliders, pairs} = partContacts(model, body);
  const documents = contactDocuments(files, entry);
  const name = (type, id) => engine.mj_id2name(model, engine.mjtObj[type].value, id);
  const bodyName = name("mjOBJ_BODY", body);
  const authored = new Map();
  const elements = [];
  for (const [path, xml] of documents) {
    for (const geom of xml.querySelectorAll("body geom")) {
      if (geom.closest("default, asset, contact")) continue;
      const geomName = geom.getAttribute("name");
      if (geomName) authored.set(geomName, [path, geom]);
      if (geom.closest("body")?.getAttribute("name") === bodyName) elements.push([path, geom]);
    }
  }
  const names = new Set();
  const targets = colliders.map(id => {
    const geomName = name("mjOBJ_GEOM", id);
    if (geomName) {
      names.add(geomName);
      return authored.get(geomName);
    }
    const target = elements.length === all.length ? elements[all.indexOf(id)] : null;
    return target && !target[1].hasAttribute("name") ? target : null;
  });
  if (targets.some(target => !target)) throw Error("Some collision shapes cannot be matched to editable geometry in this model.");
  const pairTargets = [];
  for (const [path, xml] of documents) {
    for (const pair of xml.querySelectorAll("pair[geom1][geom2]")) {
      if (names.has(pair.getAttribute("geom1")) || names.has(pair.getAttribute("geom2"))) pairTargets.push([path, pair]);
    }
  }
  if (pairTargets.length !== pairs.length) throw Error("Some contact pairs cannot be matched to this model.");
  const changed = new Set();
  for (const [path, element] of [...targets, ...pairTargets]) {
    element.setAttribute("solref", profile.solref.join(" "));
    element.setAttribute("solimp", profile.solimp.join(" "));
    changed.add(path);
  }
  const next = {...files};
  const serializer = new XMLSerializer();
  for (const path of changed) next[path] = strToU8(serializer.serializeToString(documents.get(path)));
  for (const i of colliders) {
    model.geom_solref.set(profile.solref, i * 2);
    model.geom_solimp.set(profile.solimp, i * 5);
  }
  for (const i of pairs) {
    model.pair_solref.set(profile.solref, i * 2);
    model.pair_solimp.set(profile.solimp, i * 5);
  }
  return next;
}
