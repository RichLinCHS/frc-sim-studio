const STORE = "last-import";
const SLOT = "compiled";

export async function importCacheKey(files, settings) {
  if (!globalThis.indexedDB || !globalThis.crypto?.subtle) return null;
  try {
    const entries = [];
    for (const path of Object.keys(files).sort()) {
      const digest = await crypto.subtle.digest("SHA-256", files[path]);
      entries.push([path, Array.from(new Uint8Array(digest))]);
    }
    const encoded = new TextEncoder().encode(JSON.stringify([settings, entries]));
    return Array.from(new Uint8Array(await crypto.subtle.digest("SHA-256", encoded)),
      byte => byte.toString(16).padStart(2, "0")).join("");
  } catch {
    return null;
  }
}

function cacheTransaction(mode, operation) {
  return new Promise(resolve => {
    const request = indexedDB.open("frc-sim-imports", 1);
    request.onupgradeneeded = () => request.result.createObjectStore(STORE);
    request.onerror = request.onblocked = () => resolve(null);
    request.onsuccess = () => {
      const db = request.result;
      try {
        const transaction = db.transaction(STORE, mode);
        const result = operation(transaction.objectStore(STORE));
        transaction.oncomplete = () => { db.close(); resolve(result.result ?? null); };
        transaction.onabort = () => { db.close(); resolve(null); };
      } catch {
        db.close();
        resolve(null);
      }
    };
  }).catch(() => null);
}

export async function readImportCache(key) {
  if (!key) return null;
  const record = await cacheTransaction("readonly", store => store.get(SLOT));
  return record?.key === key ? record : null;
}

export function writeImportCache(key, imported, binary) {
  if (!key || !binary) return;
  void cacheTransaction("readwrite", store => store.put({key, imported, binary}, SLOT));
}
