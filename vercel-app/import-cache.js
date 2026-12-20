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
        transaction.oncomplete = () => { db.close(); resolve(typeof result === "function" ? result() : result.result ?? null); };
        transaction.onabort = () => { db.close(); resolve(null); };
      } catch {
        db.close();
        resolve(null);
      }
    };
  }).catch(() => null);
}

const CHUNK_BYTES = 8 * 1024 * 1024;

export async function readImportCache(key) {
  if (!key) return null;
  return cacheTransaction("readonly", store => {
    let restore = () => null;
    const metadata = store.get(SLOT);
    metadata.onsuccess = () => {
      const record = metadata.result;
      if (record?.key !== key || !record.assets) return;
      const reads = record.assets.map(asset => {
        const chunks = Array.from({length:asset.count}, (_, index) => store.get(asset.first + index));
        return () => {
          if (chunks.some(chunk => !chunk.result)) return null;
          const bytes = new Uint8Array(asset.size);
          chunks.forEach((chunk, index) => bytes.set(chunk.result, index * CHUNK_BYTES));
          return bytes;
        };
      });
      restore = () => {
        const [binary, ...files] = reads.map(read => read());
        if (!binary || files.some(bytes => !bytes)) return null;
        return {binary, imported: {...record.imported,
          files:Object.fromEntries(record.assets.slice(1).map((asset, index) => [asset.path, files[index]]))}};
      };
    };
    return () => restore();
  });
}

export function writeImportCache(key, imported, binary) {
  if (!key || !binary) return;
  void cacheTransaction("readwrite", store => {
    store.clear();
    let offset = 0;
    const assets = [[null, binary], ...Object.entries(imported.files)].map(([path, bytes]) => {
      const first = offset;
      for (let start = 0; start < bytes.length; start += CHUNK_BYTES) {
        store.put(bytes.slice(start, start + CHUNK_BYTES), offset++);
      }
      return {path, first, count:offset-first, size:bytes.length};
    });
    return store.put({key, imported:{entry:imported.entry, notice:imported.notice}, assets}, SLOT);
  });
}