// Imported shapes can be large, so their triangles are kept in the browser's
// IndexedDB and only a short description of each travels with the model.
import type { Mesh } from '../core/mesh';

const DB = 'mechanism-optimizer-shapes';
const STORE = 'meshes';

function open(): Promise<IDBDatabase> {
  return new Promise((resolve, reject) => {
    const req = indexedDB.open(DB, 1);
    req.onupgradeneeded = () => req.result.createObjectStore(STORE);
    req.onsuccess = () => resolve(req.result);
    req.onerror = () => reject(req.error);
  });
}

function run<T>(mode: IDBTransactionMode, work: (store: IDBObjectStore) => IDBRequest<T>): Promise<T> {
  return open().then(
    (db) =>
      new Promise<T>((resolve, reject) => {
        const tx = db.transaction(STORE, mode);
        const req = work(tx.objectStore(STORE));
        req.onsuccess = () => resolve(req.result);
        req.onerror = () => reject(req.error);
        tx.oncomplete = () => db.close();
        tx.onabort = () => db.close();
      }),
  );
}

/** The meshes of this session, by shape id. What is stored in the browser is read into it at the start. */
const held = new Map<string, Mesh>();

export const heldMesh = (id: string): Mesh | undefined => held.get(id);

/** Keeps a mesh under its shape id. Failing to store is not an error for the session: the shape stays in memory. */
export async function storeMesh(id: string, mesh: Mesh): Promise<boolean> {
  held.set(id, mesh);
  try {
    await run('readwrite', (s) => s.put({ name: mesh.name, positions: mesh.positions, indices: mesh.indices, faces: mesh.faces }, id));
    return true;
  } catch {
    return false;
  }
}

export async function loadMesh(id: string): Promise<Mesh | null> {
  const known = held.get(id);
  if (known) return known;
  try {
    const got = (await run('readonly', (s) => s.get(id))) as Partial<Mesh> | undefined;
    if (!got || !(got.positions instanceof Float32Array) || !(got.indices instanceof Uint32Array)) return null;
    const mesh: Mesh = { name: got.name ?? 'Shape', positions: got.positions, indices: got.indices, ...(got.faces ? { faces: got.faces } : {}) };
    held.set(id, mesh);
    return mesh;
  } catch {
    return null;
  }
}

export async function dropMesh(id: string): Promise<void> {
  held.delete(id);
  try {
    await run('readwrite', (s) => s.delete(id));
  } catch {
    // nothing to remove
  }
}

/**
 * Stores again what this session holds of `ids` and the browser has lost. The same page open in a second
 * tab clears out what its own model does not use, which can be the shapes of this one.
 */
export async function ensureStored(ids: string[]): Promise<void> {
  try {
    const keys = new Set((await run('readonly', (s) => s.getAllKeys())) as IDBValidKey[]);
    for (const id of ids) {
      const mesh = held.get(id);
      if (mesh && !keys.has(id)) await run('readwrite', (s) => s.put({ name: mesh.name, positions: mesh.positions, indices: mesh.indices, faces: mesh.faces }, id));
    }
  } catch {
    // storage unavailable: the shapes stay in memory
  }
}

/** Removes stored meshes that no shape refers to any more (left behind by an earlier visit). */
export async function dropMeshesExcept(keep: string[]): Promise<void> {
  try {
    const keys = (await run('readonly', (s) => s.getAllKeys())) as IDBValidKey[];
    for (const key of keys) if (typeof key === 'string' && !keep.includes(key) && !held.has(key)) await run('readwrite', (s) => s.delete(key));
  } catch {
    // nothing stored
  }
}
