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

/** Keeps a mesh under its shape id. Failing to store is not an error for the session: the shape stays in memory. */
export async function storeMesh(id: string, mesh: Mesh): Promise<boolean> {
  try {
    await run('readwrite', (s) => s.put({ name: mesh.name, positions: mesh.positions, indices: mesh.indices, faces: mesh.faces }, id));
    return true;
  } catch {
    return false;
  }
}

export async function loadMesh(id: string): Promise<Mesh | null> {
  try {
    const got = (await run('readonly', (s) => s.get(id))) as Partial<Mesh> | undefined;
    if (!got || !(got.positions instanceof Float32Array) || !(got.indices instanceof Uint32Array)) return null;
    return { name: got.name ?? 'Shape', positions: got.positions, indices: got.indices, ...(got.faces ? { faces: got.faces } : {}) };
  } catch {
    return null;
  }
}

export async function dropMesh(id: string): Promise<void> {
  try {
    await run('readwrite', (s) => s.delete(id));
  } catch {
    // nothing to remove
  }
}
