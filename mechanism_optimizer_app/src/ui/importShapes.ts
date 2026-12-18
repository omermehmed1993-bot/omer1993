// Reading CAD files into meshes. STL and OBJ are read by the app itself; a
// STEP file needs the Open CASCADE reader, which is loaded from a separate
// file the first time one is opened.
import { parseOBJ, parseSTL, weld, type Mesh } from '../core/mesh';
import { STEP_READ, meshesFromStep, type StepResult } from '../core/step';

/** The unit an STL or OBJ file is written in (these formats do not say). A STEP file states its own. */
export type FileUnit = 'mm' | 'cm' | 'm' | 'in';
export const UNIT_SCALE: Record<FileUnit, number> = { mm: 1, cm: 10, m: 1000, in: 25.4 };

interface StepReader {
  ReadStepFile: (data: Uint8Array, params: Record<string, unknown> | null) => StepResult;
}
type ReaderFactory = (options: { wasmBinary: ArrayBuffer }) => Promise<StepReader>;

let reader: Promise<StepReader> | null = null;

/** Loads the STEP reader once. Rejects with a message for the user when its files are not beside the page. */
function stepReader(): Promise<StepReader> {
  if (reader) return reader;
  const loading = (async () => {
    const missing =
      location.protocol === 'file:'
        ? 'STEP files can only be opened when the page is served, not when it is opened from disk. Run "npm run preview" and open the address it prints, or import an STL or OBJ file instead.'
        : 'STEP files cannot be read in this copy of the page: the STEP reader is a separate 7.6 MB file that lies beside the page when the tool is run from its repository ("npm run preview"). Import an STL or OBJ file here instead.';
    if (location.protocol === 'file:') throw new Error(missing);
    let binary: ArrayBuffer;
    try {
      const got = await fetch('occt/occt-import-js.wasm');
      if (!got.ok) throw new Error(String(got.status));
      binary = await got.arrayBuffer();
    } catch {
      throw new Error(missing);
    }
    const factory = await new Promise<ReaderFactory>((resolve, reject) => {
      const known = (window as unknown as { occtimportjs?: ReaderFactory }).occtimportjs;
      if (known) return resolve(known);
      const tag = document.createElement('script');
      tag.src = 'occt/occt-import-js.js';
      tag.onload = () => {
        const made = (window as unknown as { occtimportjs?: ReaderFactory }).occtimportjs;
        if (made) resolve(made);
        else reject(new Error(missing));
      };
      tag.onerror = () => reject(new Error(missing));
      document.head.appendChild(tag);
    });
    try {
      return await factory({ wasmBinary: binary });
    } catch {
      throw new Error('The STEP reader could not be started in this browser. Import an STL or OBJ file instead.');
    }
  })();
  reader = loading;
  // a failed load may be tried again
  loading.catch(() => {
    if (reader === loading) reader = null;
  });
  return loading;
}

const baseName = (file: string) => file.replace(/\.[^.]+$/, '') || 'Shape';

/** Multiplies every coordinate of a mesh by `k`. */
function scaled(mesh: Mesh, k: number): Mesh {
  if (k === 1) return mesh;
  const positions = new Float32Array(mesh.positions.length);
  for (let i = 0; i < positions.length; i++) positions[i] = mesh.positions[i] * k;
  return { ...mesh, positions };
}

/**
 * The shapes in a STEP, STL or OBJ file, in mm. `unit` is what an STL or OBJ
 * file is written in. Throws an Error with a message for the user when the
 * file cannot be read.
 */
export async function readShapeFile(file: File, unit: FileUnit): Promise<Mesh[]> {
  const name = baseName(file.name);
  const ext = file.name.toLowerCase().match(/\.([^.]+)$/)?.[1] ?? '';
  let meshes: Mesh[];
  if (ext === 'stl') {
    meshes = [scaled(parseSTL(await file.arrayBuffer(), name), UNIT_SCALE[unit])];
  } else if (ext === 'obj') {
    meshes = parseOBJ(await file.text(), name).map((m) => scaled(m, UNIT_SCALE[unit]));
  } else if (ext === 'step' || ext === 'stp') {
    const occt = await stepReader();
    const result = occt.ReadStepFile(new Uint8Array(await file.arrayBuffer()), { ...STEP_READ });
    meshes = meshesFromStep(result, name);
  } else {
    throw new Error(`"${file.name}" is not a STEP, STL or OBJ file.`);
  }
  // one vertex where triangles meet, so that a closed solid is recognised as closed
  const out = meshes.map((m) => weld(m)).filter((m) => m.indices.length >= 3);
  if (out.length === 0) throw new Error(`"${file.name}" holds no triangles.`);
  return out;
}
