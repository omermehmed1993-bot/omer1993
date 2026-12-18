// Turns what the STEP reader (occt-import-js) returns into the app's meshes.
// The reader itself is loaded by the interface when a STEP file is opened;
// this part has no dependency on it and can be tested on its own.
import type { Mesh } from './mesh';

/** One tessellated solid as the reader gives it. */
export interface StepMesh {
  name?: string;
  attributes: { position: { array: ArrayLike<number> } };
  index: { array: ArrayLike<number> };
  /** Triangle ranges of the faces of the solid, inclusive. */
  brep_faces?: { first: number; last: number }[];
}

export interface StepNode {
  name?: string;
  meshes: number[];
  children: StepNode[];
}

export interface StepResult {
  success: boolean;
  root?: StepNode;
  meshes?: StepMesh[];
}

/**
 * The solids of a STEP file as meshes, in mm and placed as in the file's
 * assembly. Each takes the name of the assembly part that holds it (the
 * reader names a solid after its file when the part has no name of its own),
 * and names that repeat are numbered.
 */
export function meshesFromStep(result: StepResult, fallbackName = 'Shape'): Mesh[] {
  if (!result.success || !result.meshes) throw new Error('This STEP file could not be read.');
  // name of the nearest assembly node above each solid
  const owner = new Map<number, string>();
  const walk = (node: StepNode, inherited: string) => {
    const name = node.name && node.name.trim() !== '' ? node.name.trim() : inherited;
    for (const m of node.meshes) if (!owner.has(m)) owner.set(m, name);
    for (const c of node.children) walk(c, name);
  };
  if (result.root) walk(result.root, '');
  const generic = (n: string) => n === '' || /^open cascade step translator/i.test(n);
  const used = new Map<string, number>();
  const out: Mesh[] = [];
  result.meshes.forEach((m, k) => {
    const pos = m.attributes.position.array;
    const idx = m.index.array;
    if (pos.length < 9 || idx.length < 3) return;
    let name = (m.name ?? '').trim();
    if (generic(name)) name = owner.get(k) ?? '';
    if (generic(name)) name = fallbackName;
    const seen = used.get(name) ?? 0;
    used.set(name, seen + 1);
    const triangles = Math.floor(idx.length / 3);
    const faces: [number, number][] = (m.brep_faces ?? [])
      .filter((f) => f.first >= 0 && f.last >= f.first && f.last < triangles)
      .map((f) => [f.first, f.last]);
    out.push({
      name: seen === 0 ? name : `${name} ${seen + 1}`,
      positions: Float32Array.from(pos),
      indices: Uint32Array.from(idx),
      ...(faces.length > 0 ? { faces } : {}),
    });
  });
  if (out.length === 0) throw new Error('This STEP file holds no solid shapes.');
  return out;
}
