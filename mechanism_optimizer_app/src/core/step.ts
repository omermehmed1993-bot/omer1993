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
 * How finely the reader cuts curved faces into triangles: flats no further from the true face than 0.03 %
 * of the part's size and no more than 0.07 rad (4 degrees) apart. With this the volume of a tube, a ball,
 * a cone and a ring comes out 0.02 to 0.08 % small; the reader's own default gives 0.1 to 0.5 %.
 */
export const STEP_READ = {
  linearUnit: 'millimeter',
  linearDeflectionType: 'bounding_box_ratio',
  linearDeflection: 0.0003,
  angularDeflection: 0.07,
} as const;

/**
 * A name as it is meant. STEP text is plain ASCII with escapes for other letters (\X2\00D8\X0\, \X\D8,
 * \S\X); many CAD systems write UTF-8 instead, which the reader hands on one byte per letter.
 */
export function stepName(raw: string): string {
  let s = raw
    .replace(/\\X2\\((?:[0-9A-Fa-f]{4})+)\\X0\\/g, (_m, hex: string) => (hex.match(/.{4}/g) ?? []).map((h) => String.fromCharCode(parseInt(h, 16))).join(''))
    .replace(/\\X4\\((?:[0-9A-Fa-f]{8})+)\\X0\\/g, (_m, hex: string) => (hex.match(/.{8}/g) ?? []).map((h) => String.fromCodePoint(parseInt(h, 16))).join(''))
    .replace(/\\X\\([0-9A-Fa-f]{2})/g, (_m, h: string) => String.fromCharCode(parseInt(h, 16)))
    .replace(/\\S\\([\s\S])/g, (_m, c: string) => String.fromCharCode(c.charCodeAt(0) + 128));
  // eslint-disable-next-line no-control-regex
  if (/[\x80-\xff]/.test(s) && !/[^\x00-\xff]/.test(s)) {
    try {
      s = new TextDecoder('utf-8', { fatal: true }).decode(Uint8Array.from(s, (c) => c.charCodeAt(0)));
    } catch {
      // not UTF-8: the letters are what they are
    }
  }
  return s.trim();
}

/**
 * The solids of a STEP file as meshes, in mm and placed as in the file's
 * assembly. Each takes the name of the assembly part that holds it (the
 * reader names a solid after its file when the part has no name of its own),
 * and names that repeat are numbered. A part used several times comes with
 * the name of the part each time: the reader does not pass on the names its
 * copies have in the assembly.
 */
export function meshesFromStep(result: StepResult, fallbackName = 'Shape'): Mesh[] {
  if (!result.success || !result.meshes) throw new Error('This STEP file could not be read.');
  // name of the nearest assembly node above each solid
  const owner = new Map<number, string>();
  const walk = (node: StepNode, inherited: string) => {
    const own = stepName(node.name ?? '');
    const name = own !== '' ? own : inherited;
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
    let name = stepName(m.name ?? '');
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
