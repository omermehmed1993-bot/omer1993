// Imported CAD shapes in the 3D view: one see-through mesh per shape, carried by
// the part it belongs to, with picking and a mark for the face that was picked.
import * as THREE from 'three';
import type { Mesh, Vec3 } from '../../core';

export interface ShownShape {
  id: string;
  mesh: Mesh;
  /** The part it moves with. */
  body: string;
  color: string;
}

/** A click on a shape: which triangle, and where, in the coordinates of the drawn position. */
export interface ShapeHit {
  shape: string;
  triangle: number;
  point: Vec3;
}

/** What to mark on a shape: the triangles of a face, its centre, and the axis of a hole or pin. */
export interface ShapeMark {
  shape: string;
  triangles: number[];
  centre: Vec3;
  axis?: Vec3;
  /** Half the length of the axis line to draw, mm. */
  reach?: number;
  clicked?: Vec3;
}

interface Entry {
  mesh: Mesh;
  body: string;
  group: THREE.Group;
  object: THREE.Mesh;
  geometry: THREE.BufferGeometry;
  material: THREE.MeshStandardMaterial;
}

export class ShapeLayer {
  readonly root = new THREE.Group();
  private readonly entries = new Map<string, Entry>();
  private readonly markGroup = new THREE.Group();
  private readonly markStuff: { dispose(): void }[] = [];
  private readonly scratch = new THREE.Matrix4();

  constructor() {
    this.root.name = 'shapes';
  }

  /** Shows exactly these shapes. A shape whose mesh is unchanged keeps its geometry. */
  set(shapes: ShownShape[]): void {
    const wanted = new Set(shapes.map((s) => s.id));
    for (const [id, e] of this.entries) {
      if (wanted.has(id)) continue;
      this.remove(e);
      this.entries.delete(id);
    }
    for (const s of shapes) {
      let e = this.entries.get(s.id);
      if (e && e.mesh !== s.mesh) {
        this.remove(e);
        this.entries.delete(s.id);
        e = undefined;
      }
      if (!e) {
        const geometry = new THREE.BufferGeometry();
        geometry.setAttribute('position', new THREE.BufferAttribute(s.mesh.positions, 3));
        geometry.setIndex(new THREE.BufferAttribute(s.mesh.indices, 1));
        geometry.computeBoundingBox();
        geometry.computeBoundingSphere();
        // See-through, so the points and bars of the mechanism stay visible inside it.
        const material = new THREE.MeshStandardMaterial({
          color: new THREE.Color(s.color),
          flatShading: true,
          transparent: true,
          opacity: 0.5,
          roughness: 0.85,
          metalness: 0,
          side: THREE.DoubleSide,
          depthWrite: false,
        });
        const object = new THREE.Mesh(geometry, material);
        object.name = `shape:${s.id}`;
        object.renderOrder = 2;
        const group = new THREE.Group();
        group.matrixAutoUpdate = false;
        group.add(object);
        this.root.add(group);
        e = { mesh: s.mesh, body: s.body, group, object, geometry, material };
        this.entries.set(s.id, e);
      }
      e.body = s.body;
      e.material.color.set(s.color);
    }
  }

  /** Moves every shape with its part. `matrixOf` fills in the part's matrix and says whether it has one. */
  place(matrixOf: (body: string, out: THREE.Matrix4) => boolean): void {
    for (const e of this.entries.values()) {
      const ok = matrixOf(e.body, this.scratch);
      e.group.visible = ok;
      if (ok) e.group.matrix.copy(this.scratch);
      e.group.matrixWorldNeedsUpdate = true;
    }
  }

  /** The nearest shape under the ray, or null. */
  pick(raycaster: THREE.Raycaster): ShapeHit | null {
    this.root.updateMatrixWorld(true);
    const objects = [...this.entries.values()].filter((e) => e.group.visible).map((e) => e.object);
    const hits = raycaster.intersectObjects(objects, false);
    const hit = hits.find((h) => typeof h.faceIndex === 'number');
    if (!hit) return null;
    const id = [...this.entries].find(([, e]) => e.object === hit.object)?.[0];
    if (!id) return null;
    const local = hit.object.worldToLocal(hit.point.clone());
    return { shape: id, triangle: hit.faceIndex as number, point: [local.x, local.y, local.z] };
  }

  /** Marks a face of a shape (or clears the mark). `size` is the radius of the centre dot, mm. */
  mark(m: ShapeMark | null, color: string, size: number): void {
    this.markGroup.removeFromParent();
    this.markGroup.clear();
    for (const x of this.markStuff.splice(0)) x.dispose();
    const e = m ? this.entries.get(m.shape) : undefined;
    if (!m || !e) return;
    const keep = <T extends { dispose(): void }>(x: T): T => {
      this.markStuff.push(x);
      return x;
    };
    const P = e.mesh.positions;
    const I = e.mesh.indices;
    const face = new Float32Array(9 * m.triangles.length);
    m.triangles.forEach((t, k) => {
      for (let c = 0; c < 3; c++) {
        const v = 3 * I[3 * t + c];
        face[9 * k + 3 * c] = P[v];
        face[9 * k + 3 * c + 1] = P[v + 1];
        face[9 * k + 3 * c + 2] = P[v + 2];
      }
    });
    const tint = new THREE.Color(color);
    const faceGeometry = keep(new THREE.BufferGeometry());
    faceGeometry.setAttribute('position', new THREE.BufferAttribute(face, 3));
    const faceMaterial = keep(
      new THREE.MeshBasicMaterial({ color: tint, transparent: true, opacity: 0.55, side: THREE.DoubleSide, depthWrite: false, polygonOffset: true, polygonOffsetFactor: -2, polygonOffsetUnits: -2 }),
    );
    const faceMesh = new THREE.Mesh(faceGeometry, faceMaterial);
    faceMesh.renderOrder = 3;
    this.markGroup.add(faceMesh);
    const over = keep(new THREE.MeshBasicMaterial({ color: tint, depthTest: false, transparent: true }));
    const ball = keep(new THREE.SphereGeometry(1, 16, 12));
    const dot = (at: Vec3, r: number) => {
      const d = new THREE.Mesh(ball, over);
      d.position.set(at[0], at[1], at[2]);
      d.scale.setScalar(r);
      d.renderOrder = 9;
      this.markGroup.add(d);
    };
    dot(m.centre, size);
    if (m.clicked) dot(m.clicked, size * 0.6);
    if (m.axis && m.reach) {
      const a = m.axis;
      const r = m.reach;
      const lineGeometry = keep(new THREE.BufferGeometry());
      lineGeometry.setAttribute(
        'position',
        new THREE.BufferAttribute(new Float32Array([m.centre[0] - a[0] * r, m.centre[1] - a[1] * r, m.centre[2] - a[2] * r, m.centre[0] + a[0] * r, m.centre[1] + a[1] * r, m.centre[2] + a[2] * r]), 3),
      );
      const line = new THREE.Line(lineGeometry, keep(new THREE.LineBasicMaterial({ color: tint, depthTest: false, transparent: true })));
      line.renderOrder = 9;
      line.frustumCulled = false;
      this.markGroup.add(line);
    }
    e.group.add(this.markGroup);
  }

  /** Grows `box` to hold every shape where it is now. Returns whether there was any. */
  bounds(box: THREE.Box3): boolean {
    this.root.updateMatrixWorld(true);
    let any = false;
    const b = new THREE.Box3();
    for (const e of this.entries.values()) {
      if (!e.geometry.boundingBox) continue;
      b.copy(e.geometry.boundingBox).applyMatrix4(e.group.matrixWorld);
      box.union(b);
      any = true;
    }
    return any;
  }

  get count(): number {
    return this.entries.size;
  }

  private remove(e: Entry): void {
    e.group.removeFromParent();
    e.geometry.dispose();
    e.material.dispose();
  }

  dispose(): void {
    this.mark(null, '#000', 1);
    for (const e of this.entries.values()) this.remove(e);
    this.entries.clear();
    this.root.removeFromParent();
  }
}
