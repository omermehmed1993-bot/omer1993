// Builds the three.js objects for one mechanism and updates them per sweep step.
// Everything that belongs to a moving body lives in a Group whose matrix is that
// body's pose (world = p + R (x - origin)), so changing the step only rewrites a
// few matrices plus the parts that span two bodies (links, fixed-direction loads).
import * as THREE from 'three';
import { GROUND, bodyPoints, gapOfPair, outlinePoints, partBars, type DesignVar, type Model, type SweepResult, type Vec3 } from '../../core';
import { finite3, niceStep, skeleton } from './geometry';
import type { Palette } from './theme';

export interface PickPoint {
  id: string;
  name: string;
  mesh: THREE.Object3D;
}

export interface AxisLabel {
  text: string;
  pos: THREE.Vector3;
  color: string;
}

export interface MechanismView {
  root: THREE.Group;
  points: PickPoint[];
  axisLabels: AxisLabel[];
  /** The gap between the two nearest checked parts at the shown position, or null. Updated by setStep. */
  gap: { pos: THREE.Vector3; clearance: number } | null;
  /** Bounding sphere of every point over the whole sweep. */
  bounds: THREE.Sphere;
  diag: number;
  setStep(step: number): void;
  /** Where a part is at the shown position (the identity for Ground). False when the part has no pose there. */
  bodyMatrix(body: string, out: THREE.Matrix4): boolean;
  /** Radius the points are drawn with, mm. */
  pointRadius: number;
  /** Show the gap between these two checked items instead of the closest pair overall (null: the closest pair). */
  setGapPair(pair: { a: string; b: string } | null): void;
  setHighlight(selected: string | null, hovered: string | null): void;
  dispose(): void;
}

export interface BuildInput {
  model: Model;
  result: SweepResult | null;
  compare: { model: Model; result: SweepResult } | null;
  variables: DesignVar[];
  palette: Palette;
}

const UP = new THREE.Vector3(0, 1, 0);
const tmpA = new THREE.Vector3();
const tmpB = new THREE.Vector3();
const tmpD = new THREE.Vector3();

/** Pose matrix of moving body i at a step; false when the pose is not usable (identity is written). */
function poseMatrix(res: SweepResult | null, step: number, i: number, out: THREE.Matrix4): boolean {
  out.identity();
  if (!res || i < 0) return true;
  const st = res.steps[step];
  const pose = st?.poses[i];
  const o = res.origins[i];
  if (!pose || !o) return true;
  const R = pose.R;
  const p = pose.p;
  if (!R || R.length < 9 || !R.every(Number.isFinite) || !finite3(p) || !finite3(o)) return false;
  out.set(
    R[0], R[1], R[2], p[0] - (R[0] * o[0] + R[1] * o[1] + R[2] * o[2]),
    R[3], R[4], R[5], p[1] - (R[3] * o[0] + R[4] * o[1] + R[5] * o[2]),
    R[6], R[7], R[8], p[2] - (R[6] * o[0] + R[7] * o[1] + R[8] * o[2]),
    0, 0, 0, 1,
  );
  return true;
}

/** A clearance radius that is in use: a positive number, else 0 (not checked). */
const radiusOf = (r: number | undefined): number => (typeof r === 'number' && Number.isFinite(r) && r > 0 ? r : 0);

const hasSteps = (r: SweepResult | null): r is SweepResult => !!r && Array.isArray(r.steps) && r.steps.length > 0;

/** Which body a point is drawn with: the first moving owner, else ground, else none. */
function displayBodies(model: Model): { owner: Map<string, string | null>; owned: Map<string, string[]> } {
  const owned = bodyPoints(model);
  const owner = new Map<string, string | null>();
  for (const b of model.bodies) {
    for (const pid of owned.get(b.id) ?? []) {
      const cur = owner.get(pid);
      if (cur === undefined || (cur === GROUND && b.id !== GROUND)) owner.set(pid, b.id);
    }
  }
  // An outline point moves with its part, like the part's other points.
  for (const b of model.bodies) {
    for (const pid of b.shape ?? []) {
      const cur = owner.get(pid);
      if (cur === undefined || cur === null || (cur === GROUND && b.id !== GROUND)) owner.set(pid, b.id);
    }
  }
  return { owner, owned };
}

/** A set of body frames for one (model, result) pair. */
class Frames {
  readonly groups = new Map<string, THREE.Group>();
  private readonly index = new Map<string, number>();
  private readonly mats = new Map<string, THREE.Matrix4>();
  constructor(
    model: Model,
    private readonly result: SweepResult | null,
    parent: THREE.Object3D,
  ) {
    for (const b of model.bodies) {
      if (this.groups.has(b.id)) continue;
      const g = new THREE.Group();
      g.name = `body:${b.id}`;
      g.matrixAutoUpdate = false;
      parent.add(g);
      this.groups.set(b.id, g);
      this.mats.set(b.id, new THREE.Matrix4());
      const i = result && b.id !== GROUND ? result.bodyIds.indexOf(b.id) : -1;
      this.index.set(b.id, i);
    }
  }
  group(body: string): THREE.Group | undefined {
    return this.groups.get(body);
  }
  /** Matrix of a body at a step (identity for ground or without a result). */
  matrixAt(body: string, step: number, out: THREE.Matrix4): boolean {
    return poseMatrix(hasSteps(this.result) ? this.result : null, step, this.index.get(body) ?? -1, out);
  }
  setStep(stepIndex: number) {
    const n = hasSteps(this.result) ? this.result.steps.length : 0;
    const step = n ? Math.max(0, Math.min(n - 1, stepIndex)) : -1;
    for (const [id, g] of this.groups) {
      const m = this.mats.get(id)!;
      const ok = this.matrixAt(id, step, m);
      g.matrix.copy(m);
      g.matrixWorldNeedsUpdate = true;
      g.visible = ok;
    }
  }
  /** World position of a design point carried by a body, at the current step. */
  world(body: string, design: Vec3, out: THREE.Vector3): THREE.Vector3 {
    out.set(design[0], design[1], design[2]);
    const m = this.mats.get(body);
    if (m) out.applyMatrix4(m);
    return out;
  }
}

export function buildMechanism(input: BuildInput): MechanismView {
  const { model, palette } = input;
  const result = hasSteps(input.result) ? input.result : null;
  const disposables = new Set<{ dispose(): void }>();
  const track = <T extends { dispose(): void }>(x: T): T => {
    disposables.add(x);
    return x;
  };
  const root = new THREE.Group();
  root.name = 'mechanism';

  const posOf = new Map<string, Vec3>();
  const nameOf = new Map<string, string>();
  for (const p of model.points) {
    nameOf.set(p.id, p.name || p.id);
    if (finite3(p.pos)) posOf.set(p.id, [p.pos[0], p.pos[1], p.pos[2]]);
  }
  const { owner, owned } = displayBodies(model);

  const bodyColor = new Map<string, string>();
  let k = 0;
  for (const b of model.bodies) {
    if (b.id === GROUND) {
      bodyColor.set(b.id, palette.ground);
      continue;
    }
    const ri = result ? result.bodyIds.indexOf(b.id) : -1;
    const i = ri >= 0 ? ri : k;
    k++;
    bodyColor.set(b.id, palette.bodies[i % palette.bodies.length]);
  }
  const colorOf = (body: string) => bodyColor.get(body) ?? palette.muted;

  // ---- frames, bounds -------------------------------------------------------
  const frames = new Frames(model, result, root);
  const mTmp = new THREE.Matrix4();
  const box = new THREE.Box3();
  const nSteps = result ? result.steps.length : 0;
  for (const [pid, pos] of posOf) {
    const v = tmpA.set(pos[0], pos[1], pos[2]);
    box.expandByPoint(v);
    const b = owner.get(pid);
    if (!b || b === GROUND || !result) continue;
    for (let s = 0; s < nSteps; s++) {
      if (!frames.matrixAt(b, s, mTmp)) continue;
      v.set(pos[0], pos[1], pos[2]).applyMatrix4(mTmp);
      if (Number.isFinite(v.x + v.y + v.z)) box.expandByPoint(v);
    }
  }
  if (box.isEmpty()) box.set(new THREE.Vector3(-250, -250, -250), new THREE.Vector3(250, 250, 250));
  let diag = box.getSize(new THREE.Vector3()).length();
  if (!(diag > 1e-9)) {
    // a single point or coincident points: give it a nominal size
    const c = box.getCenter(new THREE.Vector3());
    box.set(c.clone().subScalar(50), c.clone().addScalar(50));
    diag = box.getSize(new THREE.Vector3()).length();
  }
  const bounds = box.getBoundingSphere(new THREE.Sphere());
  const d = diag;

  // ---- shared geometry and materials ---------------------------------------
  const geo = {
    cyl: track(new THREE.CylinderGeometry(1, 1, 1, 18, 1)),
    sphere: track(new THREE.SphereGeometry(1, 20, 14)),
    cone: track(new THREE.ConeGeometry(1, 1, 20, 1)),
    box: track(new THREE.BoxGeometry(1, 1, 1)),
    octa: track(new THREE.OctahedronGeometry(1, 0)),
    torus: track(new THREE.TorusGeometry(1, 0.22, 10, 32)),
  };
  const matCache = new Map<string, THREE.Material>();
  const solid = (color: string, opacity = 1): THREE.Material => {
    const key = `s|${color}|${opacity}`;
    let m = matCache.get(key);
    if (!m) {
      m = track(
        new THREE.MeshStandardMaterial({
          color: new THREE.Color(color),
          roughness: 0.55,
          metalness: 0.05,
          transparent: opacity < 1,
          opacity,
          depthWrite: opacity >= 1,
        }),
      );
      matCache.set(key, m);
    }
    return m;
  };
  const lineMat = (color: string, opacity: number): THREE.LineBasicMaterial => {
    const key = `l|${color}|${opacity}`;
    let m = matCache.get(key);
    if (!m) {
      m = track(new THREE.LineBasicMaterial({ color: new THREE.Color(color), transparent: true, opacity, depthWrite: false }));
      matCache.set(key, m);
    }
    return m as THREE.LineBasicMaterial;
  };

  /** See-through material for bars drawn at their clearance radius. */
  const sheath = (color: string): THREE.Material => {
    const key = `h|${color}`;
    let m = matCache.get(key);
    if (!m) {
      m = track(
        new THREE.MeshStandardMaterial({
          color: new THREE.Color(color),
          roughness: 0.7,
          metalness: 0,
          transparent: true,
          opacity: 0.32,
          depthWrite: false,
        }),
      );
      matCache.set(key, m);
    }
    return m;
  };

  const barR = 0.008 * d;
  const pointR = 0.0135 * d;

  const mesh = (g: THREE.BufferGeometry, m: THREE.Material) => new THREE.Mesh(g, m);
  /** Place a unit Y cylinder/box between a and b. */
  const placeBar = (obj: THREE.Object3D, a: THREE.Vector3, b: THREE.Vector3, r: number, rz = r) => {
    tmpD.subVectors(b, a);
    const len = tmpD.length();
    if (!(len > 1e-9) || !Number.isFinite(len)) {
      obj.visible = false;
      return;
    }
    obj.visible = true;
    obj.position.copy(a).addScaledVector(tmpD, 0.5);
    obj.quaternion.setFromUnitVectors(UP, tmpD.multiplyScalar(1 / len));
    obj.scale.set(r, len, rz);
  };
  const v3 = (p: Vec3) => new THREE.Vector3(p[0], p[1], p[2]);
  const unit = (a: readonly number[] | undefined, fb: Vec3 = [0, 0, 1]) => {
    const v = finite3(a) ? v3(a) : v3(fb);
    return v.lengthSq() > 1e-18 ? v.normalize() : v3(fb);
  };

  const updaters: ((step: number) => void)[] = [];

  // ---- ground grid ------------------------------------------------------------
  {
    const z0 = Math.min(box.min.z, 0);
    const spacing = niceStep(d / 12);
    const ext = Math.max(box.max.x - box.min.x, box.max.y - box.min.y, d * 0.5) * 1.5;
    const div = Math.max(4, Math.min(80, 2 * Math.ceil(ext / spacing / 2)));
    const size = div * spacing;
    const cx = Math.round((box.min.x + box.max.x) / 2 / spacing) * spacing;
    const cy = Math.round((box.min.y + box.max.y) / 2 / spacing) * spacing;
    const grid = new THREE.GridHelper(size, div, new THREE.Color(palette.stageGrid), new THREE.Color(palette.stageGrid));
    track(grid.geometry);
    track(grid.material as THREE.Material);
    grid.rotation.x = Math.PI / 2;
    grid.position.set(cx, cy, z0);
    grid.renderOrder = -1;
    root.add(grid);
  }

  // ---- axes triad -------------------------------------------------------------
  const axisLabels: AxisLabel[] = [];
  {
    const L = 0.07 * d;
    const axes: [Vec3, string, string][] = [
      [[1, 0, 0], palette.crit, 'X'],
      [[0, 1, 0], palette.good, 'Y'],
      [[0, 0, 1], palette.accent, 'Z'],
    ];
    const o = new THREE.Vector3();
    for (const [dir, color, text] of axes) {
      const end = v3(dir).multiplyScalar(L);
      const shaft = mesh(geo.cyl, solid(color));
      placeBar(shaft, o, end, barR * 0.3);
      root.add(shaft);
      const tip = mesh(geo.cone, solid(color));
      tip.scale.set(barR * 0.9, L * 0.22, barR * 0.9);
      tip.quaternion.setFromUnitVectors(UP, v3(dir));
      tip.position.copy(v3(dir).multiplyScalar(L * 1.08));
      root.add(tip);
      axisLabels.push({ text, pos: v3(dir).multiplyScalar(L * 1.38), color });
    }
  }

  // ---- body skeletons, faces, centres of mass ---------------------------------
  const gravityOn = finite3(model.gravity) && Math.hypot(...model.gravity) > 1e-9;
  for (const b of model.bodies) {
    if (b.id === GROUND) continue;
    const g = frames.group(b.id);
    if (!g) continue;
    const color = colorOf(b.id);
    const ids = owned.get(b.id) ?? [];
    // the COM is drawn as a marker, so it does not shape the skeleton unless it is also a mount
    const skelIds = outlinePoints(model, b.id);
    const sk = skeleton(
      skelIds.map((id) => posOf.get(id)).filter((p): p is Vec3 => !!p),
      d * 1e-6,
    );
    const pts = sk.pts.map(v3);
    // A part checked for clearance is drawn with bars of its true radius: thinner than usual when the
    // radius is small, and as a see-through sleeve over the usual bar when it is larger, so joints stay visible.
    const r = radiusOf(b.radius);
    for (const [i, j] of sk.edges) {
      const bar = mesh(geo.cyl, solid(color));
      placeBar(bar, pts[i], pts[j], r > 0 ? Math.min(barR, r) : barR);
      g.add(bar);
    }
    if (r > 0) {
      // What the clearance check measures: the part's own bars, or else a round bar from its middle to each of its points.
      const checked = partBars(model, b.id);
      const drawn = new Set(sk.edges.map(([i, j]) => [pts[i], pts[j]].map((p) => `${p.x},${p.y},${p.z}`).sort().join('|')));
      for (const [p, q] of checked) {
        const a = v3(p);
        const c = v3(q);
        const key = [a, c].map((x) => `${x.x},${x.y},${x.z}`).sort().join('|');
        if (a.distanceTo(c) > 0 && (r > barR || !drawn.has(key))) {
          // a see-through sleeve at the true radius
          const bar = mesh(geo.cyl, sheath(color));
          placeBar(bar, a, c, r);
          g.add(bar);
        }
      }
      if (r > barR) {
        for (const p of pts) {
          const cap = mesh(geo.sphere, sheath(color));
          cap.scale.setScalar(r);
          cap.position.copy(p);
          g.add(cap);
        }
      }
    }
    if (sk.face) {
      const verts: number[] = [];
      const p0 = pts[sk.face[0]];
      for (let i = 1; i + 1 < sk.face.length; i++) {
        const p1 = pts[sk.face[i]];
        const p2 = pts[sk.face[i + 1]];
        verts.push(p0.x, p0.y, p0.z, p1.x, p1.y, p1.z, p2.x, p2.y, p2.z);
      }
      const fg = track(new THREE.BufferGeometry());
      fg.setAttribute('position', new THREE.Float32BufferAttribute(verts, 3));
      fg.computeVertexNormals();
      const fm = track(
        new THREE.MeshBasicMaterial({
          color: new THREE.Color(color),
          transparent: true,
          opacity: 0.16,
          side: THREE.DoubleSide,
          depthWrite: false,
        }),
      );
      g.add(new THREE.Mesh(fg, fm));
    }
    if (gravityOn && b.mass > 0) {
      let com: Vec3 | undefined = b.com ? posOf.get(b.com) : undefined;
      if (!com) {
        const ps = ids.map((id) => posOf.get(id)).filter((p): p is Vec3 => !!p);
        if (ps.length) com = [0, 1, 2].map((a) => ps.reduce((s, p) => s + p[a], 0) / ps.length) as Vec3;
      }
      if (com) {
        const m = mesh(geo.octa, solid(color));
        m.scale.setScalar(0.02 * d);
        m.position.set(com[0], com[1], com[2]);
        g.add(m);
        const ring = mesh(geo.octa, lineMatWire(color));
        ring.scale.setScalar(0.034 * d);
        ring.position.copy(m.position);
        g.add(ring);
      }
    }
  }
  function lineMatWire(color: string): THREE.Material {
    const key = `w|${color}`;
    let m = matCache.get(key);
    if (!m) {
      m = track(new THREE.MeshBasicMaterial({ color: new THREE.Color(color), wireframe: true, transparent: true, opacity: 0.6 }));
      matCache.set(key, m);
    }
    return m;
  }

  // ---- ground anchors ---------------------------------------------------------
  {
    const g = frames.group(GROUND);
    for (const pid of owned.get(GROUND) ?? []) {
      const p = posOf.get(pid);
      if (!p || !g) continue;
      const h = 0.045 * d;
      const cone = mesh(geo.cone, solid(palette.ground));
      cone.scale.set(0.02 * d, h, 0.02 * d);
      cone.rotation.x = Math.PI / 2; // apex +Y -> +Z
      cone.position.set(p[0], p[1], p[2] - h / 2 - pointR * 0.4);
      g.add(cone);
      const plate = mesh(geo.cyl, solid(palette.ground));
      plate.scale.set(0.03 * d, 0.004 * d, 0.03 * d);
      plate.rotation.x = Math.PI / 2;
      plate.position.set(p[0], p[1], p[2] - h - pointR * 0.4);
      g.add(plate);
    }
  }

  // ---- joints -------------------------------------------------------------------
  for (const j of model.joints) {
    const p = posOf.get(j.point);
    const g = frames.group(j.bodyA) ?? frames.group(GROUND);
    if (!p || !g) continue;
    const color = colorOf(j.bodyB);
    const axis = unit(j.axis);
    const q = new THREE.Quaternion().setFromUnitVectors(UP, axis);
    const jg = new THREE.Group();
    jg.position.set(p[0], p[1], p[2]);
    jg.quaternion.copy(q);
    g.add(jg);
    let ringR = 0;
    switch (j.type) {
      case 'revolute': {
        const m = mesh(geo.cyl, solid(color));
        m.scale.set(0.011 * d, 0.055 * d, 0.011 * d);
        jg.add(m);
        ringR = 0.0165 * d;
        break;
      }
      case 'spherical': {
        const m = mesh(geo.sphere, solid(color, 0.45));
        m.scale.setScalar(0.021 * d);
        jg.add(m);
        ringR = 0.024 * d;
        break;
      }
      case 'prismatic': {
        const m = mesh(geo.box, solid(color));
        m.scale.set(0.013 * d, 0.14 * d, 0.013 * d);
        jg.add(m);
        ringR = 0.016 * d;
        break;
      }
      case 'cylindrical': {
        const m = mesh(geo.cyl, solid(color));
        m.scale.set(0.0055 * d, 0.15 * d, 0.0055 * d);
        jg.add(m);
        const sleeve = mesh(geo.cyl, solid(color, 0.5));
        sleeve.scale.set(0.012 * d, 0.04 * d, 0.012 * d);
        jg.add(sleeve);
        ringR = 0.016 * d;
        break;
      }
      case 'fixed': {
        const m = mesh(geo.box, solid(color));
        m.scale.setScalar(0.026 * d);
        jg.add(m);
        ringR = 0.022 * d;
        break;
      }
    }
    if (j.motor && ringR > 0) {
      for (const off of [-0.012 * d, 0.012 * d]) {
        const ring = mesh(geo.torus, solid(palette.accent));
        ring.scale.setScalar(ringR);
        ring.rotation.x = Math.PI / 2; // torus lies in XY; turn it around the local Y axis
        ring.position.y = j.type === 'revolute' ? off : off * 2;
        jg.add(ring);
      }
    }
  }

  // ---- links ---------------------------------------------------------------------
  for (const l of model.links) {
    const pa = posOf.get(l.pointA);
    const pb = posOf.get(l.pointB);
    if (!pa || !pb) continue;
    // A member checked for clearance: what is drawn fits inside its true radius, and a see-through
    // sleeve shows that radius when it is larger than the usual drawing.
    const r = radiusOf(l.radius);
    const fit = (usual: number) => (r > 0 ? Math.min(usual, r) : usual);
    if (r > (l.kind === 'actuator' ? barR * 1.85 : barR * 0.55)) {
      // one round bar between the two ends, at the radius the clearance check uses
      const color = l.kind === 'actuator' ? palette.accent : palette.muted;
      const bar = mesh(geo.cyl, sheath(color));
      const capA = mesh(geo.sphere, sheath(color));
      const capB = mesh(geo.sphere, sheath(color));
      capA.scale.setScalar(r);
      capB.scale.setScalar(r);
      root.add(bar, capA, capB);
      const a = new THREE.Vector3();
      const b = new THREE.Vector3();
      updaters.push(() => {
        frames.world(l.bodyA, pa, a);
        frames.world(l.bodyB, pb, b);
        placeBar(bar, a, b, r);
        capA.position.copy(a);
        capB.position.copy(b);
      });
    }
    if (l.kind === 'actuator') {
      const L0 = Math.hypot(pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]);
      const barrelLen = 0.55 * L0;
      const barrel = mesh(geo.cyl, solid(palette.accent));
      const rod = mesh(geo.cyl, solid(palette.accent));
      const collar = mesh(geo.cyl, solid(palette.accent));
      root.add(barrel, rod, collar);
      const a = new THREE.Vector3();
      const b = new THREE.Vector3();
      const e = new THREE.Vector3();
      updaters.push(() => {
        frames.world(l.bodyA, pa, a);
        frames.world(l.bodyB, pb, b);
        const L = a.distanceTo(b);
        if (!(L > 1e-9)) {
          barrel.visible = rod.visible = collar.visible = false;
          return;
        }
        const dir = tmpB.subVectors(b, a).multiplyScalar(1 / L);
        const bl = Math.min(barrelLen, L);
        e.copy(a).addScaledVector(dir, bl);
        placeBar(barrel, a, e, fit(barR * 1.55));
        // the rod always starts inside the barrel, so it visibly slides out as the length grows
        e.copy(a).addScaledVector(dir, Math.min(bl * 0.7, L));
        placeBar(rod, e, b, fit(barR * 0.7) * (r > 0 && r < barR * 1.55 ? 0.6 : 1));
        const c0 = tmpA.copy(a).addScaledVector(dir, Math.max(0, bl - 0.025 * d));
        e.copy(a).addScaledVector(dir, bl);
        placeBar(collar, c0, e, fit(barR * 1.85));
      });
    } else {
      const rod = mesh(geo.cyl, solid(palette.muted));
      root.add(rod);
      const a = new THREE.Vector3();
      const b = new THREE.Vector3();
      updaters.push(() => placeBar(rod, frames.world(l.bodyA, pa, a), frames.world(l.bodyB, pb, b), fit(barR * 0.55)));
    }
  }

  // ---- loads ---------------------------------------------------------------------
  {
    const mags = model.loads.map((l) => (finite3(l.force) ? Math.hypot(...l.force) : 0));
    const fmax = Math.max(0, ...mags);
    model.loads.forEach((l, i) => {
      const p = posOf.get(l.point);
      if (!p || !(mags[i] > 0)) return;
      const len = Math.min(0.18 * d, Math.max(0.06 * d, (mags[i] / (fmax || 1)) * 0.18 * d));
      const head = Math.min(0.035 * d, len * 0.45);
      const arrow = new THREE.Group();
      const shaft = mesh(geo.cyl, solid(palette.load));
      shaft.scale.set(barR * 0.45, len - head, barR * 0.45);
      shaft.position.y = -head - (len - head) / 2;
      const cone = mesh(geo.cone, solid(palette.load));
      cone.scale.set(0.011 * d, head, 0.011 * d);
      cone.position.y = -head / 2 - pointR * 0.6;
      shaft.position.y -= pointR * 0.6;
      arrow.add(shaft, cone);
      arrow.quaternion.setFromUnitVectors(UP, unit(l.force));
      const bodyG = frames.group(l.body);
      if (l.follow && bodyG) {
        arrow.position.set(p[0], p[1], p[2]);
        bodyG.add(arrow);
      } else {
        root.add(arrow);
        const body = bodyG ? l.body : GROUND;
        updaters.push(() => frames.world(body, p, arrow.position));
      }
    });
  }

  // ---- closest pair of parts ----------------------------------------------------------
  // A thin line between the nearest points of the two closest parts, drawn over everything.
  let gap: MechanismView['gap'] = null;
  let gapPair: { a: string; b: string } | null = null;
  if (result && result.clearance.length > 0) {
    const arr = new Float32Array(6);
    const lg = track(new THREE.BufferGeometry());
    const attr = new THREE.BufferAttribute(arr, 3);
    attr.setUsage(THREE.DynamicDrawUsage);
    lg.setAttribute('position', attr);
    const over = (color: string) => {
      const key = `o|${color}`;
      let m = matCache.get(key);
      if (!m) {
        m = track(new THREE.MeshBasicMaterial({ color: new THREE.Color(color), depthTest: false, transparent: true }));
        matCache.set(key, m);
      }
      return m;
    };
    const lineOf = (color: string) => {
      const key = `ol|${color}`;
      let m = matCache.get(key);
      if (!m) {
        m = track(new THREE.LineBasicMaterial({ color: new THREE.Color(color), depthTest: false, transparent: true }));
        matCache.set(key, m);
      }
      return m as THREE.LineBasicMaterial;
    };
    const line = new THREE.Line(lg, lineOf(palette.ink));
    line.frustumCulled = false;
    line.renderOrder = 8;
    const dotA = mesh(geo.sphere, over(palette.ink));
    const dotB = mesh(geo.sphere, over(palette.ink));
    for (const dot of [dotA, dotB]) {
      dot.scale.setScalar(pointR * 0.42);
      dot.renderOrder = 9;
    }
    root.add(line, dotA, dotB);
    const mid = new THREE.Vector3();
    updaters.push((step) => {
      const c = (gapPair ? gapOfPair(model, result, step, gapPair.a, gapPair.b) : null) ?? result.steps[step]?.closest;
      const show = !!c && finite3(c.from) && finite3(c.to) && Number.isFinite(c.clearance);
      line.visible = dotA.visible = dotB.visible = show;
      if (!c || !show) {
        gap = null;
        return;
      }
      const color = c.clearance < 0 ? palette.crit : palette.ink;
      line.material = lineOf(color);
      dotA.material = dotB.material = over(color);
      arr.set([c.from[0], c.from[1], c.from[2], c.to[0], c.to[1], c.to[2]]);
      attr.needsUpdate = true;
      dotA.position.set(c.from[0], c.from[1], c.from[2]);
      dotB.position.set(c.to[0], c.to[1], c.to[2]);
      mid.set((c.from[0] + c.to[0]) / 2, (c.from[1] + c.to[1]) / 2, (c.from[2] + c.to[2]) / 2);
      gap = { pos: mid, clearance: c.clearance };
    });
  }

  // ---- points ----------------------------------------------------------------------
  const points: PickPoint[] = [];
  const pointMeshes = new Map<string, { mesh: THREE.Mesh; base: THREE.Material; attached: boolean }>();
  const looseMat = track(
    new THREE.MeshBasicMaterial({ color: new THREE.Color(palette.muted), wireframe: true, transparent: true, opacity: 0.7 }),
  );
  const looseCore = solid(palette.muted, 0.25);
  for (const pt of model.points) {
    const p = posOf.get(pt.id);
    if (!p) continue;
    const b = owner.get(pt.id) ?? null;
    const g = b ? frames.group(b) : undefined;
    let m: THREE.Mesh;
    if (g && b) {
      m = mesh(geo.sphere, solid(b === GROUND ? palette.ground : colorOf(b)));
      m.scale.setScalar(pointR);
      m.position.set(p[0], p[1], p[2]);
      g.add(m);
    } else {
      m = mesh(geo.sphere, looseMat);
      m.scale.setScalar(pointR * 1.1);
      m.position.set(p[0], p[1], p[2]);
      m.add(mesh(geo.sphere, looseCore));
      root.add(m);
    }
    m.renderOrder = 2;
    pointMeshes.set(pt.id, { mesh: m, base: m.material as THREE.Material, attached: !!g });
    points.push({ id: pt.id, name: nameOf.get(pt.id) ?? pt.id, mesh: m });
  }

  // selection halo: a camera-facing ring
  const haloTex = (() => {
    const c = document.createElement('canvas');
    c.width = c.height = 128;
    const ctx = c.getContext('2d');
    if (ctx) {
      ctx.strokeStyle = '#ffffff';
      ctx.lineWidth = 10;
      ctx.beginPath();
      ctx.arc(64, 64, 52, 0, Math.PI * 2);
      ctx.stroke();
    }
    const t = track(new THREE.CanvasTexture(c));
    t.colorSpace = THREE.SRGBColorSpace;
    return t;
  })();
  const halo = new THREE.Sprite(
    track(
      new THREE.SpriteMaterial({ map: haloTex, color: new THREE.Color(palette.accent), depthTest: false, transparent: true }),
    ),
  );
  halo.renderOrder = 10;
  halo.visible = false;
  root.add(halo);
  const accentMat = solid(palette.accent);

  // ---- variable ranges ----------------------------------------------------------------
  {
    const byPoint = new Map<string, DesignVar[]>();
    for (const v of input.variables) {
      if (!v || !posOf.has(v.point) || ![0, 1, 2].includes(v.axis)) continue;
      if (!Number.isFinite(v.min) || !Number.isFinite(v.max)) continue;
      const list = byPoint.get(v.point) ?? [];
      list.push(v);
      byPoint.set(v.point, list);
    }
    for (const [pid, vars] of byPoint) {
      const p = posOf.get(pid)!;
      const lo: Vec3 = [p[0], p[1], p[2]];
      const hi: Vec3 = [p[0], p[1], p[2]];
      for (const v of vars) {
        lo[v.axis] = Math.min(v.min, v.max);
        hi[v.axis] = Math.max(v.min, v.max);
      }
      const c = (i: number): Vec3 => [i & 1 ? hi[0] : lo[0], i & 2 ? hi[1] : lo[1], i & 4 ? hi[2] : lo[2]];
      const verts: number[] = [];
      for (let i = 0; i < 8; i++)
        for (const bit of [1, 2, 4])
          if (!(i & bit)) {
            const a = c(i);
            const b = c(i | bit);
            if (a[0] !== b[0] || a[1] !== b[1] || a[2] !== b[2]) verts.push(...a, ...b);
          }
      if (!verts.length) continue;
      const lg = track(new THREE.BufferGeometry());
      lg.setAttribute('position', new THREE.Float32BufferAttribute(verts, 3));
      const segs = new THREE.LineSegments(lg, lineMat(palette.accent, 0.55));
      // translucent fill for flat ranges reads better than lines alone
      const fill = mesh(geo.box, track(new THREE.MeshBasicMaterial({
        color: new THREE.Color(palette.accent),
        transparent: true,
        opacity: 0.06,
        depthWrite: false,
      })));
      fill.scale.set(Math.max(hi[0] - lo[0], 1e-6), Math.max(hi[1] - lo[1], 1e-6), Math.max(hi[2] - lo[2], 1e-6));
      fill.position.set((hi[0] + lo[0]) / 2, (hi[1] + lo[1]) / 2, (hi[2] + lo[2]) / 2);
      const b = owner.get(pid);
      const g = (b && frames.group(b)) || root;
      g.add(segs, fill);
    }
  }

  // ---- motion traces -------------------------------------------------------------------
  if (result) {
    for (const [pid, p] of posOf) {
      const b = owner.get(pid);
      if (!b || b === GROUND) continue;
      const verts: number[] = [];
      let maxDev = 0;
      const first = new THREE.Vector3();
      const v = new THREE.Vector3();
      for (let s = 0; s < result.steps.length; s++) {
        if (!result.steps[s].ok || !frames.matrixAt(b, s, mTmp)) continue;
        v.set(p[0], p[1], p[2]).applyMatrix4(mTmp);
        if (!Number.isFinite(v.x + v.y + v.z)) continue;
        if (verts.length === 0) first.copy(v);
        else maxDev = Math.max(maxDev, v.distanceTo(first));
        verts.push(v.x, v.y, v.z);
      }
      if (verts.length < 6 || maxDev < 0.005 * d) continue;
      const lg = track(new THREE.BufferGeometry());
      lg.setAttribute('position', new THREE.Float32BufferAttribute(verts, 3));
      root.add(new THREE.Line(lg, lineMat(colorOf(b), 0.4)));
    }
  }

  // ---- compare ghost ---------------------------------------------------------------------
  let ghostFrames: Frames | null = null;
  if (input.compare && input.compare.model) {
    const cm = input.compare.model;
    const cres = hasSteps(input.compare.result) ? input.compare.result : null;
    const ghostRoot = new THREE.Group();
    ghostRoot.name = 'ghost';
    root.add(ghostRoot);
    const gf = new Frames(cm, cres, ghostRoot);
    ghostFrames = gf;
    const cpos = new Map<string, Vec3>();
    for (const p of cm.points) if (finite3(p.pos)) cpos.set(p.id, [p.pos[0], p.pos[1], p.pos[2]]);
    const cOwned = displayBodies(cm);
    const gm = lineMat(palette.muted, 0.38);
    const pm = track(
      new THREE.PointsMaterial({ color: new THREE.Color(palette.muted), size: 6, sizeAttenuation: false, transparent: true, opacity: 0.6, depthWrite: false }),
    );
    for (const b of cm.bodies) {
      const g = gf.group(b.id);
      if (!g) continue;
      const ids = cOwned.owned.get(b.id) ?? [];
      const ps = ids.map((id) => cpos.get(id)).filter((p): p is Vec3 => !!p);
      if (b.id !== GROUND) {
        // the same outline as the live drawing: without the centre of mass, with the extra outline points
        const sk = skeleton(
          outlinePoints(cm, b.id).map((id) => cpos.get(id)).filter((p): p is Vec3 => !!p),
          d * 1e-6,
        );
        const verts: number[] = [];
        for (const [i, j] of sk.edges) verts.push(...sk.pts[i], ...sk.pts[j]);
        if (verts.length) {
          const lg = track(new THREE.BufferGeometry());
          lg.setAttribute('position', new THREE.Float32BufferAttribute(verts, 3));
          g.add(new THREE.LineSegments(lg, gm));
        }
      }
      if (ps.length) {
        const pg = track(new THREE.BufferGeometry());
        pg.setAttribute('position', new THREE.Float32BufferAttribute(ps.flat(), 3));
        g.add(new THREE.Points(pg, pm));
      }
    }
    const links = cm.links.filter((l) => cpos.has(l.pointA) && cpos.has(l.pointB));
    if (links.length) {
      const arr = new Float32Array(links.length * 6);
      const lg = track(new THREE.BufferGeometry());
      const attr = new THREE.BufferAttribute(arr, 3);
      attr.setUsage(THREE.DynamicDrawUsage);
      lg.setAttribute('position', attr);
      const segs = new THREE.LineSegments(lg, gm);
      segs.frustumCulled = false;
      ghostRoot.add(segs);
      updaters.push(() => {
        links.forEach((l, i) => {
          gf.world(l.bodyA, cpos.get(l.pointA)!, tmpA);
          gf.world(l.bodyB, cpos.get(l.pointB)!, tmpB);
          arr.set([tmpA.x, tmpA.y, tmpA.z, tmpB.x, tmpB.y, tmpB.z], i * 6);
        });
        attr.needsUpdate = true;
      });
    }
  }

  let selected: string | null = null;
  let hovered: string | null = null;
  const applyHighlight = () => {
    for (const [id, pm] of pointMeshes) {
      const sel = id === selected;
      const hov = id === hovered;
      const base = pm.attached ? pointR : pointR * 1.1;
      pm.mesh.material = sel && pm.attached ? accentMat : pm.base;
      pm.mesh.scale.setScalar(base * (sel ? 1.45 : hov ? 1.25 : 1));
    }
    const s = selected ? pointMeshes.get(selected) : undefined;
    halo.visible = !!s;
    if (s) halo.scale.setScalar(pointR * 5.2);
  };
  const updateHalo = () => {
    const s = selected ? pointMeshes.get(selected) : undefined;
    if (!s) return;
    s.mesh.updateWorldMatrix(true, false);
    s.mesh.getWorldPosition(halo.position);
  };

  let shown = -1;
  const setStep = (step: number) => {
    shown = step;
    frames.setStep(step);
    ghostFrames?.setStep(step);
    for (const u of updaters) u(step);
    updateHalo();
  };
  setStep(result ? 0 : -1);

  return {
    root,
    points,
    axisLabels,
    get gap() {
      return gap;
    },
    bounds,
    diag: d,
    setStep,
    bodyMatrix: (body, out) => frames.matrixAt(body, shown, out),
    pointRadius: pointR,
    setGapPair(pair) {
      gapPair = pair;
    },
    setHighlight(sel, hov) {
      selected = sel;
      hovered = hov;
      applyHighlight();
      updateHalo();
    },
    dispose() {
      root.removeFromParent();
      for (const x of disposables) x.dispose();
      disposables.clear();
    },
  };
}
