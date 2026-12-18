// Tests of the MJCF and URDF export. Without MuJoCo these check structure, numbers worked out by
// hand, determinism, notes and robustness. With EXPORT_DIR set, the files and the app's reference
// results are written there for tools/check_export.py, which checks them in MuJoCo.
import { describe, expect, it } from 'vitest';
import { exportMap, fmt, toMJCF, toURDF } from '../src/core/export';
import { PRESETS } from '../src/core/presets';
import { pointAt, runSweep } from '../src/core/solver';
import { GROUND, type Joint, type Link, type Model, type Point, type Vec3 } from '../src/core/types';

// ---------------------------------------------------------------------------
// A minimal XML parser: enough to prove the files are well formed and to count elements.

interface El {
  tag: string;
  attrs: Record<string, string>;
  children: El[];
}

function parseXml(text: string): El {
  let i = 0;
  const fail = (msg: string): never => {
    throw new Error(`XML error at ${i}: ${msg}: ${JSON.stringify(text.slice(Math.max(0, i - 40), i + 40))}`);
  };
  const decode = (s: string): string => {
    if (/&(?!(amp|lt|gt|quot|apos);)/.test(s)) fail(`bad entity in ${s}`);
    if (/[<]/.test(s)) fail('< inside a value');
    return s.replace(/&lt;/g, '<').replace(/&gt;/g, '>').replace(/&quot;/g, '"').replace(/&apos;/g, "'").replace(/&amp;/g, '&');
  };
  const root: El = { tag: '#document', attrs: {}, children: [] };
  const stack: El[] = [root];
  const nameRe = /^[A-Za-z_][A-Za-z0-9_.:-]*/;
  while (i < text.length) {
    if (text.startsWith('<?', i)) {
      const e = text.indexOf('?>', i);
      if (e < 0) fail('open declaration');
      i = e + 2;
    } else if (text.startsWith('<!--', i)) {
      const e = text.indexOf('-->', i + 4);
      if (e < 0) fail('open comment');
      const body = text.slice(i + 4, e);
      if (body.includes('--') || body.endsWith('-')) fail('"--" inside a comment');
      i = e + 3;
    } else if (text.startsWith('</', i)) {
      const m = nameRe.exec(text.slice(i + 2));
      if (!m) fail('bad closing tag');
      const name = (m as RegExpExecArray)[0];
      i += 2 + name.length;
      while (/\s/.test(text[i])) i++;
      if (text[i] !== '>') fail('closing tag not closed');
      i++;
      const top = stack.pop();
      if (!top || top.tag !== name) fail(`</${name}> does not match <${top?.tag}>`);
    } else if (text[i] === '<') {
      i++;
      const m = nameRe.exec(text.slice(i));
      if (!m) fail('bad tag name');
      const el: El = { tag: (m as RegExpExecArray)[0], attrs: {}, children: [] };
      i += el.tag.length;
      for (;;) {
        const ws = /^\s*/.exec(text.slice(i)) as RegExpExecArray;
        i += ws[0].length;
        if (text.startsWith('/>', i)) {
          i += 2;
          stack[stack.length - 1].children.push(el);
          break;
        }
        if (text[i] === '>') {
          i++;
          stack[stack.length - 1].children.push(el);
          stack.push(el);
          break;
        }
        if (ws[0].length === 0) fail('attributes not separated');
        const an = nameRe.exec(text.slice(i));
        if (!an) fail('bad attribute name');
        const a = (an as RegExpExecArray)[0];
        i += a.length;
        if (text[i] !== '=' || (text[i + 1] !== '"' && text[i + 1] !== "'")) fail('attribute without a quoted value');
        const q = text[i + 1];
        const e = text.indexOf(q, i + 2);
        if (e < 0) fail('open attribute value');
        if (a in el.attrs) fail(`attribute ${a} repeated`);
        el.attrs[a] = decode(text.slice(i + 2, e));
        i = e + 1;
      }
    } else {
      const e = text.indexOf('<', i);
      const t = text.slice(i, e < 0 ? text.length : e);
      if (t.trim() && stack.length === 1) fail('text outside the root');
      decode(t);
      i = e < 0 ? text.length : e;
    }
  }
  if (stack.length !== 1) fail(`unclosed <${stack[stack.length - 1].tag}>`);
  const roots = root.children;
  if (roots.length !== 1) fail('not exactly one root element');
  return roots[0];
}

const all = (el: El, tag: string): El[] => {
  const out: El[] = [];
  const walk = (e: El) => {
    if (e.tag === tag) out.push(e);
    e.children.forEach(walk);
  };
  walk(el);
  return out;
};
const nums = (s: string | undefined): number[] => (s ?? '').trim().split(/\s+/).filter(Boolean).map(Number);

// ---------------------------------------------------------------------------
// Test mechanisms covering every joint type, rods, loops closed at a hinge, a ball joint and a
// slider, a free body, stops, motors and bodies without a centre of mass.

const ground = { id: GROUND, name: 'Ground', mass: 0 };
const P = (id: string, x: number, y: number, z: number, name = id): Point => ({ id, name, pos: [x, y, z] });
const J = (id: string, type: Joint['type'], bodyA: string, bodyB: string, point: string, axis: Vec3, extra: Partial<Joint> = {}): Joint => ({
  id,
  name: id,
  type,
  bodyA,
  bodyB,
  point,
  axis,
  ...extra,
});
const L = (id: string, kind: Link['kind'], bodyA: string, pointA: string, bodyB: string, pointB: string, extra: Partial<Link> = {}): Link => ({
  id,
  name: id,
  kind,
  bodyA,
  pointA,
  bodyB,
  pointB,
  ...extra,
});
const noOpt = (metric: string): Model['optimization'] => ({ variables: [], objective: { metric, aggregate: 'peak', goal: 'min' }, constraints: [] });

/** Planar four-bar of hinges: motor crank with stops, the loop closes at a hinge; bodies without a centre of mass. */
function fourBar(): Model {
  const y: Vec3 = [0, 1, 0];
  return {
    name: 'Four-bar of hinges',
    points: [P('O', 0, 0, 0), P('A', 30, 0, 50), P('B', 200, 0, 120), P('Q', 180, 0, 0), P('Cp', 110, 0, 110), P('RC', 190, 0, 60)],
    bodies: [ground, { id: 'crank', name: 'Crank', mass: 0.5 }, { id: 'coupler', name: 'Coupler', mass: 1 }, { id: 'rocker', name: 'Rocker', mass: 0.8, com: 'RC' }],
    joints: [
      J('jO', 'revolute', GROUND, 'crank', 'O', y, { motor: true, limits: { min: -90, max: 90 } }),
      J('jA', 'revolute', 'crank', 'coupler', 'A', y),
      J('jB', 'revolute', 'coupler', 'rocker', 'B', y),
      J('jQ', 'revolute', GROUND, 'rocker', 'Q', y),
    ],
    links: [],
    loads: [{ id: 'push', name: 'Push', body: 'coupler', point: 'Cp', force: [20, 0, -40] }],
    gravity: [0, 0, -9.81],
    sweep: { driver: { kind: 'joint', id: 'jO' }, from: 0, to: 40, steps: 10 },
    optimization: noOpt('motor:jO'),
  };
}

/** Spatial crank and rocker with a ball-ended coupler body: one ball joint in the tree, the loop closes at the other. */
function ballLoop(): Model {
  return {
    name: 'Spatial loop with ball joints',
    points: [P('O', 0, 0, 0), P('A', 40, 0, 0), P('Q', 0, 150, 30), P('B', 0, 150, 110), P('E', 0, 150, 160), P('RC', 0, 150, 80)],
    bodies: [ground, { id: 'crank', name: 'Crank', mass: 0.3 }, { id: 'coupler', name: 'Coupler', mass: 0.6 }, { id: 'rocker', name: 'Rocker', mass: 0.4, com: 'RC' }],
    joints: [
      J('jO', 'revolute', GROUND, 'crank', 'O', [0, 0, 1], { motor: true }),
      J('jQ', 'revolute', GROUND, 'rocker', 'Q', [1, 0, 0]),
      J('bA', 'spherical', 'crank', 'coupler', 'A', [0, 0, 1]),
      J('bB', 'spherical', 'coupler', 'rocker', 'B', [0, 0, 1]),
    ],
    links: [],
    loads: [{ id: 'out', name: 'Output', body: 'rocker', point: 'E', force: [0, 30, 0] }],
    gravity: [0, 0, -9.81],
    sweep: { driver: { kind: 'joint', id: 'jO' }, from: 0, to: 60, steps: 12 },
    optimization: noOpt('motor:jO'),
  };
}

/** Slider-crank with a push rod, a slider with stops, a weight welded to the slider. */
function sliderCrank(): Model {
  return {
    name: 'Slider crank with welded weight',
    points: [P('O', 0, 0, 0), P('A', 40, 0, 30), P('S', 200, 0, 0), P('W', 200, 0, 20), P('WC', 210, 0, 30)],
    bodies: [ground, { id: 'crank', name: 'Crank', mass: 0 }, { id: 'slider', name: 'Slider', mass: 0.5 }, { id: 'weight', name: 'Weight', mass: 2, com: 'WC' }],
    joints: [
      J('jO', 'revolute', GROUND, 'crank', 'O', [0, 1, 0], { motor: true }),
      J('jS', 'prismatic', GROUND, 'slider', 'S', [1, 0, 0], { limits: { min: -80, max: 80 } }),
      J('jW', 'fixed', 'slider', 'weight', 'W', [0, 0, 1]),
    ],
    links: [L('rod', 'rod', 'crank', 'A', 'slider', 'S')],
    loads: [{ id: 'f', name: 'Slider load', body: 'slider', point: 'S', force: [-50, 0, 0] }],
    gravity: [0, 0, -9.81],
    sweep: { driver: { kind: 'joint', id: 'jO' }, from: 0, to: 60, steps: 12 },
    optimization: noOpt('motor:jO'),
  };
}

/** A sleeve on a slide-and-turn joint lifted by an actuator with length stops, kept from turning by a rod; a cap welded on top. */
function sleeveLift(): Model {
  return {
    name: 'Sleeve on a slide-and-turn joint',
    points: [
      P('C0', 0, 0, 0), P('T', 0, 0, 100), P('R', 80, 0, 100), P('G2', 80, 150, 100), P('L0', 0, -60, -150), P('L1', 0, -60, 50),
      P('SC', 20, 0, 60), P('CC', 0, 0, 120), P('CT', 0, 0, 160),
    ],
    bodies: [
      ground,
      { id: 'sleeve', name: 'Sleeve', mass: 3, com: 'SC', radius: 8, shape: ['C0', 'T'] },
      { id: 'cap', name: 'Cap', mass: 1, com: 'CC', radius: 10, shape: ['CT'] },
    ],
    joints: [J('jC', 'cylindrical', GROUND, 'sleeve', 'C0', [0, 0, 1]), J('jW', 'fixed', 'sleeve', 'cap', 'T', [0, 0, 1])],
    links: [L('lift', 'actuator', GROUND, 'L0', 'sleeve', 'L1', { minLength: 150, maxLength: 260 }), L('stay', 'rod', 'sleeve', 'R', GROUND, 'G2')],
    loads: [{ id: 'top', name: 'Top load', body: 'cap', point: 'CT', force: [10, 5, -60] }],
    gravity: [0, 0, -9.81],
    sweep: { driver: { kind: 'link', id: 'lift' }, from: -20, to: 20, steps: 8 },
    optimization: noOpt('link:lift'),
  };
}

/** A wedge: three sliders in a loop, so the loop can only close at a slider (helper body). */
function wedge(): Model {
  const s = Math.SQRT1_2;
  return {
    name: 'Wedge of three sliders',
    points: [P('PA', 0, 0, 0), P('PAB', 50, 0, 50), P('PBG', 50, 0, 80), P('TOP', 50, 0, 100)],
    bodies: [ground, { id: 'a', name: 'Wedge', mass: 0 }, { id: 'b', name: 'Lifter', mass: 0 }],
    joints: [
      J('jA', 'prismatic', GROUND, 'a', 'PA', [1, 0, 0], { motor: true, limits: { min: -10, max: 40 } }),
      J('jAB', 'prismatic', 'a', 'b', 'PAB', [-s, 0, s]),
      J('jBG', 'prismatic', 'b', GROUND, 'PBG', [0, 0, 1]),
    ],
    links: [],
    loads: [{ id: 'w', name: 'Weight on lifter', body: 'b', point: 'TOP', force: [0, 0, -100] }],
    gravity: [0, 0, 0],
    sweep: { driver: { kind: 'joint', id: 'jA' }, from: 0, to: 20, steps: 8 },
    optimization: noOpt('motor:jA'),
  };
}

/** A platform on six actuators (free body) carrying a hinged flap that a rod holds. */
function floatingFlap(): Model {
  const deg = Math.PI / 180;
  const baseAngles = [-15, 15, 105, 135, 225, 255];
  const topAngles = [-45, 45, 75, 165, 195, 285];
  const r = (v: number) => Math.round(v * 1000) / 1000;
  const points: Point[] = [];
  const links: Link[] = [];
  for (let i = 0; i < 6; i++) {
    points.push(P(`B${i}`, r(300 * Math.cos(baseAngles[i] * deg)), r(300 * Math.sin(baseAngles[i] * deg)), 0));
    points.push(P(`T${i}`, r(180 * Math.cos(topAngles[i] * deg)), r(180 * Math.sin(topAngles[i] * deg)), 400));
    links.push(L(`leg${i}`, 'actuator', GROUND, `B${i}`, 'plat', `T${i}`));
  }
  points.push(P('COM', 10, -5, 420), P('H', 100, 0, 410), P('FT', 250, 0, 410), P('FG', 250, 0, 0));
  links.push(L('hold', 'rod', GROUND, 'FG', 'flap', 'FT'));
  return {
    name: 'Floating platform with flap',
    points,
    bodies: [ground, { id: 'plat', name: 'Platform', mass: 12, com: 'COM' }, { id: 'flap', name: 'Flap', mass: 2 }],
    joints: [J('jH', 'revolute', 'plat', 'flap', 'H', [0, 1, 0])],
    links,
    loads: [{ id: 'tool', name: 'Tool', body: 'plat', point: 'COM', force: [30, 20, -100], follow: true }],
    gravity: [0, 0, -9.81],
    sweep: { driver: { kind: 'link', id: 'leg0' }, from: -20, to: 20, steps: 8 },
    optimization: noOpt('link:leg0'),
  };
}

const EXTRA: { id: string; make: () => Model }[] = [
  { id: 'fourbar', make: fourBar },
  { id: 'ballloop', make: ballLoop },
  { id: 'slidercrank', make: sliderCrank },
  { id: 'sleeve', make: sleeveLift },
  { id: 'wedge', make: wedge },
  { id: 'floating', make: floatingFlap },
];

/** One hinge, numbers checked by hand. */
function handModel(): Model {
  return {
    name: 'Hand <check> & "test"',
    points: [P('P', 100, 0, 50, 'Pivot'), P('T', 500, 0, 50, 'Tip'), P('C', 300, 0, 50, 'Centre')],
    bodies: [ground, { id: 'arm', name: 'Arm', mass: 2, com: 'C' }],
    joints: [J('j', 'revolute', GROUND, 'arm', 'P', [0, 0, 2], { limits: { min: -30, max: 45 } })],
    links: [],
    loads: [{ id: 'ld', name: 'Tip load', body: 'arm', point: 'T', force: [0, 10, 0] }],
    gravity: [0, 0, -9.81],
    sweep: { driver: { kind: 'joint', id: 'j' }, from: 0, to: 30, steps: 4 },
    optimization: noOpt('reaction:j'),
  };
}

const env = (globalThis as unknown as { process?: { env: Record<string, string | undefined> } }).process?.env ?? {};

// ---------------------------------------------------------------------------

describe('fmt', () => {
  it('prints 8 significant digits without exponents', () => {
    expect(fmt(0)).toBe('0');
    expect(fmt(-0)).toBe('0');
    expect(fmt(0.1)).toBe('0.1');
    expect(fmt(1 / 3)).toBe('0.33333333');
    expect(fmt(-1234.56789)).toBe('-1234.5679');
    expect(fmt(1e-9)).toBe('0.000000001');
    expect(fmt(2.5e-7)).toBe('0.00000025');
    expect(fmt(123456789)).toBe('123456789');
    expect(fmt(1e-25)).toBe('0');
    expect(fmt(-1e-13)).toBe('-0.0000000000001');
  });
});

describe('MJCF of a hand-checked hinge', () => {
  const m = handModel();
  const { text, notes } = toMJCF(m);
  const root = parseXml(text);
  it('has the expected numbers', () => {
    expect(root.tag).toBe('mujoco');
    expect(all(root, 'compiler')[0].attrs.angle).toBe('radian');
    expect(nums(all(root, 'option')[0].attrs.gravity)).toEqual([0, 0, -9.81]);
    const body = all(root, 'body');
    expect(body.length).toBe(1);
    expect(body[0].attrs.name).toBe('Arm');
    expect(nums(body[0].attrs.pos)).toEqual([0.1, 0, 0.05]); // frame at the hinge point, metres
    const joint = all(root, 'joint')[0];
    expect(joint.attrs.type).toBe('hinge');
    expect(nums(joint.attrs.axis)).toEqual([0, 0, 1]); // normalised
    const range = nums(joint.attrs.range);
    expect(range[0]).toBeCloseTo((-30 * Math.PI) / 180, 7);
    expect(range[1]).toBeCloseTo((45 * Math.PI) / 180, 7);
    const inertial = all(root, 'inertial')[0];
    expect(Number(inertial.attrs.mass)).toBe(2);
    expect(nums(inertial.attrs.pos)).toEqual([0.2, 0, 0]);
    // One bar from pivot to tip, 0.4 m: m L^2 / 12 across it, nothing along it, plus the bar thickness
    // (display radius 0.005 x model size 400 mm = 2 mm): m r^2 / 2 = 4e-6 on every axis.
    const I = nums(inertial.attrs.fullinertia);
    expect(I[0]).toBeCloseTo(4e-6, 12);
    expect(I[1]).toBeCloseTo((2 * 0.4 * 0.4) / 12 + 4e-6, 9);
    expect(I[2]).toBeCloseTo((2 * 0.4 * 0.4) / 12 + 4e-6, 9);
    expect(I.slice(3)).toEqual([0, 0, 0]);
    const sites = Object.fromEntries(all(root, 'site').map((s) => [s.attrs.name, nums(s.attrs.pos)]));
    expect(sites['Arm__Tip']).toEqual([0.4, 0, 0]);
    expect(sites['Arm__Centre']).toEqual([0.2, 0, 0]);
    expect(sites['world__Pivot']).toEqual([0.1, 0, 0.05]);
    expect(sites['Arm__Pivot']).toEqual([0, 0, 0]);
    const numeric = all(root, 'numeric');
    expect(numeric.length).toBe(1);
    expect(nums(numeric[0].attrs.data)).toEqual([0, 10, 0, 0]);
    expect(sites[numeric[0].attrs.name]).toEqual([0.4, 0, 0]); // a site of the same name as the load
    expect(nums(all(root, 'key')[0].attrs.qpos)).toEqual([0]);
    expect(root.attrs.model).toBe('Hand_check_test');
    expect(notes.some((n) => /xfrc_applied/.test(n))).toBe(true);
  });
  it('URDF has the same tree and numbers', () => {
    const u = parseXml(toURDF(m).text);
    expect(u.tag).toBe('robot');
    expect(all(u, 'link').map((l) => l.attrs.name)).toEqual(['world', 'Arm']);
    const j = all(u, 'joint')[0];
    expect(j.attrs.type).toBe('revolute');
    const ch = (tag: string) => j.children.find((c) => c.tag === tag) as El;
    expect(nums(ch('origin').attrs.xyz)).toEqual([0.1, 0, 0.05]);
    expect(nums(ch('axis').attrs.xyz)).toEqual([0, 0, 1]);
    expect(Number(ch('limit').attrs.lower)).toBeCloseTo(-Math.PI / 6, 7);
    const inertia = all(u, 'inertia')[0].attrs;
    expect(Number(inertia.iyy)).toBeCloseTo((2 * 0.4 * 0.4) / 12 + 4e-6, 9);
    expect(Number(all(u, 'mass')[0].attrs.value)).toBe(2);
  });
});

describe('MJCF structure', () => {
  it('four-bar: tree of three hinges, loop closed at the last hinge by two point constraints', () => {
    const { text, notes } = toMJCF(fourBar());
    const r = parseXml(text);
    expect(all(r, 'body').map((b) => b.attrs.name)).toEqual(['Crank', 'Coupler', 'Rocker']);
    expect(all(r, 'joint').map((j) => j.attrs.name)).toEqual(['jO', 'jA', 'jB']);
    expect(all(r, 'connect').length).toBe(2);
    expect(all(r, 'motor').map((a) => a.attrs.joint)).toEqual(['jO']);
    expect(nums(all(r, 'joint')[0].attrs.range).length).toBe(2);
    expect(notes.some((n) => /hinge "jQ"/.test(n) && /two points on the hinge axis/.test(n))).toBe(true);
    expect(notes.some((n) => /inertia/i.test(n))).toBe(true);
    // every body has a mass and an inertia
    expect(all(r, 'inertial').length).toBe(3);
  });
  it('ball loop: one ball joint in the tree, the other a point constraint', () => {
    const r = parseXml(toMJCF(ballLoop()).text);
    expect(all(r, 'joint').filter((j) => j.attrs.type === 'ball').length).toBe(1);
    expect(all(r, 'connect').map((c) => c.attrs.name)).toEqual(['bB']);
  });
  it('slider crank: rod as tendon with a length constraint, weight welded inside the tree', () => {
    const r = parseXml(toMJCF(sliderCrank()).text);
    expect(all(r, 'spatial').length).toBe(1);
    expect(all(r, 'tendon').filter((t) => t.attrs.tendon1).length).toBe(1);
    const weight = all(r, 'body').find((b) => b.attrs.name === 'Weight') as El;
    expect(weight.children.some((c) => c.tag === 'joint')).toBe(false);
    const slide = all(r, 'joint').find((j) => j.attrs.type === 'slide') as El;
    expect(nums(slide.attrs.range)).toEqual([-0.08, 0.08]);
    expect(all(r, 'weld').length).toBe(0);
  });
  it('sleeve: slide and hinge on one axis, actuator tendon with a length range, collisions only between parts with a radius', () => {
    const { text, notes } = toMJCF(sleeveLift());
    const r = parseXml(text);
    const sleeve = all(r, 'body').find((b) => b.attrs.name === 'Sleeve') as El;
    expect(sleeve.children.filter((c) => c.tag === 'joint').map((c) => c.attrs.type)).toEqual(['slide', 'hinge']);
    const lift = all(r, 'spatial').find((s) => s.attrs.name === 'lift') as El;
    expect(nums(lift.attrs.range)).toEqual([0.15, 0.26]);
    expect(all(r, 'motor').map((a) => a.attrs.tendon)).toEqual(['lift']);
    expect(all(r, 'exclude').map((e) => [e.attrs.body1, e.attrs.body2])).toEqual([['Cap', 'Sleeve']]);
    expect(all(r, 'geom').filter((g) => g.attrs.contype === '1').length).toBeGreaterThan(0);
    expect(notes.some((n) => /pushing|pushes/.test(n))).toBe(true);
  });
  it('wedge: the loop closes at a slider through a helper body welded to the lifter', () => {
    const { text, notes } = toMJCF(wedge());
    const r = parseXml(text);
    expect(all(r, 'body').map((b) => b.attrs.name)).toEqual(['Wedge', 'Lifter', 'jBG__closure']);
    expect(all(r, 'weld').length).toBe(1);
    expect(notes.some((n) => /helper body/.test(n))).toBe(true);
    expect(notes.some((n) => /stand-in mass/.test(n))).toBe(true);
  });
  it('floating platform: free joint on the platform, the flap hinged to it', () => {
    const { text, notes } = toMJCF(floatingFlap());
    const r = parseXml(text);
    expect(all(r, 'freejoint').length).toBe(1);
    const plat = all(r, 'body')[0];
    expect(plat.attrs.name).toBe('Platform');
    expect(plat.children.some((c) => c.tag === 'body' && c.attrs.name === 'Flap')).toBe(true);
    expect(all(r, 'motor').length).toBe(6);
    expect(nums(all(r, 'key')[0].attrs.qpos).length).toBe(7 + 1);
    expect(notes.some((n) => /free joint/.test(n))).toBe(true);
    expect(notes.some((n) => /turn with their body/.test(n))).toBe(true);
  });
  it('every preset exports and parses, with a site for every point a body carries', () => {
    for (const p of PRESETS) {
      const m = p.make();
      const r = parseXml(toMJCF(m).text);
      parseXml(toURDF(m).text);
      const map = exportMap(m);
      const names = new Set(all(r, 'site').map((s) => s.attrs.name));
      for (const s of Object.keys(map.sites)) expect(names.has(s)).toBe(true);
      expect(all(r, 'body').length).toBe(m.bodies.length - 1);
    }
  });
});

describe('URDF', () => {
  it('lists every loop joint, rod, actuator and load that it cannot hold', () => {
    const m = fourBar();
    const { notes } = toURDF(m);
    expect(notes.some((n) => /"jQ"/.test(n) && /closes a loop/.test(n))).toBe(true);
    expect(notes.some((n) => /Push/.test(n))).toBe(true);
    const ex = PRESETS.find((p) => p.id === 'excavator')?.make() as Model;
    const en = toURDF(ex).notes;
    for (const l of ex.links) expect(en.some((n) => n.includes(`"${l.name}"`))).toBe(true);
  });
  it('writes ball and slide-and-turn joints with helper links, and a floating joint for a free body', () => {
    const b = parseXml(toURDF(ballLoop()).text);
    expect(all(b, 'joint').filter((j) => j.attrs.name.startsWith('bA_')).length).toBe(3);
    const s = parseXml(toURDF(sleeveLift()).text);
    expect(all(s, 'joint').map((j) => j.attrs.type)).toEqual(['prismatic', 'continuous', 'fixed']);
    const f = parseXml(toURDF(floatingFlap()).text);
    expect(all(f, 'joint').map((j) => j.attrs.type)).toEqual(['floating', 'continuous']);
  });
});

describe('determinism and odd models', () => {
  it('gives the same text twice', () => {
    for (const make of [fourBar, floatingFlap, ...PRESETS.map((p) => p.make)]) {
      expect(toMJCF(make()).text).toBe(toMJCF(make()).text);
      expect(toURDF(make()).text).toBe(toURDF(make()).text);
    }
  });
  it('does not crash on odd models and says what it left out', () => {
    const empty: Model = { name: '', points: [], bodies: [], joints: [], links: [], loads: [], gravity: [0, 0, 0], sweep: { driver: { kind: 'joint', id: 'x' }, from: 0, to: 1, steps: 2 }, optimization: noOpt('x') };
    for (const f of [toMJCF, toURDF]) {
      parseXml(f(empty).text);
      expect(f(empty).notes.some((n) => /no Ground/.test(n))).toBe(true);
    }
    const odd: Model = {
      name: 'Odd "model" <&>',
      points: [P('a', 0, 0, 0, 'Point "one" <&>'), P('b', 100, 0, 0, 'Point "one" <&>'), P('c', 0, 100, 0, "it's"), P('d', 50, 50, 0, 'd--x-')],
      bodies: [
        ground,
        { id: 'p', name: 'Part & co', mass: 1 },
        { id: 'q', name: 'Part & co', mass: 0 },
        { id: 'lonely', name: 'No joints', mass: 1, com: 'c' },
        { id: 'p', name: 'Duplicate id', mass: 3 },
        { id: 'r', name: 'With missing com', mass: 1, com: 'nowhere' },
      ],
      joints: [
        J('g', 'revolute', GROUND, GROUND, 'a', [0, 0, 1]),
        J('z', 'revolute', GROUND, 'p', 'a', [0, 0, 0]),
        J('m', 'spherical', 'p', 'q', 'missing', [0, 0, 1]),
        J('k', 'prismatic', 'p', 'q', 'b', [0, 0, 0], { motor: true }),
        J('r1', 'revolute', 'q', 'r', 'd', [1, 0, 0]),
      ],
      links: [L('bad', 'rod', 'p', 'nowhere', 'q', 'b'), L('zero', 'rod', 'p', 'a', 'q', 'a')],
      loads: [{ id: 'l1', name: 'On ground', body: GROUND, point: 'a', force: [1, 0, 0] }, { id: 'l2', name: 'Load "x"', body: 'lonely', point: 'c', force: [0, 0, 1] }],
      gravity: [0, 0, -9.81],
      sweep: { driver: { kind: 'joint', id: 'z' }, from: 0, to: 1, steps: 2 },
      optimization: noOpt('x'),
    };
    const mj = toMJCF(odd);
    const r = parseXml(mj.text);
    const bodyNames = all(r, 'body').map((b) => b.attrs.name);
    expect(new Set(bodyNames).size).toBe(bodyNames.length);
    expect(bodyNames).toContain('Part_co');
    expect(bodyNames).toContain('Part_co_q');
    const siteNames = all(r, 'site').map((s) => s.attrs.name);
    expect(new Set(siteNames).size).toBe(siteNames.length);
    expect(all(r, 'freejoint').length).toBe(1); // "No joints"
    for (const j of all(r, 'joint')) if (j.attrs.axis) expect(nums(j.attrs.axis).some((v) => v !== 0)).toBe(true);
    const n = mj.notes.join('\n');
    expect(n).toMatch(/joins Ground to itself/);
    expect(n).toMatch(/no usable axis/);
    expect(n).toMatch(/no valid point/);
    expect(n).toMatch(/same|repeats|internal id "p"/);
    expect(n).toMatch(/centre of mass point of "With missing com" does not exist/);
    expect(n).toMatch(/"bad".*does not exist/);
    expect(n).toMatch(/"zero" has no length/);
    expect(n).toMatch(/acts on Ground/);
    expect(n).toMatch(/free joint/);
    expect(n).toMatch(/stand-in mass/);
    const u = toURDF(odd);
    parseXml(u.text);
    expect(u.notes.length).toBeGreaterThan(3);
    // a body with mass but no points at all
    const bare: Model = { ...empty, bodies: [ground, { id: 'x', name: 'x', mass: 1 }] };
    parseXml(toMJCF(bare).text);
    parseXml(toURDF(bare).text);
    // a joint on Ground only and nothing else
    const g: Model = { ...empty, points: [P('a', 0, 0, 0)], bodies: [ground], joints: [J('g', 'revolute', GROUND, GROUND, 'a', [0, 0, 1])] };
    expect(toMJCF(g).notes.join(' ')).toMatch(/joins Ground to itself/);
  });
});

// ---------------------------------------------------------------------------
// Files and reference data for tools/check_export.py.

describe('export files for MuJoCo checks', () => {
  it('the test mechanisms run in the app', () => {
    for (const e of EXTRA) {
      const res = runSweep(e.make());
      if (!res.steps.length || !res.steps.every((s) => s.ok)) throw new Error(`${e.id}: ${JSON.stringify(res.issues)} ok=${res.steps.filter((s) => s.ok).length}/${res.steps.length}`);
    }
  });
  it.runIf(!!env.EXPORT_DIR)('writes MJCF, URDF and reference JSON', async () => {
    const dir = env.EXPORT_DIR as string;
    const fsName = 'node:fs';
    const fs = (await import(/* @vite-ignore */ fsName)) as {
      mkdirSync: (p: string, o: { recursive: boolean }) => void;
      writeFileSync: (p: string, d: string) => void;
    };
    fs.mkdirSync(dir, { recursive: true });
    for (const e of [...PRESETS, ...EXTRA, { id: 'hand', make: handModel }]) {
      const model = e.make();
      const res = runSweep(model);
      const map = exportMap(model);
      const okIdx = res.steps.map((s, i) => (s.ok ? i : -1)).filter((i) => i >= 0);
      const pick = [...new Set([0, 1, 2, 3, 4].map((k) => okIdx[Math.round((k * (okIdx.length - 1)) / 4)]))].filter((i) => i !== undefined);
      const steps = pick.map((i) => {
        const st = res.steps[i];
        const points: Record<string, Record<string, Vec3>> = {};
        for (const s of Object.values(map.sites)) {
          if (!s.point) continue;
          (points[s.body] ??= {})[s.point] = s.body === GROUND ? s.pos : pointAt(res, i, s.body, s.pos);
        }
        return { index: i, s: st.s, ok: st.ok, balanced: st.balanced, poses: st.poses, values: st.values, wrenches: st.wrenches, points };
      });
      const mj = toMJCF(model);
      const ur = toURDF(model);
      fs.writeFileSync(`${dir}/${e.id}.xml`, mj.text);
      fs.writeFileSync(`${dir}/${e.id}.urdf`, ur.text);
      fs.writeFileSync(
        `${dir}/${e.id}.json`,
        JSON.stringify(
          {
            id: e.id,
            name: model.name,
            hasMotion: !!model.motion,
            gravity: model.gravity,
            loads: model.loads,
            links: model.links,
            bodies: model.bodies,
            bodyIds: res.bodyIds,
            origins: res.origins,
            analysis: res.analysis,
            map,
            steps,
            notesMJCF: mj.notes,
            notesURDF: ur.notes,
          },
          null,
          1,
        ),
      );
    }
  });
});
