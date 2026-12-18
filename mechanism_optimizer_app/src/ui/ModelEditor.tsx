import { useState } from 'react';
import { GROUND, massProps, outlinePoints, type Body, type Friction, type Joint, type JointType, type Link, type Model, type Vec3 } from '../core';
import { Check, Num, OptionalNum, Pick, RemoveButton, Text, type Option } from './fields';
import { fmt, uid } from './format';

type Update = (fn: (m: Model) => Model) => void;

export const JOINT_TYPES: Option[] = [
  { value: 'revolute', label: 'Hinge (revolute)' },
  { value: 'spherical', label: 'Ball (spherical)' },
  { value: 'prismatic', label: 'Slider (prismatic)' },
  { value: 'cylindrical', label: 'Slide and turn (cylindrical)' },
  { value: 'fixed', label: 'Rigid (fixed)' },
];

/** The name the tables use for a joint type, e.g. "Hinge (revolute)". */
export const jointTypeLabel = (type: JointType): string => JOINT_TYPES.find((o) => o.value === type)?.label ?? type;

/** A joint with these travel stops; an end left empty is dropped, and `limits` goes when both are. */
function withStops(j: Joint, min: number | undefined, max: number | undefined): Joint {
  const { limits: _old, ...rest } = j;
  if (min === undefined && max === undefined) return rest;
  return { ...rest, limits: { ...(min !== undefined ? { min } : {}), ...(max !== undefined ? { max } : {}) } };
}

/** An actuator with this shortest and longest length; an end left empty is dropped. */
function withLengths(l: Link, minLength: number | undefined, maxLength: number | undefined): Link {
  const { minLength: _a, maxLength: _b, ...rest } = l;
  return { ...rest, ...(minLength !== undefined ? { minLength } : {}), ...(maxLength !== undefined ? { maxLength } : {}) };
}

// Series keys that name a joint ('reaction:j1', ...) or a rod/actuator ('link:l1', ...).
const JOINT_KEYS = ['reaction', 'moment', 'coord', 'motor'];
const LINK_KEYS = ['link', 'length'];
const refersTo = (key: string, prefixes: string[], id: string) => prefixes.some((p) => key === `${p}:${id}`);

/**
 * Removes what pointed at a deleted joint or rod/actuator: limits on its quantities are dropped,
 * the goal is left without a quantity (so the panel asks for one) and the motion driver is cleared.
 * Ids are reused for new items, so a dangling key would otherwise quietly attach to a new one.
 */
function forgetMember(m: Model, prefixes: string[], id: string, driverKind: 'joint' | 'link'): Model {
  const o = m.optimization;
  const objective = refersTo(o.objective.metric, prefixes, id) ? { ...o.objective, metric: '' } : o.objective;
  const constraints = o.constraints.filter((c) => !refersTo(c.metric, prefixes, id));
  const sweep = m.sweep.driver.kind === driverKind && m.sweep.driver.id === id ? { ...m.sweep, driver: { kind: driverKind, id: '' } } : m.sweep;
  return { ...m, sweep, optimization: { ...o, objective, constraints } };
}

/** A part or member with this clearance radius; an empty field drops the key (not checked). */
function withRadius<T extends Body | Link>(x: T, radius: number | undefined): T {
  const { radius: _old, ...rest } = x;
  return (radius === undefined ? rest : { ...rest, radius }) as T;
}

/** A part with this list of extra outline points; an empty list drops the key. */
function withShape(b: Body, shape: string[]): Body {
  const { shape: _old, ...rest } = b;
  return shape.length > 0 ? { ...rest, shape } : rest;
}

/** A joint, rod or actuator with this friction; nothing entered drops the key. */
function withFriction<T extends Joint | Link>(x: T, mu: number | undefined, radius: number | undefined): T {
  const { friction: _old, ...rest } = x;
  // No coefficient and no radius: nothing entered. A radius alone is kept, so the fields can be filled in either order.
  if ((mu === undefined || mu === 0) && radius === undefined) return rest as T;
  const friction: Friction = radius === undefined ? { mu: mu ?? 0 } : { mu: mu ?? 0, radius };
  return { ...rest, friction } as T;
}

/** Dry friction of a joint or of the end bearings of a rod: coefficient, and the radius it acts at (none for a slider). */
function FrictionRow(props: { name: string; friction: Friction | undefined; radius: string | null; onChange: (mu: number | undefined, radius: number | undefined) => void }) {
  const f = props.friction;
  return (
    <div className="field-row">
      <span className="field-label">Friction</span>
      <OptionalNum
        label={`${props.name} friction coefficient`}
        placeholder="none"
        min={0}
        step={0.01}
        hint
        value={f && f.mu > 0 ? f.mu : undefined}
        onChange={(mu) => props.onChange(mu, f?.radius)}
      />
      {props.radius && (
        <>
          <span className="field-label">at {props.radius}</span>
          <OptionalNum
            label={`${props.name} ${props.radius} for friction (mm)`}
            placeholder="radius"
            min={0}
            hint
            value={f?.radius}
            onChange={(radius) => props.onChange(f?.mu, radius)}
          />
          <span className="field-label">mm</span>
        </>
      )}
    </div>
  );
}

/**
 * Inertia of a part about its centre of mass: the three moments and the three products, as the
 * entries of the inertia matrix along the world axes in the drawn position. Empty fields show the
 * estimate that is used. Entering one value keeps the estimate for the others; clearing a moment
 * goes back to the estimate, clearing a product sets it to zero.
 */
function InertiaRow(props: { model: Model; body: Body; onChange: (inertia: number[] | undefined) => void }) {
  const { model, body } = props;
  const est = massProps(model, { ...body, inertia: undefined });
  // moments Ixx, Iyy, Izz, then the matrix entries Ixy, Ixz, Iyz
  const guess = est ? [est.inertia[0], est.inertia[4], est.inertia[8], est.inertia[1], est.inertia[2], est.inertia[5]] : [0, 0, 0, 0, 0, 0];
  const tidy = (v: number) => Number(v.toPrecision(4));
  const set = (i: number, v: number) => {
    const next = [0, 1, 2, 3, 4, 5].map((k) => (body.inertia ? body.inertia[k] ?? 0 : guess[k]));
    next[i] = v;
    props.onChange(next.slice(3).every((x) => x === 0) ? next.slice(0, 3) : next);
  };
  return (
    <>
      <div className="field-row">
        <span className="field-label">Inertia</span>
        {(['X', 'Y', 'Z'] as const).map((axis, i) => (
          <OptionalNum
            key={axis}
            label={`${body.name} moment of inertia about ${axis} through its centre of mass (kg·m²)`}
            placeholder={est ? String(tidy(guess[i])) : 'auto'}
            min={0}
            step={0.001}
            hint
            value={body.inertia?.[i]}
            onChange={(v) => (v === undefined ? props.onChange(undefined) : set(i, v))}
          />
        ))}
        <span className="field-label">kg·m² about X, Y, Z{body.inertia ? '' : ', estimated'}</span>
      </div>
      <div className="field-row">
        <span className="field-label">Products</span>
        {(['XY', 'XZ', 'YZ'] as const).map((pair, i) => (
          <OptionalNum
            key={pair}
            label={`${body.name} product of inertia ${pair}, as the entry of the inertia matrix (kg·m²)`}
            placeholder={body.inertia ? '0' : est ? String(tidy(guess[3 + i])) : 'auto'}
            step={0.001}
            hint
            value={body.inertia?.[3 + i]}
            onChange={(v) => {
              if (v !== undefined) set(3 + i, v);
              else if (body.inertia) set(3 + i, 0);
            }}
          />
        ))}
        <span className="field-label">kg·m², XY, XZ, YZ as matrix entries (−∫xy dm)</span>
      </div>
    </>
  );
}

/** A part with this list of its own bars; an empty list drops the key. */
function withBars(b: Body, bars: [string, string][]): Body {
  const { bars: _old, ...rest } = b;
  return bars.length > 0 ? { ...rest, bars } : rest;
}

function removePoint(m: Model, id: string): Model {
  return {
    ...m,
    points: m.points.filter((q) => q.id !== id),
    // A deleted point leaves every part's outline.
    bodies: m.bodies.map((b) => {
      const shaped = b.shape?.includes(id) ? withShape(b, b.shape.filter((x) => x !== id)) : b;
      return shaped.bars?.some((bar) => bar.includes(id)) ? withBars(shaped, shaped.bars.filter((bar) => !bar.includes(id))) : shaped;
    }),
    optimization: { ...m.optimization, variables: m.optimization.variables.filter((v) => v.point !== id) },
  };
}

function removeJoint(m: Model, id: string): Model {
  return forgetMember({ ...m, joints: m.joints.filter((q) => q.id !== id) }, JOINT_KEYS, id, 'joint');
}

function removeLink(m: Model, id: string): Model {
  return forgetMember({ ...m, links: m.links.filter((q) => q.id !== id) }, LINK_KEYS, id, 'link');
}

const KIND_WORD = { rod: 'Rod', actuator: 'Actuator' } as const;

const needsAxis = (j: Joint) => j.type === 'revolute' || j.type === 'prismatic' || j.type === 'cylindrical';
const canMotor = (j: Joint) => j.type === 'revolute' || j.type === 'prismatic';
const hasStops = canMotor;

function Vec(props: { value: Vec3; onChange: (v: Vec3) => void; label: string; step?: number }) {
  return (
    <span className="vec">
      {(['X', 'Y', 'Z'] as const).map((axis, i) => (
        <Num
          key={axis}
          label={`${props.label} ${axis}`}
          value={props.value[i]}
          step={props.step}
          onChange={(v) => {
            const next = [...props.value] as Vec3;
            next[i] = v;
            props.onChange(next);
          }}
        />
      ))}
    </span>
  );
}

function drawnLength(m: Model, l: Link): number {
  const a = m.points.find((p) => p.id === l.pointA)?.pos;
  const b = m.points.find((p) => p.id === l.pointB)?.pos;
  return a && b ? Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]) : NaN;
}

/** Travel stops of a hinge (deg) or a slider (mm), on their own line of the joint card. */
function JointStops(props: { joint: Joint; onChange: (min: number | undefined, max: number | undefined) => void }) {
  const j = props.joint;
  const unit = j.type === 'revolute' ? 'deg' : 'mm';
  const min = j.limits?.min;
  const max = j.limits?.max;
  const swapped = min !== undefined && max !== undefined && min > max;
  return (
    <div className="field-row stops">
      <span className="field-label">Stops</span>
      <OptionalNum
        label={`${j.name} lower travel stop (${unit}, from the drawn position)`}
        className={swapped ? 'is-invalid' : ''}
        placeholder="none"
        hint
        value={min}
        onChange={(v) => props.onChange(v, max)}
      />
      <span className="field-label">to</span>
      <OptionalNum
        label={`${j.name} upper travel stop (${unit}, from the drawn position)`}
        className={swapped ? 'is-invalid' : ''}
        placeholder="none"
        hint
        value={max}
        onChange={(v) => props.onChange(min, v)}
      />
      <span className="field-label">{unit} from the drawn position</span>
      {swapped && (
        <p className="row-problem" role="status">
          The lower stop is above the upper one. Swap them.
        </p>
      )}
    </div>
  );
}

/** Shortest and longest length of an actuator, with its drawn length for reference. */
function ActuatorLengths(props: { link: Link; drawn: number; onChange: (min: number | undefined, max: number | undefined) => void }) {
  const l = props.link;
  const min = l.minLength;
  const max = l.maxLength;
  const swapped = min !== undefined && max !== undefined && min > max;
  return (
    <div className="field-row stops">
      <span className="field-label">Length</span>
      <OptionalNum
        label={`${l.name} shortest length (mm)`}
        className={swapped ? 'is-invalid' : ''}
        placeholder="none"
        min={0}
        hint
        value={min}
        onChange={(v) => props.onChange(v, max)}
      />
      <span className="field-label">to</span>
      <OptionalNum
        label={`${l.name} longest length (mm)`}
        className={swapped ? 'is-invalid' : ''}
        placeholder="none"
        min={0}
        hint
        value={max}
        onChange={(v) => props.onChange(min, v)}
      />
      <span className="field-label">mm{Number.isFinite(props.drawn) ? `, drawn ${fmt(props.drawn)}` : ''}</span>
      {swapped && (
        <p className="row-problem" role="status">
          The shortest length is above the longest. Swap them.
        </p>
      )}
    </div>
  );
}

/** Extra points that give a part its outline: removable chips and a list of points to add. */
function OutlinePoints(props: { model: Model; body: Body; onChange: (shape: string[]) => void }) {
  const { model, body } = props;
  const extra = body.shape ?? [];
  const used = new Set(outlinePoints(model, body.id));
  const addable = model.points.filter((p) => !used.has(p.id));
  const nameOf = (id: string) => {
    const p = model.points.find((q) => q.id === id);
    return p ? p.name || '(unnamed)' : '(deleted point)';
  };
  return (
    <div className="field-row outline">
      <span className="field-label">Outline points</span>
      {extra.length > 0 && (
        <ul className="point-chips" aria-label={`${body.name} outline points`}>
          {extra.map((id) => (
            <li key={id} className={model.points.some((p) => p.id === id) ? 'point-chip' : 'point-chip is-missing'}>
              <span>{nameOf(id)}</span>
              <RemoveButton label={`Remove ${nameOf(id)} from the outline of ${body.name}`} onClick={() => props.onChange(extra.filter((x) => x !== id))} />
            </li>
          ))}
        </ul>
      )}
      <select
        className="pick"
        aria-label={`Add a point to the outline of ${body.name}`}
        title={`Add a point to the outline of ${body.name}`}
        value=""
        disabled={addable.length === 0}
        onChange={(e) => {
          const id = e.target.value;
          if (id && !extra.includes(id)) props.onChange([...extra, id]);
        }}
      >
        <option value="">{addable.length === 0 ? 'No more points' : 'Add point…'}</option>
        {addable.map((p) => (
          <option key={p.id} value={p.id}>
            {p.name || '(unnamed)'}
          </option>
        ))}
      </select>
    </div>
  );
}

/** A part's own bars for the clearance check: removable chips and two lists to add one. */
function OwnBars(props: { model: Model; body: Body; onChange: (bars: [string, string][]) => void }) {
  const { model, body } = props;
  const bars = body.bars ?? [];
  const [from, setFrom] = useState('');
  const nameOf = (id: string) => {
    const p = model.points.find((q) => q.id === id);
    return p ? p.name || '(unnamed)' : '(deleted point)';
  };
  const has = (a: string, b: string) => bars.some(([p, q]) => (p === a && q === b) || (p === b && q === a));
  const start = model.points.some((p) => p.id === from) ? from : '';
  return (
    <div className="field-row outline">
      <span className="field-label">Own bars</span>
      {bars.length > 0 && (
        <ul className="point-chips" aria-label={`${body.name} own bars`}>
          {bars.map(([a, b], k) => (
            <li key={`${a}|${b}`} className={model.points.some((p) => p.id === a) && model.points.some((p) => p.id === b) ? 'point-chip' : 'point-chip is-missing'}>
              <span>
                {nameOf(a)} to {nameOf(b)}
              </span>
              <RemoveButton label={`Remove the bar from ${nameOf(a)} to ${nameOf(b)} of ${body.name}`} onClick={() => props.onChange(bars.filter((_, i) => i !== k))} />
            </li>
          ))}
        </ul>
      )}
      <select className="pick" aria-label={`First end of a new bar of ${body.name}`} title="First end of a new bar" value={start} onChange={(e) => setFrom(e.target.value)}>
        <option value="">From point…</option>
        {model.points.map((p) => (
          <option key={p.id} value={p.id}>
            {p.name || '(unnamed)'}
          </option>
        ))}
      </select>
      <select
        className="pick"
        aria-label={`Second end of a new bar of ${body.name}`}
        title="Second end of a new bar"
        value=""
        disabled={!start}
        onChange={(e) => {
          const to = e.target.value;
          if (start && to && to !== start && !has(start, to)) props.onChange([...bars, [start, to]]);
          setFrom('');
        }}
      >
        <option value="">to point…</option>
        {model.points
          .filter((p) => p.id !== start && !has(start, p.id))
          .map((p) => (
            <option key={p.id} value={p.id}>
              {p.name || '(unnamed)'}
            </option>
          ))}
      </select>
    </div>
  );
}

export function ModelEditor(props: {
  model: Model;
  update: Update;
  selectedPoint: string | null;
  onSelectPoint: (id: string | null) => void;
  /** Imported CAD shapes: how many there are, and the contents of their tab. */
  shapeCount: number;
  shapesTab: React.ReactNode;
}) {
  const { model, update } = props;
  const [tab, setTab] = useState<'points' | 'bodies' | 'joints' | 'links' | 'loads' | 'shapes'>('points');
  const pointOptions: Option[] = model.points.map((p) => ({ value: p.id, label: p.name || '(unnamed)' }));
  const bodyOptions: Option[] = model.bodies.map((b) => ({ value: b.id, label: b.name || '(unnamed)' }));
  const firstMoving = model.bodies.find((b) => b.id !== GROUND)?.id ?? GROUND;
  const firstPoint = model.points[0]?.id ?? '';

  const tabs = [
    { id: 'points', label: 'Points', count: model.points.length },
    { id: 'bodies', label: 'Bodies', count: model.bodies.length },
    { id: 'joints', label: 'Joints', count: model.joints.length },
    { id: 'links', label: 'Rods and actuators', count: model.links.length },
    { id: 'loads', label: 'Loads', count: model.loads.length },
    { id: 'shapes', label: 'CAD shapes', count: props.shapeCount },
  ] as const;

  return (
    <div className="editor">
      <div className="tabs" role="tablist" aria-label="Model">
        {tabs.map((t) => (
          <button
            key={t.id}
            type="button"
            role="tab"
            aria-selected={tab === t.id}
            className={tab === t.id ? 'tab is-active' : 'tab'}
            onClick={() => setTab(t.id)}
          >
            {t.label} <span className="count">{t.count}</span>
          </button>
        ))}
      </div>

      <div className="tab-body">
        {tab === 'shapes' && props.shapesTab}
        {tab === 'points' && (
          <>
            <p className="hint">
              Positions in the pose you draw the mechanism in, in mm. Joints, rods, actuators and loads all refer to these
              points.
            </p>
            <table className="grid grid-points">
              <colgroup>
                <col />
                <col className="col-num" />
                <col className="col-num" />
                <col className="col-num" />
                <col className="col-icon" />
              </colgroup>
              <thead>
                <tr>
                  <th>Name</th>
                  <th className="n">X</th>
                  <th className="n">Y</th>
                  <th className="n">Z</th>
                  <th />
                </tr>
              </thead>
              <tbody>
                {model.points.map((p) => (
                  <tr
                    key={p.id}
                    className={p.id === props.selectedPoint ? 'is-selected' : ''}
                    onFocus={() => props.onSelectPoint(p.id)}
                    onClick={() => props.onSelectPoint(p.id)}
                  >
                    <td>
                      <Text
                        label="Point name"
                        value={p.name}
                        onChange={(name) =>
                          update((m) => ({ ...m, points: m.points.map((q) => (q.id === p.id ? { ...q, name } : q)) }))
                        }
                      />
                    </td>
                    {[0, 1, 2].map((i) => (
                      <td key={i} className="n">
                        <Num
                          label={`${p.name} ${'XYZ'[i]} (mm)`}
                          value={p.pos[i]}
                          onChange={(v) =>
                            update((m) => ({
                              ...m,
                              points: m.points.map((q) => {
                                if (q.id !== p.id) return q;
                                const pos = [...q.pos] as Vec3;
                                pos[i] = v;
                                return { ...q, pos };
                              }),
                            }))
                          }
                        />
                      </td>
                    ))}
                    <td>
                      <RemoveButton
                        label={`Delete point ${p.name}`}
                        onClick={() => {
                          update((m) => removePoint(m, p.id));
                          if (props.selectedPoint === p.id) props.onSelectPoint(null);
                        }}
                      />
                    </td>
                  </tr>
                ))}
              </tbody>
            </table>
            <button
              type="button"
              className="add"
              onClick={() =>
                update((m) => {
                  const id = uid('p', m.points.map((p) => p.id));
                  return { ...m, points: [...m.points, { id, name: `Point ${m.points.length + 1}`, pos: [0, 0, 0] }] };
                })
              }
            >
              Add point
            </button>
          </>
        )}

        {tab === 'bodies' && (
          <>
            <p className="hint">
              Rigid parts. Ground is the fixed part. A part is drawn through the points its joints, rods and loads use;
              outline points add to its shape. Give a part a bar radius to check it for clearance with other parts (leave
              it empty to skip it): it is then taken as round bars from its middle to each of its points. If that is not
              its shape, give it its own bars between any two points; they replace the default. The inertia of a part with
              mass matters only when the motion is given a duration; left empty it is estimated from the same bars.
            </p>
            <ul className="cards">
              {model.bodies.map((b) => {
                const edit = (fn: (q: Body) => Body) => update((m) => ({ ...m, bodies: m.bodies.map((q) => (q.id === b.id ? fn(q) : q)) }));
                return b.id === GROUND ? (
                  <li key={b.id} className="card">
                    <div className="card-head">
                      <span className="card-title">Ground</span>
                      <span className="field-label">Fixed</span>
                    </div>
                    <p className="hint">Ground is not checked for clearance. Weld a part to Ground for a fixed obstacle.</p>
                  </li>
                ) : (
                  <li key={b.id} className="card">
                    <div className="card-head">
                      <Text label="Body name" className="grow" value={b.name} onChange={(name) => edit((q) => ({ ...q, name }))} />
                      <RemoveButton
                        label={`Delete body ${b.name}`}
                        onClick={() => update((m) => ({ ...m, bodies: m.bodies.filter((q) => q.id !== b.id) }))}
                      />
                    </div>
                    <div className="field-row">
                      <span className="field-label">Mass</span>
                      <Num label={`${b.name} mass (kg)`} value={b.mass} min={0} step={0.1} hint onChange={(mass) => edit((q) => ({ ...q, mass }))} />
                      <span className="field-label">kg, centre of mass</span>
                      <Pick
                        label={`${b.name} centre of mass`}
                        className="grow"
                        value={b.com ?? '~'}
                        options={[{ value: '~', label: 'Middle of its points' }, ...pointOptions]}
                        onChange={(v) => edit((q) => ({ ...q, com: v === '~' ? undefined : v }))}
                      />
                    </div>
                    {b.mass > 0 && (
                      <InertiaRow
                        model={model}
                        body={b}
                        onChange={(inertia) =>
                          edit((q) => {
                            const { inertia: _old, ...rest } = q;
                            return inertia ? { ...rest, inertia } : rest;
                          })
                        }
                      />
                    )}
                    <div className="field-row">
                      <span className="field-label">Bar radius</span>
                      <OptionalNum
                        label={`${b.name} bar radius for the clearance check (mm)`}
                        placeholder="none"
                        min={0}
                        hint
                        value={b.radius}
                        onChange={(r) => edit((q) => withRadius(q, r))}
                      />
                      <span className="field-label">mm{b.radius !== undefined && b.radius > 0 ? '' : ', not checked'}</span>
                    </div>
                    <OutlinePoints model={model} body={b} onChange={(shape) => edit((q) => withShape(q, shape))} />
                    <OwnBars model={model} body={b} onChange={(bars) => edit((q) => withBars(q, bars))} />
                    {(b.bars?.length ?? 0) > 0 && !(b.radius !== undefined && b.radius > 0) && (
                      <p className="hint">The bars count only once the part has a bar radius.</p>
                    )}
                  </li>
                );
              })}
            </ul>
            <button
              type="button"
              className="add"
              onClick={() =>
                update((m) => {
                  const id = uid('b', m.bodies.map((b) => b.id));
                  return { ...m, bodies: [...m.bodies, { id, name: `Body ${m.bodies.length}`, mass: 0 }] };
                })
              }
            >
              Add body
            </button>
            <div className="field-row gravity">
              <span className="field-label">Gravity, m/s²</span>
              <Vec label="Gravity" step={0.1} value={model.gravity} onChange={(gravity) => update((m) => ({ ...m, gravity }))} />
            </div>
          </>
        )}

        {tab === 'joints' && (
          <>
            <p className="hint">
              How two bodies may move against each other. Tick Motor on a hinge or slider that is driven, to read its
              torque or force. Stops limit how far a hinge turns or a slider travels; leave them empty for none. A friction
              coefficient (with the radius of the pin or ball it acts at) adds an estimate of what joint friction costs the
              moving actuator.
            </p>
            <ul className="cards">
              {model.joints.map((j) => {
                const set = (patch: Partial<Joint>) =>
                  update((m) => ({ ...m, joints: m.joints.map((q) => (q.id === j.id ? { ...q, ...patch } : q)) }));
                return (
                  <li key={j.id} className="card">
                    <div className="card-head">
                      <Text label="Joint name" className="grow" value={j.name} onChange={(name) => set({ name })} />
                      <Pick
                        label={`${j.name} type`}
                        value={j.type}
                        options={JOINT_TYPES}
                        onChange={(v) => {
                          const type = v as JointType;
                          if (type === j.type) return;
                          // Stops are in deg for a hinge and mm for a slider: they do not carry over to another type.
                          update((m) => ({
                            ...m,
                            joints: m.joints.map((q) =>
                              q.id === j.id ? withStops({ ...q, type, motor: type === 'revolute' || type === 'prismatic' ? q.motor : false }, undefined, undefined) : q,
                            ),
                          }));
                        }}
                      />
                      <RemoveButton
                        label={`Delete joint ${j.name}`}
                        onClick={() => update((m) => removeJoint(m, j.id))}
                      />
                    </div>
                    <div className="field-row">
                      <span className="field-label">Between</span>
                      <Pick label={`${j.name} first body`} value={j.bodyA} options={bodyOptions} onChange={(bodyA) => set({ bodyA })} />
                      <span className="field-label">and</span>
                      <Pick label={`${j.name} second body`} value={j.bodyB} options={bodyOptions} onChange={(bodyB) => set({ bodyB })} />
                    </div>
                    <div className="field-row">
                      <span className="field-label">At</span>
                      <Pick
                        label={`${j.name} point`}
                        className="grow"
                        value={j.point}
                        options={pointOptions}
                        onChange={(point) => {
                          set({ point });
                          props.onSelectPoint(point);
                        }}
                      />
                    </div>
                    {needsAxis(j) && (
                      <div className="field-row">
                        <span className="field-label">Axis</span>
                        <Vec label={`${j.name} axis`} step={0.1} value={j.axis} onChange={(axis) => set({ axis })} />
                        {canMotor(j) && (
                          <Check checked={!!j.motor} onChange={(motor) => set({ motor })}>
                            Motor
                          </Check>
                        )}
                      </div>
                    )}
                    {j.type !== 'fixed' && (
                      <FrictionRow
                        name={j.name}
                        friction={j.friction}
                        radius={j.type === 'prismatic' ? null : j.type === 'spherical' ? 'ball radius' : 'pin radius'}
                        onChange={(mu, radius) => update((m) => ({ ...m, joints: m.joints.map((q) => (q.id === j.id ? withFriction(q, mu, radius) : q)) }))}
                      />
                    )}
                    {hasStops(j) && <JointStops joint={j} onChange={(min, max) => update((m) => ({ ...m, joints: m.joints.map((q) => (q.id === j.id ? withStops(q, min, max) : q)) }))} />}
                  </li>
                );
              })}
            </ul>
            <button
              type="button"
              className="add"
              onClick={() =>
                update((m) => {
                  const id = uid('j', m.joints.map((j) => j.id));
                  return {
                    ...m,
                    joints: [
                      ...m.joints,
                      {
                        id,
                        name: `Joint ${m.joints.length + 1}`,
                        type: 'revolute',
                        bodyA: GROUND,
                        bodyB: firstMoving,
                        point: props.selectedPoint ?? firstPoint,
                        axis: [0, 1, 0],
                      },
                    ],
                  };
                })
              }
            >
              Add joint
            </button>
          </>
        )}

        {tab === 'links' && (
          <>
            <p className="hint">
              Members that only push or pull along their length. A rod keeps its length; an actuator changes length and
              its force is reported. Leave the shortest or longest length of an actuator empty for no limit. Give a radius to
              check it for clearance with other parts. Friction is that of the bearings at its two ends.
            </p>
            <ul className="cards">
              {model.links.map((l) => {
                const set = (patch: Partial<typeof l>) =>
                  update((m) => ({ ...m, links: m.links.map((q) => (q.id === l.id ? { ...q, ...patch } : q)) }));
                return (
                  <li key={l.id} className="card">
                    <div className="card-head">
                      <Text label="Name" className="grow" value={l.name} onChange={(name) => set({ name })} />
                      <Pick
                        label={`${l.name} kind`}
                        value={l.kind}
                        options={[
                          { value: 'rod', label: 'Rod' },
                          { value: 'actuator', label: 'Linear actuator' },
                        ]}
                        onChange={(v) => {
                          const kind = v as 'rod' | 'actuator';
                          // An automatic name follows the kind: "Actuator 2" becomes "Rod 2".
                          const auto = /^(Rod|Actuator) (\d+)$/.exec(l.name.trim());
                          const patch = auto ? { kind, name: `${KIND_WORD[kind]} ${auto[2]}` } : { kind };
                          // A rod keeps its length: the shortest and longest length only apply to an actuator.
                          update((m) => ({
                            ...m,
                            links: m.links.map((q) => (q.id !== l.id ? q : kind === 'rod' ? withLengths({ ...q, ...patch }, undefined, undefined) : { ...q, ...patch })),
                          }));
                        }}
                      />
                      <RemoveButton
                        label={`Delete ${l.name}`}
                        onClick={() => update((m) => removeLink(m, l.id))}
                      />
                    </div>
                    <div className="field-row">
                      <span className="field-label">From</span>
                      <Pick label={`${l.name} first body`} value={l.bodyA} options={bodyOptions} onChange={(bodyA) => set({ bodyA })} />
                      <Pick
                        label={`${l.name} first point`}
                        className="grow"
                        value={l.pointA}
                        options={pointOptions}
                        onChange={(pointA) => {
                          set({ pointA });
                          props.onSelectPoint(pointA);
                        }}
                      />
                    </div>
                    <div className="field-row">
                      <span className="field-label">To</span>
                      <Pick label={`${l.name} second body`} value={l.bodyB} options={bodyOptions} onChange={(bodyB) => set({ bodyB })} />
                      <Pick
                        label={`${l.name} second point`}
                        className="grow"
                        value={l.pointB}
                        options={pointOptions}
                        onChange={(pointB) => {
                          set({ pointB });
                          props.onSelectPoint(pointB);
                        }}
                      />
                    </div>
                    <div className="field-row">
                      <span className="field-label">Radius</span>
                      <OptionalNum
                        label={`${l.name} radius for the clearance check (mm)`}
                        placeholder="none"
                        min={0}
                        hint
                        value={l.radius}
                        onChange={(r) => update((m) => ({ ...m, links: m.links.map((q) => (q.id === l.id ? withRadius(q, r) : q)) }))}
                      />
                      <span className="field-label">mm{l.radius !== undefined && l.radius > 0 ? '' : ', not checked'}</span>
                    </div>
                    <FrictionRow
                      name={l.name}
                      friction={l.friction}
                      radius="bearing radius"
                      onChange={(mu, radius) => update((m) => ({ ...m, links: m.links.map((q) => (q.id === l.id ? withFriction(q, mu, radius) : q)) }))}
                    />
                    {l.kind === 'actuator' && (
                      <ActuatorLengths
                        link={l}
                        drawn={drawnLength(model, l)}
                        onChange={(min, max) => update((m) => ({ ...m, links: m.links.map((q) => (q.id === l.id ? withLengths(q, min, max) : q)) }))}
                      />
                    )}
                  </li>
                );
              })}
            </ul>
            <button
              type="button"
              className="add"
              onClick={() =>
                update((m) => {
                  const id = uid('l', m.links.map((l) => l.id));
                  // Two different points (and bodies, when there is a moving one), so the new
                  // member does not start with zero length.
                  const ids = m.points.map((p) => p.id);
                  const selected = props.selectedPoint && ids.includes(props.selectedPoint) ? props.selectedPoint : null;
                  const pointB = selected ?? ids[1] ?? ids[0] ?? '';
                  const pointA = ids.find((p) => p !== pointB) ?? pointB;
                  const moving = m.bodies.find((b) => b.id !== GROUND)?.id ?? GROUND;
                  return {
                    ...m,
                    links: [
                      ...m.links,
                      {
                        id,
                        name: `Actuator ${m.links.length + 1}`,
                        kind: 'actuator',
                        bodyA: GROUND,
                        pointA,
                        bodyB: moving,
                        pointB,
                      },
                    ],
                  };
                })
              }
            >
              Add rod or actuator
            </button>
          </>
        )}

        {tab === 'loads' && (
          <>
            <p className="hint">Forces applied to a body at a point, in N. Body weight is added from the masses and gravity.</p>
            <ul className="cards">
              {model.loads.map((l) => {
                const set = (patch: Partial<typeof l>) =>
                  update((m) => ({ ...m, loads: m.loads.map((q) => (q.id === l.id ? { ...q, ...patch } : q)) }));
                return (
                  <li key={l.id} className="card">
                    <div className="card-head">
                      <Text label="Load name" className="grow" value={l.name} onChange={(name) => set({ name })} />
                      <RemoveButton
                        label={`Delete load ${l.name}`}
                        onClick={() => update((m) => ({ ...m, loads: m.loads.filter((q) => q.id !== l.id) }))}
                      />
                    </div>
                    <div className="field-row">
                      <span className="field-label">On</span>
                      <Pick label={`${l.name} body`} value={l.body} options={bodyOptions} onChange={(body) => set({ body })} />
                      <span className="field-label">at</span>
                      <Pick
                        label={`${l.name} point`}
                        className="grow"
                        value={l.point}
                        options={pointOptions}
                        onChange={(point) => {
                          set({ point });
                          props.onSelectPoint(point);
                        }}
                      />
                    </div>
                    <div className="field-row">
                      <span className="field-label">Force, N</span>
                      <Vec label={`${l.name} force`} value={l.force} onChange={(force) => set({ force })} />
                    </div>
                    <div className="field-row">
                      <Check checked={!!l.follow} onChange={(follow) => set({ follow })}>
                        Direction turns with the body
                      </Check>
                    </div>
                  </li>
                );
              })}
            </ul>
            <button
              type="button"
              className="add"
              onClick={() =>
                update((m) => {
                  const id = uid('f', m.loads.map((l) => l.id));
                  return {
                    ...m,
                    loads: [
                      ...m.loads,
                      {
                        id,
                        name: `Load ${m.loads.length + 1}`,
                        body: firstMoving,
                        point: props.selectedPoint ?? firstPoint,
                        force: [0, 0, -10],
                      },
                    ],
                  };
                })
              }
            >
              Add load
            </button>
          </>
        )}
      </div>
    </div>
  );
}
