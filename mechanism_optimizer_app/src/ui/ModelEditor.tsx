import { useState } from 'react';
import { GROUND, type Joint, type JointType, type Model, type Vec3 } from '../core';
import { Check, Num, Pick, RemoveButton, Text, type Option } from './fields';
import { uid } from './format';

type Update = (fn: (m: Model) => Model) => void;

const JOINT_TYPES: Option[] = [
  { value: 'revolute', label: 'Hinge (revolute)' },
  { value: 'spherical', label: 'Ball (spherical)' },
  { value: 'prismatic', label: 'Slider (prismatic)' },
  { value: 'cylindrical', label: 'Slide and turn (cylindrical)' },
  { value: 'fixed', label: 'Rigid (fixed)' },
];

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

function removePoint(m: Model, id: string): Model {
  return {
    ...m,
    points: m.points.filter((q) => q.id !== id),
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

export function ModelEditor(props: {
  model: Model;
  update: Update;
  selectedPoint: string | null;
  onSelectPoint: (id: string | null) => void;
}) {
  const { model, update } = props;
  const [tab, setTab] = useState<'points' | 'bodies' | 'joints' | 'links' | 'loads'>('points');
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
              Rigid parts. Ground is the fixed part. A body's shape is taken from the points its joints, rods and loads
              use.
            </p>
            <table className="grid grid-bodies">
              <colgroup>
                <col />
                <col className="col-num" />
                <col />
                <col className="col-icon" />
              </colgroup>
              <thead>
                <tr>
                  <th>Name</th>
                  <th className="n">Mass, kg</th>
                  <th>Centre of mass</th>
                  <th />
                </tr>
              </thead>
              <tbody>
                {model.bodies.map((b) =>
                  b.id === GROUND ? (
                    <tr key={b.id}>
                      <td className="fixed-cell">Ground</td>
                      <td className="fixed-cell" colSpan={3}>
                        Fixed
                      </td>
                    </tr>
                  ) : (
                    <tr key={b.id}>
                      <td>
                        <Text
                          label="Body name"
                          value={b.name}
                          onChange={(name) =>
                            update((m) => ({ ...m, bodies: m.bodies.map((q) => (q.id === b.id ? { ...q, name } : q)) }))
                          }
                        />
                      </td>
                      <td className="n">
                        <Num
                          label={`${b.name} mass (kg)`}
                          value={b.mass}
                          min={0}
                          step={0.1}
                          onChange={(mass) =>
                            update((m) => ({ ...m, bodies: m.bodies.map((q) => (q.id === b.id ? { ...q, mass } : q)) }))
                          }
                        />
                      </td>
                      <td>
                        <Pick
                          label={`${b.name} centre of mass`}
                          value={b.com ?? '~'}
                          options={[{ value: '~', label: 'Middle of its points' }, ...pointOptions]}
                          onChange={(v) =>
                            update((m) => ({
                              ...m,
                              bodies: m.bodies.map((q) => (q.id === b.id ? { ...q, com: v === '~' ? undefined : v } : q)),
                            }))
                          }
                        />
                      </td>
                      <td>
                        <RemoveButton
                          label={`Delete body ${b.name}`}
                          onClick={() => update((m) => ({ ...m, bodies: m.bodies.filter((q) => q.id !== b.id) }))}
                        />
                      </td>
                    </tr>
                  ),
                )}
              </tbody>
            </table>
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
              torque or force.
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
                          set({ type, motor: type === 'revolute' || type === 'prismatic' ? j.motor : false });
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
              its force is reported.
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
                          set(auto ? { kind, name: `${KIND_WORD[kind]} ${auto[2]}` } : { kind });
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
