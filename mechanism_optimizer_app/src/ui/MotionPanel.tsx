import { useMemo } from 'react';
import { CLEARANCE_KEY, MAX_STEPS, PIVOT_TRIM, gapOfPair, suggestRelaxation, type Model, type SeriesInfo, type SweepResult, type TravelCheck } from '../core';
import { Num, OptionalNum, Pick, type Option } from './fields';
import { fmt } from './format';
import { LineChart } from './LineChart';
import { jointTypeLabel } from './ModelEditor';

type Update = (fn: (m: Model) => Model) => void;

export const GROUP_LABEL: Record<SeriesInfo['group'], string> = {
  effort: 'Actuators and motors',
  member: 'Rods',
  reaction: 'Joint reactions',
  geometry: 'Lengths and angles',
};

export const NOT_UNIQUE_TIP = "One of several possible answers: joints repeat each other's constraints.";

export function seriesOptions(result: SweepResult): Option[] {
  const notUnique = new Set(result.analysis?.notUnique ?? []);
  return result.series.map((s) => ({
    value: s.key,
    label: `${s.label} (${s.unit})${notUnique.has(s.key) ? ' (not unique)' : ''}`,
    group: GROUP_LABEL[s.group],
  }));
}

/** Positions of the range at which a joint or actuator is beyond a travel stop. */
export function positionsPastStops(result: SweepResult): number {
  return result.steps.filter((s) => s.past.length > 0).length;
}

/** Positions reached at which two checked parts overlap. */
export function positionsOverlapping(result: SweepResult): number {
  return result.steps.filter((s) => s.ok && s.values[CLEARANCE_KEY] < 0).length;
}

/** A clearance in words: "12.3 mm" or "overlap 4.1 mm". */
export function gapText(clearance: number): string {
  return clearance < 0 ? `overlap ${fmt(-clearance)} mm` : `${fmt(clearance)} mm`;
}

const CLEARANCE_ROWS = 6;

/** Two checked items, named 'body:<id>' or 'link:<id>'. */
export interface Pair {
  a: string;
  b: string;
}

/** The pairs of checked parts, closest first; a row click shows that position. */
function ClearanceTable(props: { result: SweepResult; onStep: (i: number) => void; pair: Pair | null; onPair: (pair: Pair | null) => void }) {
  const { result } = props;
  const rows = result.clearance.slice(0, CLEARANCE_ROWS);
  const more = result.clearance.length - rows.length;
  return (
    <section className="block">
      <h2>Clearance between parts</h2>
      <table className="values clearance">
        <thead>
          <tr>
            <th>Parts</th>
            <th className="n">Smallest gap</th>
            <th className="n">At</th>
          </tr>
        </thead>
        <tbody>
          {rows.map((p) => {
            const over = p.min < 0;
            const at = result.steps[p.step]?.s;
            const picked = props.pair?.a === p.a && props.pair?.b === p.b;
            return (
              <tr
                key={`${p.a}|${p.b}`}
                className={(over ? 'is-overlap' : '') + (picked ? ' is-picked' : '')}
                aria-selected={picked}
                onClick={() => {
                  if (picked) props.onPair(null);
                  else {
                    props.onStep(p.step);
                    props.onPair({ a: p.a, b: p.b });
                  }
                }}
                title={picked ? 'Back to the closest pair of all' : 'Show these two where they are closest'}
              >
                <td>
                  {p.nameA} – {p.nameB}
                  {over && (
                    <span className="tag tag-crit">
                      {' '}
                      at {p.overlaps} position{p.overlaps === 1 ? '' : 's'}
                    </span>
                  )}
                </td>
                <td className="n gap">{gapText(p.min)}</td>
                <td className="n at">
                  {fmt(at ?? NaN)} {result.driverUnit}
                </td>
              </tr>
            );
          })}
        </tbody>
      </table>
      {more > 0 && (
        <p className="hint">
          and {more} more pair{more === 1 ? '' : 's'}
        </p>
      )}
      <p className="hint">
        Each part with a radius is checked as round bars of that radius: one from the middle of the part to each of its
        points, or the bars you gave it under Bodies (the see-through shapes in the 3D view). A rod or actuator is one bar
        between its ends. Parts that are joined touch at the joint by
        design, so whatever lies within {PIVOT_TRIM} times their two radii added together of a joint they share is left
        out: around the point for a hinge, ball joint, weld or rod end, and along the whole line for a slide.
      </p>
    </section>
  );
}

/** A travel stop pair in words: "stops -10 to 30 deg", "upper stop 30 deg". */
export function stopsText(t: TravelCheck): string {
  if (t.min !== undefined && t.max !== undefined) return `stops ${fmt(t.min)} to ${fmt(t.max)} ${t.unit}`;
  if (t.min !== undefined) return `lower stop ${fmt(t.min)} ${t.unit}`;
  return `upper stop ${fmt(t.max ?? NaN)} ${t.unit}`;
}

/** "A", "A and B", "A, B and C". */
function listWords(items: React.ReactNode[]): React.ReactNode[] {
  return items.flatMap((it, i) => (i === 0 ? [it] : [i === items.length - 1 ? ' and ' : ', ', it]));
}

export function driverOptions(model: Model): Option[] {
  const out: Option[] = [];
  for (const j of model.joints) {
    if (j.type === 'revolute') out.push({ value: `joint:${j.id}`, label: `${j.name} angle (deg)` });
    if (j.type === 'prismatic') out.push({ value: `joint:${j.id}`, label: `${j.name} travel (mm)` });
  }
  for (const l of model.links) {
    if (l.kind === 'actuator') out.push({ value: `link:${l.id}`, label: `${l.name} extension (mm)` });
  }
  return out;
}

/** The unit of the chosen driver, from the model itself (so it stays when the sweep fails). */
export function driverUnitOf(model: Model): string {
  const d = model.sweep.driver;
  if (d.kind === 'link') return model.links.some((l) => l.id === d.id) ? 'mm' : '';
  const j = model.joints.find((q) => q.id === d.id);
  return j?.type === 'revolute' ? 'deg' : j?.type === 'prismatic' ? 'mm' : '';
}

function StatusChips({ result }: { result: SweepResult }) {
  const a = result.analysis;
  if (!a) return null;
  const reached = result.steps.filter((s) => s.ok).length;
  const held = result.steps.every((s) => !s.ok || s.balanced);
  const chips: { tone: 'good' | 'warn' | 'crit' | 'plain'; text: string }[] = [];
  chips.push({
    tone: a.dof === 0 ? 'crit' : 'plain',
    text: a.dof === 0 ? 'Cannot move' : a.dof === 1 ? '1 freedom of motion' : `${a.dof} freedoms of motion`,
  });
  if (result.steps.length > 0) {
    chips.push(
      reached === result.steps.length
        ? { tone: 'good', text: 'Whole range reached' }
        : { tone: 'crit', text: `${reached} of ${result.steps.length} positions reached` },
    );
    // Whether the loads are held is only known for positions that were reached.
    if (reached === 0) chips.push({ tone: 'plain', text: 'Loads not computed' });
    else chips.push(held ? { tone: 'good', text: 'Loads held' } : { tone: 'warn', text: 'A part is free under load' });
  }
  if (a.redundant > 0) chips.push({ tone: 'warn', text: `${a.redundant} repeated constraint${a.redundant === 1 ? '' : 's'}` });
  if (result.travel.length > 0) {
    const past = positionsPastStops(result);
    chips.push(
      past === 0
        ? { tone: 'good', text: 'Travel stops respected' }
        : { tone: 'warn', text: `Past a travel stop at ${past} position${past === 1 ? '' : 's'}` },
    );
  }
  if (result.clearance.length > 0) {
    const over = positionsOverlapping(result);
    chips.push(
      over === 0
        ? { tone: 'good', text: `Smallest clearance ${fmt(result.clearance[0].min)} mm` }
        : { tone: 'crit', text: `Parts overlap at ${over} position${over === 1 ? '' : 's'}` },
    );
  }
  return (
    <ul className="chips" aria-label="Mechanism status">
      {chips.map((c) => (
        <li key={c.text} className={`chip chip-${c.tone}`}>
          {c.text}
        </li>
      ))}
    </ul>
  );
}

export function MotionPanel(props: {
  model: Model;
  update: Update;
  result: SweepResult;
  compare: SweepResult | null;
  stepIndex: number;
  onStep: (i: number) => void;
  /** The pair picked in the clearance table, if any. */
  pair: Pair | null;
  onPair: (pair: Pair | null) => void;
  seriesKey: string;
  onSeries: (key: string) => void;
}) {
  const { model, update, result, compare } = props;
  const drivers = driverOptions(model);
  const driverValue = `${model.sweep.driver.kind}:${model.sweep.driver.id}`;
  const info = result.series.find((s) => s.key === props.seriesKey) ?? result.series[0];
  const step = result.steps[Math.min(props.stepIndex, result.steps.length - 1)];
  const followerNames = (result.analysis?.followers ?? [])
    .map((id) => model.links.find((l) => l.id === id)?.name ?? model.joints.find((j) => j.id === id)?.name ?? '')
    .filter((name) => name !== '');
  const limit = model.optimization.constraints.find(
    (c) => info && c.metric === info.key && (c.aggregate === 'peak' || c.aggregate === 'max' || c.aggregate === 'min'),
  );
  const comparable = compare && compare.steps.length === result.steps.length ? compare : null;
  // Joint friction is put on the one actuator or motor that does the moving: its plot gets a band of that width.
  const frictionKey = info && result.series.some((x) => x.key === `friction:${info.key}`) ? `friction:${info.key}` : null;
  const analysis = result.analysis;
  const notUnique = new Set(analysis?.notUnique ?? []);
  const travel = info ? result.travel.find((t) => t.key === info.key) : undefined;
  const stopLines = travel
    ? [travel.min, travel.max].filter((v): v is number => v !== undefined).map((v) => ({ value: v, label: `stop ${fmt(v)} ${travel.unit}` }))
    : [];
  // Joint type changes that make every reaction unique; a few rank computations, so only when needed.
  const redundant = analysis?.redundant ?? 0;
  const relax = useMemo(() => (redundant > 0 ? suggestRelaxation(model) : null), [model, redundant]);
  const jointName = (id: string) => model.joints.find((j) => j.id === id)?.name ?? id;
  // Parts in the clearance check are named 'body:<id>' or 'link:<id>'.
  const partName = (key: string) => {
    for (const p of result.clearance) {
      if (p.a === key) return p.nameA;
      if (p.b === key) return p.nameB;
    }
    return key;
  };
  const pairGap = props.pair && step ? gapOfPair(model, result, props.stepIndex, props.pair.a, props.pair.b) : null;

  return (
    <div className="panel-body">
      <section className="block">
        <h2>Range of motion</h2>
        <div className="field-row">
          <span className="field-label">Move</span>
          <Pick
            label="What to move through its range"
            className="grow"
            value={driverValue}
            options={drivers}
            onChange={(v) => {
              const [kind, id] = [v.slice(0, v.indexOf(':')), v.slice(v.indexOf(':') + 1)];
              update((m) => ({ ...m, sweep: { ...m.sweep, driver: { kind: kind as 'joint' | 'link', id } } }));
            }}
          />
        </div>
        <div className="field-row">
          <span className="field-label">from</span>
          <Num label="Range start" hint value={model.sweep.from} onChange={(from) => update((m) => ({ ...m, sweep: { ...m.sweep, from } }))} />
          <span className="field-label">to</span>
          <Num label="Range end" hint value={model.sweep.to} onChange={(to) => update((m) => ({ ...m, sweep: { ...m.sweep, to } }))} />
          <span className="field-label">{driverUnitOf(model) || result.driverUnit} in</span>
          <Num
            label="Number of steps"
            value={model.sweep.steps}
            min={1}
            max={MAX_STEPS}
            integer
            hint
            onChange={(steps) => update((m) => ({ ...m, sweep: { ...m.sweep, steps } }))}
          />
          <span className="field-label">steps</span>
        </div>
        <div className="field-row">
          <span className="field-label">in</span>
          <OptionalNum
            label="Time for the whole range (s)"
            placeholder="slow"
            min={0}
            step={0.1}
            hint
            value={model.motion?.time}
            onChange={(time) =>
              update((m) => {
                const { motion: _old, ...rest } = m;
                return time !== undefined && time > 0 ? { ...rest, motion: { time, profile: m.motion?.profile ?? 'smooth' } } : rest;
              })
            }
          />
          <span className="field-label">s</span>
          {model.motion && (
            <Pick
              label="How the speed changes over the range"
              className="grow"
              value={model.motion.profile}
              options={[
                { value: 'smooth', label: 'starting and ending at rest' },
                { value: 'constant', label: 'at constant speed' },
              ]}
              onChange={(profile) => update((m) => (m.motion ? { ...m, motion: { ...m.motion, profile: profile as 'smooth' | 'constant' } } : m))}
            />
          )}
        </div>
        <p className="hint">
          Values are measured from the drawn pose.{' '}
          {model.motion
            ? 'The forces include what it takes to accelerate the parts that have mass.'
            : 'Without a time the forces are those of holding each position; enter one to add the forces of accelerating the parts.'}
          {followerNames.length === 1
            ? ` ${followerNames[0]} follows the motion and supplies the effort.`
            : followerNames.length > 1
              ? ` ${followerNames.join(', ')} follow the motion and supply the effort.`
              : ''}
        </p>
        {analysis?.deadCentre && (
          <div className="callout" role="note">
            <p>Drawn at a dead centre. Shown: {analysis.deadCentre}.</p>
            <button
              type="button"
              className="add"
              onClick={() => update((m) => ({ ...m, sweep: { ...m.sweep, fold: (m.sweep.fold ?? 1) === 1 ? -1 : 1 } }))}
            >
              Fold the other way
            </button>
          </div>
        )}
        <StatusChips result={result} />
        {result.issues.length > 0 && (
          <ul className="issues">
            {result.issues.map((i, k) => (
              <li key={k} className={i.level === 'error' ? 'issue issue-error' : 'issue issue-warning'}>
                {i.message}
              </li>
            ))}
          </ul>
        )}
        {relax && relax.changes.length > 0 && (
          <div className="callout" role="note">
            <p>
              To make every reaction unique, change{' '}
              {listWords(
                relax.changes.map((c) => (
                  <span key={c.joint}>
                    <strong>{jointName(c.joint)}</strong> to <strong>{jointTypeLabel(c.type)}</strong>
                  </span>
                )),
              )}
              . The motion stays the same.
              {relax.left > 0 && ` ${relax.left} repeated constraint${relax.left === 1 ? '' : 's'} would remain.`}
            </p>
            <button
              type="button"
              className="add"
              onClick={() =>
                update((m) => ({
                  ...m,
                  joints: m.joints.map((j) => {
                    const c = relax.changes.find((x) => x.joint === j.id);
                    return c ? { ...j, type: c.type, motor: c.type === 'revolute' || c.type === 'prismatic' ? j.motor : false } : j;
                  }),
                }))
              }
            >
              Make these changes
            </button>
          </div>
        )}
      </section>

      {info && result.steps.length > 0 && (
        <section className="block">
          <div className="block-head">
            <h2>Over the range</h2>
            <Pick label="Quantity to plot" value={info.key} options={seriesOptions(result)} onChange={props.onSeries} />
          </div>
          <LineChart
            x={result.steps.map((s) => s.s)}
            xLabel={result.driverLabel}
            xUnit={result.driverUnit}
            series={{ label: info.label, unit: info.unit, values: result.steps.map((s) => s.values[info.key]) }}
            band={frictionKey ? { label: 'with joint friction, either direction', values: result.steps.map((s) => s.values[frictionKey]) } : null}
            compare={
              comparable
                ? { label: 'Earlier design', unit: info.unit, values: comparable.steps.map((s) => s.values[info.key]) }
                : null
            }
            cursorIndex={Math.min(props.stepIndex, result.steps.length - 1)}
            onCursor={props.onStep}
            limit={limit ? { value: limit.limit, label: `limit ${fmt(limit.limit)}` } : null}
            stops={info.key === CLEARANCE_KEY ? [...stopLines, { value: 0, label: 'contact' }] : stopLines}
            mark={info.key === CLEARANCE_KEY ? 'lowest' : 'peak'}
          />
          {notUnique.has(info.key) && <p className="hint">{NOT_UNIQUE_TIP} See the note above.</p>}
          {info.group === 'effort' || info.group === 'member' ? (
            <p className="hint">
              {info.unit === 'N' ? 'Positive means pushing (the member is in compression), negative means pulling.' : 'Positive turns the second body about the joint axis by the right-hand rule.'}
            </p>
          ) : null}
        </section>
      )}

      {result.clearance.length > 0 && <ClearanceTable result={result} onStep={props.onStep} pair={props.pair} onPair={props.onPair} />}

      {step && result.series.length > 0 && (
        <section className="block">
          <h2>
            At {fmt(step.s)} {result.driverUnit}
          </h2>
          {!step.ok && <p className="issue issue-error">The mechanism cannot reach this position.</p>}
          {step.ok && pairGap && props.pair && (
            <p className="now">
              Picked: {partName(props.pair.a)} – {partName(props.pair.b)},{' '}
              <strong className={pairGap.clearance < 0 ? 'is-overlap' : ''}>{gapText(pairGap.clearance)}</strong> (shown in the 3D
              view)
            </p>
          )}
          {step.ok && step.closest && (
            <p className="now">
              Closest of all: {partName(step.closest.a)} – {partName(step.closest.b)},{' '}
              <strong className={step.closest.clearance < 0 ? 'is-overlap' : ''}>{gapText(step.closest.clearance)}</strong>
            </p>
          )}
          <table className="values">
            <tbody>
              {(['effort', 'member', 'reaction', 'geometry'] as const).map((g) => {
                const rows = result.series.filter((s) => s.group === g);
                if (rows.length === 0) return null;
                return [
                  <tr key={g} className="group-row">
                    <th colSpan={3}>{GROUP_LABEL[g]}</th>
                  </tr>,
                  ...rows.map((s) => {
                    const past = step.past.includes(s.key);
                    return (
                      <tr
                        key={s.key}
                        className={s.key === info?.key ? 'is-selected' : ''}
                        onClick={() => props.onSeries(s.key)}
                        title="Plot this quantity"
                      >
                        <td>
                          {s.label}
                          {past && <span className="tag"> past stop</span>}
                          {notUnique.has(s.key) && (
                            <span className="tag tag-muted" title={NOT_UNIQUE_TIP}>
                              {' '}
                              not unique
                            </span>
                          )}
                        </td>
                        <td className={past ? 'n is-past' : 'n'}>{fmt(step.values[s.key])}</td>
                        <td className="unit">{s.unit}</td>
                      </tr>
                    );
                  }),
                ];
              })}
            </tbody>
          </table>
        </section>
      )}
    </div>
  );
}
