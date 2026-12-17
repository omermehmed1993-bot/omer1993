import { useEffect, useRef, useState } from 'react';
import {
  AGGREGATE_LABEL,
  aggregate,
  optimize,
  sensitivities,
  type Aggregate,
  type Model,
  type OptConfig,
  type OptProgress,
  type Sensitivity,
  type SweepResult,
} from '../core';
import { Num, Pick, RemoveButton, type Option } from './fields';
import { AXIS_NAME, fmt, percentChange } from './format';
import { seriesOptions } from './MotionPanel';

type Update = (fn: (m: Model) => Model) => void;

const AGG_OPTIONS: Option[] = (Object.keys(AGGREGATE_LABEL) as Aggregate[]).map((a) => ({
  value: a,
  label: AGGREGATE_LABEL[a],
}));

export function OptimizePanel(props: {
  model: Model;
  update: Update;
  result: SweepResult;
  selectedPoint: string | null;
  hasBaseline: boolean;
  onApply: (x: number[]) => void;
  onUndo: () => void;
  onHideBaseline: () => void;
}) {
  const { model, update, result } = props;
  const opt = model.optimization;
  const setOpt = (fn: (o: OptConfig) => OptConfig) => update((m) => ({ ...m, optimization: fn(m.optimization) }));
  const metrics = seriesOptions(result);
  const unitOf = (key: string) => result.series.find((s) => s.key === key)?.unit ?? '';
  const labelOf = (key: string) => result.series.find((s) => s.key === key)?.label ?? 'a quantity that no longer exists';
  const pointOptions: Option[] = model.points.map((p) => ({ value: p.id, label: p.name }));
  const pointName = (id: string) => model.points.find((p) => p.id === id)?.name ?? '(deleted point)';

  const [progress, setProgress] = useState<OptProgress | null>(null);
  const [running, setRunning] = useState(false);
  const [sens, setSens] = useState<Sensitivity[] | null>(null);
  const runFor = useRef<Model | null>(null);
  const timer = useRef<number | null>(null);

  const stop = () => {
    if (timer.current !== null) window.clearTimeout(timer.current);
    timer.current = null;
    setRunning(false);
  };
  // A result belongs to the model it was computed for: drop it when the model changes.
  useEffect(() => {
    if (runFor.current && runFor.current !== model) {
      stop();
      setProgress(null);
      runFor.current = null;
    }
    setSens(null);
  }, [model]);
  useEffect(() => stop, []);

  const start = () => {
    stop();
    runFor.current = model;
    const it = optimize(model);
    setRunning(true);
    const slice = () => {
      const t0 = performance.now();
      let last: OptProgress | null = null;
      for (;;) {
        const r = it.next();
        last = r.value;
        if (r.done) {
          setProgress(last);
          timer.current = null;
          setRunning(false);
          return;
        }
        if (performance.now() - t0 > 30) break;
      }
      setProgress(last);
      timer.current = window.setTimeout(slice, 0);
    };
    timer.current = window.setTimeout(slice, 0);
  };

  const objectiveNow = aggregate(result, opt.objective.metric, opt.objective.aggregate);
  const canRun = result.ok && opt.variables.length > 0 && Number.isFinite(objectiveNow);
  const whyNot = !result.ok
    ? 'Fix the problems listed under Motion first: the mechanism has to reach its whole range with the loads held.'
    : opt.variables.length === 0
      ? 'Add at least one coordinate the optimizer may move.'
      : !Number.isFinite(objectiveNow)
        ? 'Choose a quantity to improve.'
        : '';

  const done = progress?.done ? progress : null;
  const improved = done && done.best.feasible && done.best !== done.initial && done.best.objective !== done.initial.objective;
  const objUnit = unitOf(opt.objective.metric);

  const ranked = sens
    ? [...sens].filter((s) => Number.isFinite(s.perMm)).sort((a, b) => Math.abs(b.perMm) - Math.abs(a.perMm)).slice(0, 8)
    : null;
  const rankedMax = ranked && ranked.length ? Math.abs(ranked[0].perMm) : 0;

  return (
    <div className="panel-body">
      {props.hasBaseline && (
        <section className="block notice">
          <p>The optimized points are in the model. The earlier design is shown as a grey outline and a dashed line.</p>
          <div className="button-row">
            <button type="button" className="button" onClick={props.onUndo}>
              Restore earlier design
            </button>
            <button type="button" className="button button-quiet" onClick={props.onHideBaseline}>
              Hide comparison
            </button>
          </div>
        </section>
      )}

      <section className="block">
        <h2>Goal</h2>
        <div className="sentence">
          <Pick
            label="Minimize or maximize"
            value={opt.objective.goal}
            options={[
              { value: 'min', label: 'Minimize' },
              { value: 'max', label: 'Maximize' },
            ]}
            onChange={(v) => setOpt((o) => ({ ...o, objective: { ...o.objective, goal: v as 'min' | 'max' } }))}
          />
          <span>the</span>
          <Pick
            label="Which summary of the quantity"
            value={opt.objective.aggregate}
            options={AGG_OPTIONS}
            onChange={(v) => setOpt((o) => ({ ...o, objective: { ...o.objective, aggregate: v as Aggregate } }))}
          />
          <span>of</span>
          <Pick
            label="Quantity to improve"
            value={opt.objective.metric}
            options={metrics}
            onChange={(v) => setOpt((o) => ({ ...o, objective: { ...o.objective, metric: v } }))}
          />
        </div>
        <p className="now">
          Now: <strong>{fmt(objectiveNow)}</strong> {objUnit}
        </p>
      </section>

      <section className="block">
        <h2>Coordinates the optimizer may move</h2>
        {opt.variables.length === 0 && <p className="hint">None yet. Add a point coordinate and the range it may take.</p>}
        <ul className="rows">
          {opt.variables.map((v, i) => {
            const set = (patch: Partial<typeof v>) =>
              setOpt((o) => ({ ...o, variables: o.variables.map((q, k) => (k === i ? { ...q, ...patch } : q)) }));
            const current = model.points.find((p) => p.id === v.point)?.pos[v.axis];
            return (
              <li key={i} className="var-row">
                <div className="row">
                  <Pick label="Point" className="grow" value={v.point} options={pointOptions} onChange={(point) => set({ point })} />
                  <Pick
                    label="Axis"
                    value={String(v.axis)}
                    options={[0, 1, 2].map((a) => ({ value: String(a), label: AXIS_NAME[a] }))}
                    onChange={(a) => set({ axis: Number(a) as 0 | 1 | 2 })}
                  />
                  <RemoveButton
                    label="Remove this coordinate"
                    onClick={() => setOpt((o) => ({ ...o, variables: o.variables.filter((_, k) => k !== i) }))}
                  />
                </div>
                <div className="row">
                  <span className="field-label">from</span>
                  <Num label={`${pointName(v.point)} ${AXIS_NAME[v.axis]} lowest (mm)`} value={v.min} onChange={(min) => set({ min })} />
                  <span className="field-label">to</span>
                  <Num label={`${pointName(v.point)} ${AXIS_NAME[v.axis]} highest (mm)`} value={v.max} onChange={(max) => set({ max })} />
                  <span className={`current ${current !== undefined && (current < Math.min(v.min, v.max) || current > Math.max(v.min, v.max)) ? 'is-out' : ''}`}>
                    {current === undefined ? '' : `mm, now ${fmt(current)}`}
                  </span>
                </div>
              </li>
            );
          })}
        </ul>
        <button
          type="button"
          className="add"
          disabled={model.points.length === 0}
          onClick={() =>
            setOpt((o) => {
              const point = props.selectedPoint ?? model.points[0].id;
              const usedAxes = o.variables.filter((v) => v.point === point).map((v) => v.axis);
              const axis = ([0, 2, 1] as const).find((a) => !usedAxes.includes(a)) ?? 0;
              const at = model.points.find((p) => p.id === point)?.pos[axis] ?? 0;
              return { ...o, variables: [...o.variables, { point, axis, min: Math.round(at - 50), max: Math.round(at + 50) }] };
            })
          }
        >
          Add coordinate{props.selectedPoint ? ` of ${pointName(props.selectedPoint)}` : ''}
        </button>
        <p className="hint">Select a point in the 3D view, then add its coordinates here.</p>
      </section>

      <section className="block">
        <h2>Limits to respect</h2>
        {opt.constraints.length === 0 && <p className="hint">None. Add one to keep a stroke, a swing or another force within bounds.</p>}
        <ul className="rows">
          {opt.constraints.map((c, i) => {
            const set = (patch: Partial<typeof c>) =>
              setOpt((o) => ({ ...o, constraints: o.constraints.map((q, k) => (k === i ? { ...q, ...patch } : q)) }));
            const now = aggregate(result, c.metric, c.aggregate);
            const met = Number.isFinite(now) && (c.op === '<=' ? now <= c.limit * (1 + 1e-6) + 1e-12 : now >= c.limit * (1 - 1e-6) - 1e-12);
            return (
              <li key={i} className="row row-wrap">
                <Pick label="Summary" value={c.aggregate} options={AGG_OPTIONS} onChange={(v) => set({ aggregate: v as Aggregate })} />
                <span className="field-label">of</span>
                <Pick label="Quantity" className="grow" value={c.metric} options={metrics} onChange={(metric) => set({ metric })} />
                <Pick
                  label="At most or at least"
                  value={c.op}
                  options={[
                    { value: '<=', label: 'at most' },
                    { value: '>=', label: 'at least' },
                  ]}
                  onChange={(v) => set({ op: v as '<=' | '>=' })}
                />
                <Num label="Limit value" value={c.limit} step={0.1} onChange={(limit) => set({ limit })} />
                <span className={`chip ${met ? 'chip-good' : 'chip-crit'}`}>now {fmt(now)}</span>
                <RemoveButton
                  label="Remove this limit"
                  onClick={() => setOpt((o) => ({ ...o, constraints: o.constraints.filter((_, k) => k !== i) }))}
                />
              </li>
            );
          })}
        </ul>
        <button
          type="button"
          className="add"
          disabled={result.series.length === 0}
          onClick={() =>
            setOpt((o) => {
              const s = result.series.find((x) => x.group === 'geometry') ?? result.series[0];
              const now = aggregate(result, s.key, 'range');
              return { ...o, constraints: [...o.constraints, { metric: s.key, aggregate: 'range', op: '<=', limit: Number.isFinite(now) ? Math.ceil(now) : 0 }] };
            })
          }
        >
          Add limit
        </button>
      </section>

      <section className="block">
        <div className="button-row">
          {running ? (
            <button type="button" className="button" onClick={stop}>
              Stop
            </button>
          ) : (
            <button type="button" className="button button-primary" disabled={!canRun} onClick={start}>
              Optimize points
            </button>
          )}
          {running && progress && (
            <span className="progress" role="status">
              <progress value={progress.evaluations} max={progress.budget} />
              {progress.evaluations} designs tried, best {fmt(progress.best.objective)} {objUnit}
            </span>
          )}
        </div>
        {!canRun && !running && <p className="hint">{whyNot}</p>}

        {done && (
          <div className="outcome">
            {improved ? (
              <>
                <p className="headline">
                  {labelOf(opt.objective.metric)}, {AGGREGATE_LABEL[opt.objective.aggregate]}:{' '}
                  <span className="was">{fmt(done.initial.objective)}</span> to <strong>{fmt(done.best.objective)}</strong> {objUnit}{' '}
                  <span className="delta">{percentChange(done.initial.objective, done.best.objective)}</span>
                </p>
                {!done.initial.feasible && done.initial.reachable && (
                  <p className="hint">The starting design did not meet every limit, so the comparison is with a design that was not allowed.</p>
                )}
                <table className="values">
                  <thead>
                    <tr>
                      <th>Coordinate</th>
                      <th className="n">Was</th>
                      <th className="n">New</th>
                      <th className="n">Moved</th>
                    </tr>
                  </thead>
                  <tbody>
                    {opt.variables.map((v, i) => {
                      const atBound = Math.abs(done.best.x[i] - v.min) < 0.005 || Math.abs(done.best.x[i] - v.max) < 0.005;
                      return (
                        <tr key={i}>
                          <td>
                            {pointName(v.point)} {AXIS_NAME[v.axis]}
                            {atBound && <span className="tag" title="The best value is at the edge of the range you allowed. A wider range may do better."> at edge of range</span>}
                          </td>
                          <td className="n">{fmt(done.initial.x[i])}</td>
                          <td className="n">{fmt(done.best.x[i])}</td>
                          <td className="n">{fmt(done.best.x[i] - done.initial.x[i])}</td>
                        </tr>
                      );
                    })}
                  </tbody>
                </table>
                {opt.constraints.length > 0 && (
                  <ul className="chips">
                    {opt.constraints.map((c, i) => (
                      <li key={i} className="chip chip-good">
                        {labelOf(c.metric)} {c.aggregate}: {fmt(done.best.constraintValues[i])} ({c.op === '<=' ? 'at most' : 'at least'} {fmt(c.limit)})
                      </li>
                    ))}
                  </ul>
                )}
                <div className="button-row">
                  <button type="button" className="button button-primary" onClick={() => props.onApply(done.best.x)}>
                    Use these points
                  </button>
                  <button type="button" className="button button-quiet" onClick={() => setProgress(null)}>
                    Discard
                  </button>
                </div>
              </>
            ) : done.best.feasible ? (
              <p className="hint">No better design was found inside the ranges. The current points are already the best of {done.evaluations} designs tried.</p>
            ) : (
              <p className="issue issue-warning">
                No design inside the ranges reaches the whole range of motion and meets every limit. Widen a range or relax a limit.
              </p>
            )}
          </div>
        )}
      </section>

      <section className="block">
        <h2>Which coordinates matter most</h2>
        <p className="hint">How much the goal quantity changes when a point moves 1 mm along one axis, for every point in the model.</p>
        <button type="button" className="add" disabled={!result.ok || !Number.isFinite(objectiveNow)} onClick={() => setSens(sensitivities(model))}>
          Rank coordinates
        </button>
        {ranked && ranked.length > 0 && (
          <table className="values sens">
            <tbody>
              {ranked.map((s) => (
                <tr key={`${s.point}-${s.axis}`}>
                  <td>
                    {pointName(s.point)} {AXIS_NAME[s.axis]}
                  </td>
                  <td className="bar-cell">
                    <span className="bar" style={{ width: `${rankedMax > 0 ? (Math.abs(s.perMm) / rankedMax) * 100 : 0}%` }} />
                  </td>
                  <td className="n">
                    {s.perMm > 0 ? '+' : ''}
                    {fmt(s.perMm)}
                  </td>
                  <td className="unit">{objUnit} per mm</td>
                </tr>
              ))}
            </tbody>
          </table>
        )}
      </section>
    </div>
  );
}
