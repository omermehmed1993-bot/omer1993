import { useEffect, useRef, useState } from 'react';
import {
  AGGREGATE_LABEL,
  CLEARANCE_KEY,
  aggregate,
  applyDesign,
  limitMet,
  optimize,
  sensitivityOf,
  type Aggregate,
  type DesignVar,
  type Model,
  type OptConfig,
  type OptProgress,
  type Point,
  type Sensitivity,
  type SweepResult,
} from '../core';
import { Num, Pick, RemoveButton, type Option } from './fields';
import { AXIS_NAME, fmt, percentChange } from './format';
import { RepeatCheck, ToleranceCheck } from './ConfidencePanel';
import { seriesOptions, stopsText } from './MotionPanel';

const NOT_UNIQUE_HERE =
  'This value is one of several possible answers in this model, so it cannot be used here. See the note under Motion and forces.';

type Update = (fn: (m: Model) => Model) => void;

const AGG_OPTIONS: Option[] = (Object.keys(AGGREGATE_LABEL) as Aggregate[]).map((a) => ({
  value: a,
  label: AGGREGATE_LABEL[a],
}));

/**
 * A new limit on this quantity. The clearance between parts is kept at or above zero (no overlap);
 * any other quantity starts as its present range, at most.
 */
function newLimit(result: SweepResult, key: string): OptConfig['constraints'][number] {
  if (key === CLEARANCE_KEY) return { metric: key, aggregate: 'min', op: '>=', limit: 0 };
  const now = aggregate(result, key, 'range');
  return { metric: key, aggregate: 'range', op: '<=', limit: Number.isFinite(now) ? Math.ceil(now) : 0 };
}

export function OptimizePanel(props: {
  model: Model;
  update: Update;
  result: SweepResult;
  selectedPoint: string | null;
  hasBaseline: boolean;
  onApply: (points: Point[]) => void;
  onUndo: () => void;
  onHideBaseline: () => void;
}) {
  const { model, update, result } = props;
  const opt = model.optimization;
  const setOpt = (fn: (o: OptConfig) => OptConfig) => update((m) => ({ ...m, optimization: fn(m.optimization) }));
  const metrics = seriesOptions(result);
  const unitOf = (key: string) => result.series.find((s) => s.key === key)?.unit ?? '';
  // A ratio of two values of the same quantity has no unit.
  const unitFor = (key: string, agg: Aggregate) => (agg === 'ratio' ? '' : unitOf(key));
  const withUnit = (v: number, unit: string) => (unit ? `${fmt(v)} ${unit}` : fmt(v));
  const labelOf = (key: string) => result.series.find((s) => s.key === key)?.label ?? 'a quantity that no longer exists';
  const pointOptions: Option[] = model.points.map((p) => ({ value: p.id, label: p.name }));
  const pointName = (id: string) => model.points.find((p) => p.id === id)?.name ?? '(deleted point)';

  const [progress, setProgress] = useState<OptProgress | null>(null);
  const [running, setRunning] = useState(false);
  const [stoppedEarly, setStoppedEarly] = useState(false);
  const [cancelled, setCancelled] = useState(false);
  const [runVars, setRunVars] = useState<DesignVar[]>([]);
  const [sens, setSens] = useState<Sensitivity[] | null>(null);
  const [sensWork, setSensWork] = useState<{ done: number; total: number } | null>(null);
  const runFor = useRef<Model | null>(null);
  const runModel = useRef<Model | null>(null);
  const timer = useRef<number | null>(null);
  const sensTimer = useRef<number | null>(null);

  const stop = () => {
    if (timer.current !== null) window.clearTimeout(timer.current);
    timer.current = null;
    setRunning(false);
  };
  const stopSens = () => {
    if (sensTimer.current !== null) window.clearTimeout(sensTimer.current);
    sensTimer.current = null;
    setSensWork(null);
  };
  // A result belongs to the model it was computed for: drop it when the model changes.
  useEffect(() => {
    if (runFor.current && runFor.current !== model) {
      if (timer.current !== null) setCancelled(true);
      stop();
      setProgress(null);
      setStoppedEarly(false);
      runFor.current = null;
    }
    stopSens();
    setSens(null);
  }, [model]);
  useEffect(
    () => () => {
      stop();
      stopSens();
    },
    [],
  );

  // Coordinate rows: a row without a point or with a reversed range stops the run; a row that
  // repeats an earlier one is marked and left out of the run.
  const rowProblems = opt.variables.map((v, i) => {
    if (!model.points.some((p) => p.id === v.point)) return { block: true, text: 'Choose a point.' };
    if (opt.variables.slice(0, i).some((q) => q.point === v.point && q.axis === v.axis))
      return { block: false, text: 'Already listed above. This row is not used.' };
    if (v.min > v.max) return { block: true, text: 'The first value is above the second. Swap them.' };
    return null;
  });
  const blocking = rowProblems.filter((p) => p?.block).length;
  // A goal or limit on a value that is not unique cannot be optimized: the solver picks one answer of many.
  const notUnique = new Set(result.analysis?.notUnique ?? []);
  const goalNotUnique = notUnique.has(opt.objective.metric);
  const limitsNotUnique = opt.constraints.filter((c) => notUnique.has(c.metric)).length;
  const ambiguous = (goalNotUnique ? 1 : 0) + limitsNotUnique;
  // A limit on a quantity the model no longer has can never be met: it stops the run until it is changed or removed.
  const known = new Set(result.series.map((x) => x.key));
  const limitsMissing = result.ok ? opt.constraints.filter((c) => !known.has(c.metric)).length : 0;
  const hasStops = result.travel.length > 0;
  const usedVars = opt.variables.filter((_, i) => !rowProblems[i]);

  const start = () => {
    stop();
    runFor.current = model;
    const m: Model = { ...model, optimization: { ...model.optimization, variables: usedVars } };
    runModel.current = m;
    setRunVars(usedVars);
    setStoppedEarly(false);
    setCancelled(false);
    const it = optimize(m);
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
  const metricKnown = result.series.some((s) => s.key === opt.objective.metric);
  const canRun = result.ok && usedVars.length > 0 && blocking === 0 && ambiguous === 0 && limitsMissing === 0 && Number.isFinite(objectiveNow);
  const whyNot = !result.ok
    ? 'Fix the problems listed under Motion first: the mechanism has to reach its whole range with the loads held.'
    : opt.variables.length === 0
      ? 'Add at least one coordinate the optimizer may move.'
      : blocking > 0
        ? `Fix the coordinate${blocking === 1 ? '' : 's'} marked above first.`
        : usedVars.length === 0
          ? 'Add at least one coordinate the optimizer may move.'
          : ambiguous > 0
            ? `Choose another quantity for the ${goalNotUnique && limitsNotUnique > 0 ? 'goal and the limits' : goalNotUnique ? 'goal' : limitsNotUnique === 1 ? 'limit' : 'limits'} marked above: ${ambiguous === 1 ? 'its value is' : 'their values are'} not unique in this model.`
            : !Number.isFinite(objectiveNow)
              ? 'Choose a quantity to improve.'
              : limitsMissing > 0
                ? `Choose a quantity for the limit${limitsMissing === 1 ? '' : 's'} marked above, or remove ${limitsMissing === 1 ? 'it' : 'them'}.`
                : '';
  const reached = result.steps.filter((st) => st.ok).length;

  // A finished run, or one stopped by the user: both show the best design found.
  const done = progress && (progress.done || (stoppedEarly && !running)) ? progress : null;
  const relChange = done
    ? Math.abs(done.best.objective - done.initial.objective) / Math.max(Math.abs(done.initial.objective), 1e-12)
    : 0;
  // Below 0.05 % the change is noise, not an improvement.
  const improved =
    done && done.best.feasible && done.best !== done.initial && (!done.initial.feasible || !done.initial.reachable || relChange >= 5e-4);
  // A design that was not allowed can have a better goal than the best allowed one: that is not a gain.
  const worse =
    !!done &&
    (opt.objective.goal === 'min' ? done.best.objective > done.initial.objective : done.best.objective < done.initial.objective);
  const ratio = done ? Math.abs(done.best.objective) / Math.abs(done.initial.objective) : 1;
  const extreme = !!improved && Number.isFinite(ratio) && ratio > 0 && (ratio > 100 || ratio < 0.01);
  const objUnit = unitFor(opt.objective.metric, opt.objective.aggregate);

  // Point and axis for "Add coordinate": the first of X, Y, Z of that point not yet listed.
  const addPoint =
    props.selectedPoint && model.points.some((p) => p.id === props.selectedPoint) ? props.selectedPoint : (model.points[0]?.id ?? null);
  const addAxis = addPoint
    ? ([0, 1, 2] as const).find((a) => !opt.variables.some((v) => v.point === addPoint && v.axis === a))
    : undefined;

  // How much the goal changes per mm, one coordinate at a time so the page stays responsive.
  const rankCoordinates = () => {
    stopSens();
    const m = model;
    const jobs = m.points.flatMap((p) => ([0, 1, 2] as const).map((axis) => ({ point: p.id, axis })));
    const out: Sensitivity[] = [];
    if (jobs.length === 0) return;
    let k = 0;
    setSens(null);
    setSensWork({ done: 0, total: jobs.length });
    const slice = () => {
      const t0 = performance.now();
      do {
        out.push(sensitivityOf(m, jobs[k].point, jobs[k].axis));
        k++;
      } while (k < jobs.length && performance.now() - t0 < 12);
      if (k < jobs.length) {
        setSensWork({ done: k, total: jobs.length });
        sensTimer.current = window.setTimeout(slice, 0);
      } else {
        sensTimer.current = null;
        setSensWork(null);
        setSens(out);
      }
    };
    sensTimer.current = window.setTimeout(slice, 0);
  };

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
            onChange={(v) =>
              setOpt((o) => ({
                ...o,
                // The useful goal for the clearance between parts: make its lowest value as large as possible.
                objective: v === CLEARANCE_KEY && o.objective.metric !== v ? { metric: v, aggregate: 'min', goal: 'max' } : { ...o.objective, metric: v },
              }))
            }
          />
        </div>
        {!opt.objective.metric || (!metricKnown && result.series.length > 0) ? (
          <p className="now now-missing">
            Choose a quantity to improve.
            {opt.objective.metric === CLEARANCE_KEY
              ? ' There is no clearance to measure: give at least two parts a bar radius under Bodies.'
              : opt.objective.metric
                ? ' The one chosen before is no longer in the model.'
                : ''}
          </p>
        ) : goalNotUnique ? (
          <p className="row-problem" role="status">
            {NOT_UNIQUE_HERE}
          </p>
        ) : (
          <p className="now">
            Now: <strong>{fmt(objectiveNow)}</strong> {objUnit}
            {reached === 0 && result.steps.length > 0 && <span className="qualifier"> (no position of the range was reached)</span>}
            {reached > 0 && reached < result.steps.length && (
              <span className="qualifier">
                {' '}
                (from the {reached} of {result.steps.length} positions reached)
              </span>
            )}
          </p>
        )}
      </section>

      <section className="block">
        <h2>Coordinates the optimizer may move</h2>
        {opt.variables.length === 0 && <p className="hint">None yet. Add a point coordinate and the range it may take.</p>}
        <ul className="rows">
          {opt.variables.map((v, i) => {
            const set = (patch: Partial<typeof v>) =>
              setOpt((o) => ({ ...o, variables: o.variables.map((q, k) => (k === i ? { ...q, ...patch } : q)) }));
            const current = model.points.find((p) => p.id === v.point)?.pos[v.axis];
            const problem = rowProblems[i];
            return (
              <li key={i} className={`var-row ${problem ? 'is-invalid' : ''}`}>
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
                <div className="row row-wrap">
                  <span className="field-label">from</span>
                  <Num
                    label={`${pointName(v.point)} ${AXIS_NAME[v.axis]} lowest (mm)`}
                    className={problem && v.min > v.max ? 'is-invalid' : ''}
                    hint
                    value={v.min}
                    onChange={(min) => set({ min })}
                  />
                  <span className="field-label">to</span>
                  <Num
                    label={`${pointName(v.point)} ${AXIS_NAME[v.axis]} highest (mm)`}
                    className={problem && v.min > v.max ? 'is-invalid' : ''}
                    hint
                    value={v.max}
                    onChange={(max) => set({ max })}
                  />
                  <span className={`current ${current !== undefined && (current < Math.min(v.min, v.max) || current > Math.max(v.min, v.max)) ? 'is-out' : ''}`}>
                    {current === undefined ? '' : `mm, now ${fmt(current)}`}
                  </span>
                </div>
                {problem && (
                  <p className={problem.block ? 'row-problem' : 'row-problem is-note'} role="status">
                    {problem.text}
                  </p>
                )}
              </li>
            );
          })}
        </ul>
        <button
          type="button"
          className="add"
          disabled={addPoint === null || addAxis === undefined}
          onClick={() =>
            setOpt((o) => {
              if (addPoint === null) return o;
              // Recheck against the latest list, so a quick second click takes the next axis.
              const axis = ([0, 1, 2] as const).find((a) => !o.variables.some((v) => v.point === addPoint && v.axis === a));
              if (axis === undefined) return o;
              const at = model.points.find((p) => p.id === addPoint)?.pos[axis] ?? 0;
              return { ...o, variables: [...o.variables, { point: addPoint, axis, min: Math.round(at - 50), max: Math.round(at + 50) }] };
            })
          }
        >
          {addPoint && addAxis !== undefined ? `Add ${pointName(addPoint)} ${AXIS_NAME[addAxis]}` : 'Add coordinate'}
        </button>
        <p className="hint">
          {addPoint && addAxis === undefined
            ? `X, Y and Z of ${pointName(addPoint)} are all listed. Select another point in the 3D view or the Points table.`
            : 'Select a point in the 3D view, then add its coordinates here.'}
        </p>
      </section>

      <section className="block">
        <h2>Limits to respect</h2>
        {opt.constraints.length === 0 && <p className="hint">None. Add one to keep a stroke, a swing or another force within bounds.</p>}
        <ul className="rows">
          {opt.constraints.map((c, i) => {
            const set = (patch: Partial<typeof c>) =>
              setOpt((o) => ({ ...o, constraints: o.constraints.map((q, k) => (k === i ? { ...q, ...patch } : q)) }));
            const now = aggregate(result, c.metric, c.aggregate);
            const met = limitMet(now, c.op, c.limit);
            return (
              <li key={i} className="row row-wrap">
                <Pick label="Summary" value={c.aggregate} options={AGG_OPTIONS} onChange={(v) => set({ aggregate: v as Aggregate })} />
                <span className="field-label">of</span>
                <Pick
                  label="Quantity"
                  className="grow"
                  value={c.metric}
                  options={metrics}
                  onChange={(metric) => (metric === CLEARANCE_KEY && c.metric !== metric ? set(newLimit(result, metric)) : set({ metric }))}
                />
                <Pick
                  label="At most or at least"
                  value={c.op}
                  options={[
                    { value: '<=', label: 'at most' },
                    { value: '>=', label: 'at least' },
                  ]}
                  onChange={(v) => set({ op: v as '<=' | '>=' })}
                />
                <Num label="Limit value" hint value={c.limit} step={0.1} onChange={(limit) => set({ limit })} />
                {known.has(c.metric) && (
                  <span className={`chip ${notUnique.has(c.metric) ? '' : met ? 'chip-good' : 'chip-crit'}`}>
                    now {withUnit(now, unitFor(c.metric, c.aggregate))}
                  </span>
                )}
                <RemoveButton
                  label="Remove this limit"
                  onClick={() => setOpt((o) => ({ ...o, constraints: o.constraints.filter((_, k) => k !== i) }))}
                />
                {notUnique.has(c.metric) && (
                  <p className="row-problem" role="status">
                    {NOT_UNIQUE_HERE}
                  </p>
                )}
                {result.ok && !known.has(c.metric) && (
                  <p className="row-problem" role="status">
                    {c.metric === CLEARANCE_KEY
                      ? 'There is no clearance to measure: fewer than two parts have a radius, or nothing of them lies outside the joints they share. Give the parts a bar radius under Bodies, or remove this limit.'
                      : 'Choose a quantity. The one chosen before is no longer in the model.'}
                  </p>
                )}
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
              return { ...o, constraints: [...o.constraints, newLimit(result, s.key)] };
            })
          }
        >
          Add limit
        </button>
        {hasStops && (
          <>
            <p className="hint stops-note">Travel stops set on joints and actuators are always respected.</p>
            <ul className="chips" aria-label="Travel stops">
              {result.travel.map((t) => (
                <li key={t.key} className={`chip ${t.count > 0 ? 'chip-warn' : 'chip-good'}`}>
                  {t.label}: {fmt(t.low)} to {fmt(t.high)} {t.unit}, {stopsText(t)}
                </li>
              ))}
            </ul>
          </>
        )}
      </section>

      <section className="block">
        <div className="button-row">
          {running ? (
            <button
              type="button"
              className="button"
              onClick={() => {
                stop();
                setStoppedEarly(true);
              }}
            >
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
              {progress.evaluations} designs tried, best {withUnit(progress.best.objective, objUnit)}
            </span>
          )}
          {!canRun && !running && <span className="hint">{whyNot}</span>}
        </div>
        {cancelled && !running && <p className="hint">The last run was cancelled because the model changed.</p>}
        {done && stoppedEarly && (
          <p className="hint">The search was stopped early after {done.evaluations} designs. This is the best design found until then.</p>
        )}

        {done && (
          <div className="outcome">
            {improved ? (
              <>
                <p className="headline">
                  {labelOf(opt.objective.metric)}, {AGGREGATE_LABEL[opt.objective.aggregate]}:{' '}
                  <span className="was">{fmt(done.initial.objective)}</span> to <strong>{fmt(done.best.objective)}</strong> {objUnit}{' '}
                  <span className={worse ? 'delta delta-plain' : 'delta'}>{percentChange(done.initial.objective, done.best.objective)}</span>
                </p>
                {extreme && (
                  <p className="issue issue-warning">
                    The goal changed by more than a factor of 100. The mechanism is probably at or next to a locked (dead-centre)
                    position, where forces grow without limit. Check the motion before using these points.
                  </p>
                )}
                {!done.initial.feasible && done.initial.reachable && (
                  <p className="hint">
                    The starting design did not meet every limit{done.initial.pastStops > 0 ? ' or went past a travel stop' : ''}, so the
                    comparison is with a design that was not allowed.
                  </p>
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
                    {runVars.map((v, i) => {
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
                {(opt.constraints.length > 0 || hasStops) && (
                  <ul className="chips">
                    {hasStops && (
                      <li className={`chip ${done.best.pastStops === 0 ? 'chip-good' : 'chip-crit'}`}>
                        {done.best.pastStops === 0 ? 'Travel stops respected' : `Past a travel stop at ${done.best.pastStops} positions`}
                      </li>
                    )}
                    {opt.constraints.map((c, i) => {
                      const u = unitFor(c.metric, c.aggregate);
                      return (
                        <li key={i} className="chip chip-good">
                          {AGGREGATE_LABEL[c.aggregate]} of {labelOf(c.metric)}: {withUnit(done.best.constraintValues[i], u)},{' '}
                          {c.op === '<=' ? 'at most' : 'at least'} {withUnit(c.limit, u)}
                        </li>
                      );
                    })}
                  </ul>
                )}
                <div className="button-row">
                  <button type="button" className="button button-primary" onClick={() => runModel.current && props.onApply(applyDesign(runModel.current, done.best.x).points)}>
                    Use these points
                  </button>
                  <button type="button" className="button button-quiet" onClick={() => setProgress(null)}>
                    Discard
                  </button>
                </div>
              </>
            ) : done.best.feasible ? (
              <p className="hint">
                No better design was found inside the ranges. The current points are already the best of {done.evaluations} designs
                tried{stoppedEarly ? ' before the search was stopped' : ''}.
              </p>
            ) : (
              <p className="issue issue-warning">
                {hasStops
                  ? `No design inside the ranges reaches the whole range of motion, meets every limit and stays within the travel stops${done.best.pastStops > 0 ? ` (the best one found passes a stop at ${done.best.pastStops} position${done.best.pastStops === 1 ? '' : 's'})` : ''}. Widen a range, relax a limit or move a travel stop.`
                  : 'No design inside the ranges reaches the whole range of motion and meets every limit. Widen a range or relax a limit.'}
              </p>
            )}
            {done.done && done.best.feasible && runModel.current && (
              <RepeatCheck
                model={runModel.current}
                vars={runVars}
                run={done}
                unit={objUnit}
                pointName={pointName}
                onUse={(x) => runModel.current && props.onApply(applyDesign(runModel.current, x).points)}
              />
            )}
          </div>
        )}
      </section>

      <section className="block">
        <h2>Which coordinates matter most</h2>
        <p className="hint">How much the goal quantity changes when a point moves 1 mm along one axis, for every point in the model.</p>
        <div className="button-row">
          {sensWork ? (
            <>
              <button type="button" className="add" onClick={stopSens}>
                Stop ranking
              </button>
              <span className="progress" role="status">
                <progress value={sensWork.done} max={sensWork.total} />
                Working… {sensWork.done} of {sensWork.total} coordinates
              </span>
            </>
          ) : (
            <button type="button" className="add" disabled={!result.ok || !Number.isFinite(objectiveNow)} onClick={rankCoordinates}>
              Rank coordinates
            </button>
          )}
        </div>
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

      <ToleranceCheck model={model} result={result} unit={objUnit} ready={result.ok && Number.isFinite(objectiveNow)} pointName={pointName} />
    </div>
  );
}
