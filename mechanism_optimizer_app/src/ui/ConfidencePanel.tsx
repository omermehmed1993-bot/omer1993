// How far an optimized design can be trusted: the search repeated from other
// starting designs, and the effect of manufacturing tolerance on the goal.
import { useEffect, useRef, useState } from 'react';
import {
  AGGREGATE_LABEL,
  GOAL_MATCH,
  repeatOptimize,
  toleranceStudy,
  type DesignVar,
  type Evaluation,
  type Model,
  type OptProgress,
  type RepeatProgress,
  type SweepResult,
  type ToleranceProgress,
} from '../core';
import { Num } from './fields';
import { AXIS_NAME, fmt, percentChange, percentOf } from './format';

/** Runs a generator in short slices so the page stays usable; keeps the last value it yielded. */
function useSliced<Y>() {
  const timer = useRef<number | null>(null);
  const [last, setLast] = useState<Y | null>(null);
  const [running, setRunning] = useState(false);
  const stop = () => {
    if (timer.current !== null) window.clearTimeout(timer.current);
    timer.current = null;
    setRunning(false);
  };
  const start = (it: Generator<Y, unknown>) => {
    stop();
    setLast(null);
    setRunning(true);
    const slice = () => {
      const t0 = performance.now();
      let latest: Y | null = null;
      for (;;) {
        const r = it.next();
        if (r.done) {
          if (latest !== null) setLast(latest);
          timer.current = null;
          setRunning(false);
          return;
        }
        latest = r.value;
        if (performance.now() - t0 > 30) break;
      }
      setLast(latest);
      timer.current = window.setTimeout(slice, 0);
    };
    timer.current = window.setTimeout(slice, 0);
  };
  const clear = () => {
    stop();
    setLast(null);
  };
  useEffect(() => stop, []);
  return { last, running, start, stop, clear };
}

/** Seeds of the further searches; the run that is already shown used seed 1. */
const SEEDS = [2, 3, 4, 5];

/**
 * The search repeated from other random starting designs. Shows how many of the searches agree
 * and every distinct design a search closed in on, each of which can be taken over.
 */
export function RepeatCheck(props: {
  /** The model the optimization ran on. */
  model: Model;
  vars: DesignVar[];
  /** The finished search whose result is shown above this report. */
  run: OptProgress;
  unit: string;
  pointName: (id: string) => string;
  onUse: (x: number[]) => void;
}) {
  const { model, vars, run, unit } = props;
  const shown: Evaluation = run.best;
  const work = useSliced<RepeatProgress>();
  const [open, setOpen] = useState<number | null>(null);
  // A report belongs to the run it was made for.
  useEffect(() => {
    work.clear();
    setOpen(null);
  }, [model]);
  const report = work.last?.report ?? null;
  const withUnit = (v: number) => (unit ? `${fmt(v)} ${unit}` : fmt(v));
  const n = SEEDS.length + 1; // with the search already shown
  const goal = model.optimization.objective.goal;
  // The search shown above is the first of the repeats: how far its goal is behind the best of all of them.
  const shownBehind = report && report.best.feasible ? report.behind[0] : 0;

  return (
    <div className="confidence">
      <h3>Is this the best design?</h3>
      <p className="hint">
        The search starts from random designs, so it can end at a design that is only the best in its neighbourhood. Repeating it from{' '}
        {SEEDS.length} other sets of starts shows whether it ends at the same place. It takes about {SEEDS.length} times as long as the run
        above.
      </p>
      <div className="button-row">
        {work.running ? (
          <>
            <button type="button" className="add" onClick={work.clear}>
              Stop
            </button>
            {work.last && (
              <span className="progress" role="status">
                <progress value={work.last.evaluations} max={Math.max(work.last.budget, 1)} />
                Search {work.last.repeat + 1} of {work.last.repeats}, {work.last.evaluations} designs tried
              </span>
            )}
          </>
        ) : (
          <button type="button" className="add" onClick={() => work.start(repeatOptimize(model, SEEDS, run))}>
            {report ? 'Repeat the check' : 'Check with other starting designs'}
          </button>
        )}
      </div>
      {report && !report.best.feasible && (
        <p className="issue issue-warning">None of the {n} searches found a design that reaches the whole range and meets every limit.</p>
      )}
      {report && report.best.feasible && (
        <>
          <ul className="chips" aria-label="Agreement between the searches">
            <li className={`chip ${report.sameGoal === n ? 'chip-good' : 'chip-warn'}`}>
              {report.sameGoal} of {n} searches reached the best goal
            </li>
            <li className={`chip ${report.sameDesign === n ? 'chip-good' : ''}`}>
              {report.sameDesign} of {n} ended at the same design
            </li>
          </ul>
          <p className="hint">
            {report.sameGoal === n && report.sameDesign === n
              ? 'Every search ended at the same design. That makes a better design inside the ranges unlikely, though it is not a proof.'
              : report.sameGoal === n
                ? 'Every search reached the same goal value (within 0.5 %), but not at the same design: several designs are equally good, so the choice between them is free.'
                : `The searches do not agree: ${n - report.sameGoal} of the ${n} ended at a design that is worse than the best one found. The goal has several local best designs inside the ranges, listed below. Take the best one as a good design, not as the proven best; narrower ranges make the search more repeatable.`}
          </p>
          {shownBehind > GOAL_MATCH && (
            <p className="issue issue-warning">
              One of the other searches found a better design than the one shown above: {withUnit(report.best.objective)} instead of{' '}
              {withUnit(shown.objective)}. It is the first in the list.
            </p>
          )}
          {report.optima.length > 0 && (
            <table className="values optima">
              <caption>
                Designs the searches closed in on ({AGGREGATE_LABEL[model.optimization.objective.aggregate]}, {goal === 'min' ? 'lower' : 'higher'} is
                better)
              </caption>
              <thead>
                <tr>
                  <th>Design</th>
                  <th className="n">Goal</th>
                  <th className="n">Behind best</th>
                  <th className="n">Final answer of</th>
                  <th />
                </tr>
              </thead>
              <tbody>
                {report.optima.slice(0, 6).map((o, k) => (
                  <OptimumRows
                    key={k}
                    index={k}
                    open={open === k}
                    onToggle={() => setOpen(open === k ? null : k)}
                    goal={withUnit(o.design.objective)}
                    behind={k === 0 ? 'best' : o.behind <= GOAL_MATCH ? 'as good' : `${percentOf(o.behind)} worse`}
                    ended={o.repeats > 0 ? `${o.repeats} of ${n} searches` : 'none'}
                    coords={vars.map((v, i) => `${props.pointName(v.point)} ${AXIS_NAME[v.axis]} ${fmt(o.design.x[i])}`)}
                    searches={o.searches}
                    final={o.repeats > 0}
                    onUse={() => props.onUse(o.design.x)}
                  />
                ))}
              </tbody>
            </table>
          )}
          {report.optima.length > 6 && <p className="hint">and {report.optima.length - 6} more, each worse than these.</p>}
          <p className="hint">
            Two designs count as the same when every coordinate differs by less than 2 % of its range, two goals as equally good within
            0.5 %. Each search is several local searches; the list also holds designs that only a local search closed in on.{' '}
            {report.evaluations} designs were tried in all.
          </p>
        </>
      )}
    </div>
  );
}

function OptimumRows(props: {
  index: number;
  open: boolean;
  onToggle: () => void;
  goal: string;
  behind: string;
  ended: string;
  coords: string[];
  searches: number;
  /** Whether a search gave this design as its final answer. */
  final: boolean;
  onUse: () => void;
}) {
  return (
    <>
      <tr>
        <td>
          <button type="button" className="link" aria-expanded={props.open} onClick={props.onToggle}>
            Design {props.index + 1}
          </button>
        </td>
        <td className="n">{props.goal}</td>
        <td className="n">{props.behind}</td>
        <td className="n">{props.ended}</td>
        <td className="n">
          <button type="button" className="add" onClick={props.onUse}>
            Use
          </button>
        </td>
      </tr>
      {props.open && (
        <tr className="detail">
          <td colSpan={5}>
            {props.coords.join(', ')} mm.{' '}
            {props.searches > 0 &&
              `Inside the searches, ${props.searches} local search${props.searches === 1 ? '' : 'es'} closed in on this design${props.final ? '' : ', but each search went on to a better one'}.`}
          </td>
        </tr>
      )}
    </>
  );
}

/** What the goal becomes when the points are built within a tolerance of where they are drawn. */
export function ToleranceCheck(props: { model: Model; result: SweepResult; unit: string; ready: boolean; pointName: (id: string) => string }) {
  const { model, unit } = props;
  const work = useSliced<ToleranceProgress>();
  const [tol, setTol] = useState(0.5);
  useEffect(() => {
    work.clear();
  }, [model]);
  const report = work.last?.report ?? null;
  const withUnit = (v: number) => (unit ? `${fmt(v)} ${unit}` : fmt(v));
  const opt = model.optimization;
  const labelOf = (key: string) => props.result.series.find((s) => s.key === key)?.label ?? 'a quantity that no longer exists';
  const built = report ? report.samples - report.stuck : 0;

  return (
    <section className="block">
      <h2>Effect of manufacturing tolerance</h2>
      <p className="hint">
        What the goal becomes when every point is built a little away from where it is drawn. 200 builds are tried: half with every
        coordinate at one end of its tolerance, which finds the worst cases, and half spread evenly inside it.
      </p>
      <div className="row row-wrap">
        <span className="field-label">Each coordinate off by up to ±</span>
        <Num label="Tolerance of every point coordinate" value={tol} min={0} step={0.1} onChange={setTol} />
        <span className="field-label">mm</span>
        {work.running ? (
          <>
            <button type="button" className="add" onClick={work.clear}>
              Stop
            </button>
            {work.last && (
              <span className="progress" role="status">
                <progress value={work.last.done} max={work.last.total} />
                {work.last.done} of {work.last.total}
              </span>
            )}
          </>
        ) : (
          <button type="button" className="add" disabled={!props.ready || !(tol > 0)} onClick={() => work.start(toleranceStudy(model, tol))}>
            Check tolerance
          </button>
        )}
      </div>
      {report && (
        <div className="outcome">
          <table className="values">
            <caption>
              {labelOf(opt.objective.metric)}, {AGGREGATE_LABEL[opt.objective.aggregate]}, with every coordinate within ±{fmt(report.tolerance)} mm
            </caption>
            <tbody>
              <tr>
                <td>As drawn</td>
                <td className="n">{withUnit(report.nominal)}</td>
                <td className="n" />
              </tr>
              <tr>
                <td>Worst build tried</td>
                <td className="n">{withUnit(report.worst)}</td>
                <td className="n">{percentChange(report.nominal, report.worst)}</td>
              </tr>
              <tr>
                <td>19 of 20 builds are no worse than</td>
                <td className="n">{withUnit(report.p95)}</td>
                <td className="n">{percentChange(report.nominal, report.p95)}</td>
              </tr>
              <tr>
                <td>Average build</td>
                <td className="n">{withUnit(report.mean)}</td>
                <td className="n">{percentChange(report.nominal, report.mean)}</td>
              </tr>
            </tbody>
          </table>
          <ul className="chips" aria-label="Builds that work">
            <li className={`chip ${report.ok === report.samples ? 'chip-good' : 'chip-warn'}`}>
              {report.ok} of {report.samples} builds work{opt.constraints.length > 0 || props.result.travel.length > 0 ? ' and stay within every limit' : ''}
            </li>
            {report.stuck > 0 && (
              <li className="chip chip-crit">
                {report.stuck} cannot move through the whole range or do not hold the loads
              </li>
            )}
            {opt.constraints.map((c, i) =>
              report.limitBroken[i] > 0 ? (
                <li key={i} className="chip chip-warn">
                  {report.limitBroken[i]} of {built} break the limit on {labelOf(c.metric)}
                </li>
              ) : null,
            )}
            {report.pastStops > 0 && (
              <li className="chip chip-warn">
                {report.pastStops} of {built} go past a travel stop
              </li>
            )}
          </ul>
          {report.stuck > 0 && (
            <p className="hint">The figures above are for the {built} builds that move through the whole range.</p>
          )}
          {(report.drawnBreaks.some(Boolean) || report.drawnPastStops) && (
            <p className="issue issue-warning">
              The design as drawn already {report.drawnBreaks.some(Boolean) ? 'breaks a limit' : 'goes past a travel stop'}
              {report.drawnBreaks.some(Boolean) && report.drawnPastStops ? ' and goes past a travel stop' : ''}, so builds near it do too.
            </p>
          )}
          {opt.constraints.some((_, i) => report.limitBroken[i] > 0 && !report.drawnBreaks[i]) && (
            <p className="hint">
              A limit that the design as drawn only just meets is easily broken by a build that is a little off. Optimize against a
              tighter limit to keep a margin.
            </p>
          )}
          <p className="hint">
            From the sensitivities alone: ±{withUnit(report.linearRss)} as a typical combined effect, ±{withUnit(report.linearWorst)} if every
            coordinate is off the worst way. These assume the goal changes in proportion to each error; a worst build well beyond them
            means it bends sharply near this design, and then only the builds tried count.
          </p>
          {report.drivers.length > 0 && (
            <table className="values sens">
              <caption>Coordinates worth the tightest tolerance</caption>
              <tbody>
                {report.drivers.map((s) => (
                  <tr key={`${s.point}-${s.axis}`}>
                    <td>
                      {props.pointName(s.point)} {AXIS_NAME[s.axis]}
                    </td>
                    <td className="bar-cell">
                      <span className="bar" style={{ width: `${(Math.abs(s.perMm) / Math.abs(report.drivers[0].perMm)) * 100}%` }} />
                    </td>
                    <td className="n">±{fmt(Math.abs(s.perMm) * report.tolerance)}</td>
                    <td className="unit">{unit}</td>
                  </tr>
                ))}
              </tbody>
            </table>
          )}
        </div>
      )}
    </section>
  );
}
