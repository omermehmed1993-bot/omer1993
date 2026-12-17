import { useCallback, useLayoutEffect, useRef, useState } from 'react';
import type { JSX, KeyboardEvent, PointerEvent } from 'react';
import './LineChart.css';

export interface ChartSeries {
  label: string;
  unit: string;
  values: number[];
}
export interface LineChartProps {
  x: number[];
  xLabel: string;
  xUnit: string;
  series: ChartSeries;
  compare?: ChartSeries | null;
  cursorIndex: number;
  onCursor: (index: number) => void;
  limit?: { value: number; label: string } | null;
  /** Travel stops of the plotted quantity: drawn when they fall near the data, left off otherwise. */
  stops?: { value: number; label: string }[];
  height?: number;
  /** Which point to mark: the largest magnitude ('peak', default) or the lowest value ('lowest'). */
  mark?: 'peak' | 'lowest';
  /** A band around the plotted line: at each position the line's value plus and minus this much. */
  band?: { values: number[]; label: string } | null;
}

const HEAD_H = 18;
const CH = 6.3; // approx glyph width at 11px

function niceStep(raw: number): number {
  if (!(raw > 0) || !isFinite(raw)) return 1;
  const p = Math.pow(10, Math.floor(Math.log10(raw)));
  const m = raw / p;
  const f = m <= 1.5 ? 1 : m <= 3.5 ? 2 : m <= 7.5 ? 5 : 10;
  return f * p;
}
function clean(v: number): number {
  const r = Number(v.toPrecision(12));
  return r === 0 ? 0 : r;
}
function stripZeros(s: string): string {
  return s.includes('.') ? s.replace(/\.?0+$/, '') : s;
}
function group(n: number, dec: number): string {
  // Group thousands with a narrow no-break space, never a comma (a comma reads as a decimal mark on input).
  return n.toLocaleString('en-US', { minimumFractionDigits: dec, maximumFractionDigits: dec, useGrouping: true }).replace(/,/g, '\u202f');
}
/** Format a number. `step` (axis tick spacing) fixes decimals; without it use ~3 significant digits. */
function fmt(v: number, step?: number): string {
  if (!isFinite(v)) return '–';
  const a = Math.abs(v);
  if (a >= 1e6) {
    const unit = a >= 1e9 ? 1e9 : 1e6;
    const m = v / unit;
    const am = Math.abs(m);
    const s = stripZeros(m.toFixed(am >= 100 ? 0 : am >= 10 ? 1 : 2));
    return s + (unit === 1e9 ? 'B' : 'M');
  }
  let dec: number;
  if (step !== undefined && step > 0) {
    dec = Math.min(8, Math.max(0, Math.ceil(-Math.log10(step) - 1e-9)));
  } else if (a === 0) dec = 0;
  else if (a >= 100) dec = 0;
  else if (a >= 10) dec = 1;
  else if (a >= 1) dec = 2;
  else dec = Math.min(8, 2 - Math.floor(Math.log10(a)));
  const s = stripZeros(group(v, dec));
  return s === '-0' ? '0' : s;
}

function finite(a: number[]): number[] {
  return a.filter((v) => Number.isFinite(v));
}

interface YScale {
  lo: number;
  hi: number;
  step: number;
  ticks: number[];
}
function buildY(vals: number[]): YScale {
  let min = Math.min(...vals);
  let max = Math.max(...vals);
  if (min === max) {
    const pad = min === 0 ? 1 : Math.abs(min) * 0.1;
    min -= pad;
    max += pad;
  }
  // include zero when data sits within ~30% of it
  if (min >= 0 && min <= 0.3 * max) min = 0;
  if (max <= 0 && max >= 0.3 * min) max = 0;
  const step = niceStep((max - min) / 4);
  const lo = Math.floor(min / step + 1e-9) * step;
  const hi = Math.ceil(max / step - 1e-9) * step;
  const ticks: number[] = [];
  for (let k = Math.round(lo / step); k <= Math.round(hi / step); k++) ticks.push(clean(k * step));
  return { lo: clean(lo), hi: clean(hi), step, ticks };
}

function segments(vals: number[], px: (i: number) => number, py: (v: number) => number): { x: number; y: number }[][] {
  const out: { x: number; y: number }[][] = [];
  let cur: { x: number; y: number }[] = [];
  vals.forEach((v, i) => {
    if (Number.isFinite(v)) cur.push({ x: px(i), y: py(v) });
    else if (cur.length) {
      out.push(cur);
      cur = [];
    }
  });
  if (cur.length) out.push(cur);
  return out;
}
const pts = (s: { x: number; y: number }[]) => s.map((p) => `${p.x.toFixed(1)},${p.y.toFixed(1)}`).join(' ');

export function LineChart(props: LineChartProps): JSX.Element {
  const { x, xLabel, xUnit, series, compare, cursorIndex, onCursor, limit, stops = [], height = 220, mark = 'peak', band } = props;
  const wrapRef = useRef<HTMLDivElement>(null);
  const svgRef = useRef<SVGSVGElement>(null);
  const [width, setWidth] = useState(320);

  useLayoutEffect(() => {
    const el = wrapRef.current;
    if (!el) return;
    const apply = () => setWidth(Math.max(200, Math.round(el.clientWidth)));
    apply();
    const ro = new ResizeObserver(apply);
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  const n = x.length;
  const svgH = Math.max(80, height - HEAD_H);
  const mainVals = series.values;
  const cmpVals = compare ? compare.values : [];
  const all = [...finite(mainVals), ...finite(cmpVals)];
  if (limit && Number.isFinite(limit.value)) all.push(limit.value);
  // runs of neighbouring positions that have both a value and a band width
  const bandRuns: number[][] = [];
  if (band) {
    let run: number[] = [];
    for (let i = 0; i < n; i++) {
      if (Number.isFinite(mainVals[i]) && Number.isFinite(band.values[i])) {
        run.push(i);
        all.push(mainVals[i] + band.values[i], mainVals[i] - band.values[i]);
      } else if (run.length) {
        bandRuns.push(run);
        run = [];
      }
    }
    if (run.length) bandRuns.push(run);
  }
  const hasData = finite(mainVals).length + finite(cmpVals).length > 0 && n > 0;
  // A stop widens the scale only while the scale stays within 1.5 times the data's own span,
  // so a far-away stop does not flatten the curve; such a stop is simply not drawn.
  if (hasData) {
    const dLo = Math.min(...all);
    const dHi = Math.max(...all);
    const span = Math.max(dHi - dLo, Math.abs(dHi) * 0.1, Math.abs(dLo) * 0.1, 1e-9);
    for (const st of stops) {
      if (!Number.isFinite(st.value)) continue;
      if (Math.max(dHi, st.value) - Math.min(dLo, st.value) <= 1.5 * span) all.push(st.value);
    }
  }

  const y = hasData ? buildY(all) : { lo: 0, hi: 1, step: 0.25, ticks: [0, 1] };
  const shownStops = hasData ? stops.filter((st) => Number.isFinite(st.value) && st.value >= y.lo && st.value <= y.hi) : [];
  const yLabels = y.ticks.map((t) => fmt(t, y.step));
  const padL = Math.max(34, Math.max(...yLabels.map((s) => s.length)) * CH + 12);
  const padR = 18;
  const padT = 6;
  const padB = 34;
  const pw = Math.max(40, width - padL - padR);
  const ph = Math.max(30, svgH - padT - padB);
  const left = padL;
  const top = padT;
  const bottom = padT + ph;
  const right = padL + pw;

  const x0 = n ? x[0] : 0;
  const xN = n ? x[n - 1] : 1;
  const xSpan = xN - x0;
  const pxOfValue = (v: number) => (xSpan === 0 ? left + pw / 2 : left + ((v - x0) / xSpan) * pw);
  const px = (i: number) => pxOfValue(x[i]);
  const py = (v: number) => bottom - ((v - y.lo) / (y.hi - y.lo)) * ph;

  // x ticks
  const xlo = Math.min(x0, xN);
  const xhi = Math.max(x0, xN);
  const xStep = niceStep((xhi - xlo) / 5);
  const xTicks: number[] = [];
  if (xhi > xlo) {
    for (let k = Math.ceil(xlo / xStep - 1e-9); k <= Math.floor(xhi / xStep + 1e-9); k++) xTicks.push(clean(k * xStep));
  } else if (n) xTicks.push(x0);

  const nearest = useCallback(
    (clientX: number): number => {
      const svg = svgRef.current;
      if (!svg || !n) return 0;
      const r = svg.getBoundingClientRect();
      const cx = clientX - r.left;
      const v = xSpan === 0 ? x0 : x0 + ((cx - left) / pw) * xSpan;
      let best = 0;
      let bd = Infinity;
      for (let i = 0; i < n; i++) {
        const d = Math.abs(x[i] - v);
        if (d < bd) {
          bd = d;
          best = i;
        }
      }
      return best;
    },
    [x, n, xSpan, x0, left, pw],
  );

  const emit = (idx: number) => {
    if (idx >= 0 && idx < n && idx !== cursorIndex) onCursor(idx);
  };
  const dragging = useRef(false);
  const onDown = (e: PointerEvent<SVGSVGElement>) => {
    dragging.current = true;
    try {
      e.currentTarget.setPointerCapture(e.pointerId);
    } catch {
      /* ignore */
    }
    emit(nearest(e.clientX));
  };
  const onMove = (e: PointerEvent<SVGSVGElement>) => {
    if (e.pointerType === 'touch' && !dragging.current) return;
    emit(nearest(e.clientX));
  };
  const onUp = (e: PointerEvent<SVGSVGElement>) => {
    dragging.current = false;
    try {
      e.currentTarget.releasePointerCapture(e.pointerId);
    } catch {
      /* ignore */
    }
  };
  const onKey = (e: KeyboardEvent<HTMLDivElement>) => {
    if (!n) return;
    let next = cursorIndex;
    if (e.key === 'ArrowLeft') next = cursorIndex - 1;
    else if (e.key === 'ArrowRight') next = cursorIndex + 1;
    else if (e.key === 'Home') next = 0;
    else if (e.key === 'End') next = n - 1;
    else return;
    e.preventDefault();
    next = Math.max(0, Math.min(n - 1, next));
    if (next !== cursorIndex) onCursor(next);
  };

  const fin = finite(mainVals);
  const aria = fin.length
    ? `${series.label} (${series.unit}) versus ${xLabel} (${xUnit}): min ${fmt(Math.min(...fin))} ${series.unit}, max ${fmt(Math.max(...fin))} ${series.unit}`
    : `${series.label}: no values to plot`;

  // ---- marks
  const mainSegs = hasData ? segments(mainVals, px, py) : [];
  const cmpSegs = hasData && compare ? segments(cmpVals, px, py) : [];
  const zeroInside = y.lo < 0 && y.hi > 0;
  const baseY = Math.min(bottom, Math.max(top, py(0)));

  const ci = n ? Math.max(0, Math.min(n - 1, cursorIndex)) : -1;
  const cx = ci >= 0 ? px(ci) : 0;
  const cMain = ci >= 0 ? mainVals[ci] : NaN;
  const cCmp = ci >= 0 && compare ? cmpVals[ci] : NaN;

  // peak
  let peakI = -1;
  let peakA = -1;
  mainVals.forEach((v, i) => {
    if (!Number.isFinite(v)) return;
    const score = mark === 'lowest' ? -v : Math.abs(v);
    if (peakI < 0 || score > peakA) {
      peakA = score;
      peakI = i;
    }
  });

  // readout badge
  const line1 = `${fmt(cMain)} ${series.unit}`.trim();
  const line2 = compare && Number.isFinite(cCmp) ? `was ${fmt(cCmp)} ${compare.unit}`.trim() : '';
  const bw = Math.max(line1.length, line2.length) * CH + 12;
  const bh = line2 ? 30 : 17;
  const flip = cx + 6 + bw > right;
  const bx = flip ? cx - 6 - bw : cx + 6;
  const by = top + 3;

  // peak label placement
  const hasCursor = hasData && ci >= 0;
  let peakEl: JSX.Element | null = null;
  if (peakI >= 0 && hasData) {
    const pxx = px(peakI);
    const pyy = py(mainVals[peakI]);
    const text = `${mark === 'lowest' ? 'lowest' : 'peak'} ${fmt(mainVals[peakI])} ${series.unit}`.trim();
    const tw = text.length * CH;
    type Cand = { tx: number; ty: number; anchor: 'middle' | 'start' | 'end' };
    const clampX = (v: number) => Math.min(Math.max(v, left + tw / 2 + 2), right - tw / 2 - 2);
    const cands: Cand[] = [
      { tx: clampX(pxx), ty: pyy - 10, anchor: 'middle' },
      { tx: clampX(pxx), ty: pyy + 18, anchor: 'middle' },
      { tx: pxx - 10, ty: pyy + 4, anchor: 'end' },
      { tx: pxx + 10, ty: pyy + 4, anchor: 'start' },
      { tx: pxx + 6, ty: pyy - 10, anchor: 'end' },
      { tx: pxx + 6, ty: pyy + 18, anchor: 'end' },
      { tx: pxx - 6, ty: pyy - 10, anchor: 'start' },
      { tx: pxx - 6, ty: pyy + 18, anchor: 'start' },
      { tx: clampX(pxx), ty: pyy + 34, anchor: 'middle' },
      { tx: clampX(pxx), ty: pyy - 26, anchor: 'middle' },
    ];
    const rectOf = (c: Cand) => {
      const x1 = c.anchor === 'middle' ? c.tx - tw / 2 : c.anchor === 'end' ? c.tx - tw : c.tx;
      return { x1, x2: x1 + tw, y1: c.ty - 10, y2: c.ty + 3 };
    };
    const ok = (c: Cand, strict: boolean) => {
      const r = rectOf(c);
      if (r.x1 < left || r.x2 > right || r.y1 < top || r.y2 > bottom) return false;
      if (strict && hasCursor && r.x1 - 3 < cx && r.x2 + 3 > cx) return false;
      if (hasCursor && r.x2 > bx && r.x1 < bx + bw && r.y2 > by && r.y1 < by + bh) return false;
      if (hasCursor && Number.isFinite(cMain)) {
        const dy = py(cMain);
        if (r.x2 > cx - 7 && r.x1 < cx + 7 && r.y2 > dy - 7 && r.y1 < dy + 7) return false;
      }
      return true;
    };
    const pick = cands.find((c) => ok(c, true)) ?? cands.find((c) => ok(c, false)) ?? cands[0];
    const { tx, ty } = pick;
    peakEl = (
      <g>
        <circle cx={pxx} cy={pyy} r={5.5} fill="none" stroke="var(--ink)" strokeWidth={1.2} opacity={0.75} />
        <text x={tx} y={ty} textAnchor={pick.anchor} fill="var(--ink)" fontSize={11} stroke="var(--inset)" strokeWidth={3} paintOrder="stroke">
          {text}
        </text>
      </g>
    );
  }

  const xTitle = `${xLabel} (${xUnit})`;

  return (
    <div ref={wrapRef} className="lc" tabIndex={0} role="img" aria-label={aria} onKeyDown={onKey}>
      <div className="lc-head">
        <span className="lc-title">
          {series.label} ({series.unit})
        </span>
        {compare ? (
          <span className="lc-key">
            <svg width="18" height="8" aria-hidden="true">
              <line x1="0" y1="4" x2="18" y2="4" stroke="var(--muted)" strokeWidth="1.5" strokeDasharray="4 3" />
            </svg>
            {compare.label}
          </span>
        ) : null}
        {band && bandRuns.length > 0 ? (
          <span className="lc-key">
            <svg width="18" height="8" aria-hidden="true">
              <rect x="0" y="0" width="18" height="8" fill="var(--warn)" opacity="0.25" />
            </svg>
            {band.label}
          </span>
        ) : null}
      </div>
      <svg
        ref={svgRef}
        className="lc-svg"
        width={width}
        height={svgH}
        viewBox={`0 0 ${width} ${svgH}`}
        onPointerDown={onDown}
        onPointerMove={onMove}
        onPointerUp={onUp}
        onPointerCancel={onUp}
        aria-hidden="true"
      >
        <rect x={left} y={top} width={pw} height={ph} fill="var(--inset)" rx={2} />
        {hasData &&
          y.ticks.map((t, i) => {
            const yy = py(t);
            const isZero = t === 0 && zeroInside;
            return (
              <g key={`y${t}`}>
                <line
                  x1={left}
                  x2={right}
                  y1={yy}
                  y2={yy}
                  stroke={isZero ? 'var(--muted)' : 'var(--line)'}
                  strokeWidth={1}
                  opacity={isZero ? 0.7 : 0.7}
                />
                <text x={left - 6} y={yy + 4} textAnchor="end" fill="var(--muted)" fontSize={11}>
                  {yLabels[i]}
                </text>
              </g>
            );
          })}
        {hasData &&
          xTicks.map((t) => {
            const xx = pxOfValue(t);
            return (
              <g key={`x${t}`}>
                <line x1={xx} x2={xx} y1={bottom} y2={bottom + 4} stroke="var(--muted)" strokeWidth={1} />
                <text x={xx} y={bottom + 16} textAnchor="middle" fill="var(--muted)" fontSize={11}>
                  {fmt(t, xStep)}
                </text>
              </g>
            );
          })}
        <text x={left + pw / 2} y={svgH - 4} textAnchor="middle" fill="var(--muted)" fontSize={11}>
          {xTitle}
        </text>

        {!hasData && (
          <text x={left + pw / 2} y={top + ph / 2 + 4} textAnchor="middle" fill="var(--muted)" fontSize={12}>
            No values to plot
          </text>
        )}

        {hasData && limit && Number.isFinite(limit.value) && (
          <g>
            <line x1={left} x2={right} y1={py(limit.value)} y2={py(limit.value)} stroke="var(--warn)" strokeWidth={1.5} strokeDasharray="6 4" />
            <text
              x={right - 4}
              y={py(limit.value) - 5 < top + 9 ? py(limit.value) + 13 : py(limit.value) - 5}
              textAnchor="end"
              fill="var(--warn)"
              fontSize={11}
              stroke="var(--inset)"
              strokeWidth={3}
              paintOrder="stroke"
            >
              {limit.label}
            </text>
          </g>
        )}

        {shownStops.map((st, i) => {
          const yy = py(st.value);
          // Labels sit at the left end, clear of the limit label on the right.
          const ty = yy - 5 < top + 9 ? yy + 13 : yy - 5;
          return (
            <g key={`s${i}`}>
              <line x1={left} x2={right} y1={yy} y2={yy} stroke="var(--warn)" strokeWidth={1.25} strokeDasharray="2 3" opacity={0.9} />
              <text x={left + 4} y={ty} textAnchor="start" fill="var(--warn)" fontSize={11} stroke="var(--inset)" strokeWidth={3} paintOrder="stroke">
                {st.label}
              </text>
            </g>
          );
        })}

        {cmpSegs.map((s, i) =>
          s.length > 1 ? (
            <polyline key={`c${i}`} points={pts(s)} fill="none" stroke="var(--muted)" strokeWidth={1.5} strokeDasharray="5 4" strokeLinejoin="round" strokeLinecap="round" />
          ) : (
            <circle key={`c${i}`} cx={s[0].x} cy={s[0].y} r={2} fill="var(--muted)" />
          ),
        )}

        {band &&
          bandRuns.map((run, i) =>
            run.length > 1 ? (
              <polygon
                key={`b${i}`}
                points={[
                  ...run.map((k) => `${px(k).toFixed(1)},${py(mainVals[k] + band.values[k]).toFixed(1)}`),
                  ...[...run].reverse().map((k) => `${px(k).toFixed(1)},${py(mainVals[k] - band.values[k]).toFixed(1)}`),
                ].join(' ')}
                fill="var(--warn)"
                opacity={0.25}
              />
            ) : null,
          )}

        {mainSegs.map((s, i) =>
          s.length > 1 ? (
            <g key={`m${i}`}>
              <polygon
                points={`${s[0].x.toFixed(1)},${baseY.toFixed(1)} ${pts(s)} ${s[s.length - 1].x.toFixed(1)},${baseY.toFixed(1)}`}
                fill="var(--accent)"
                opacity={0.12}
              />
              <polyline points={pts(s)} fill="none" stroke="var(--accent)" strokeWidth={2} strokeLinejoin="round" strokeLinecap="round" />
            </g>
          ) : (
            <circle key={`m${i}`} cx={s[0].x} cy={s[0].y} r={3} fill="var(--accent)" />
          ),
        )}

        {peakEl}

        {hasData && ci >= 0 && (
          <g>
            <line x1={cx} x2={cx} y1={top} y2={bottom} stroke="var(--ink)" strokeWidth={1} opacity={0.4} />
            {Number.isFinite(cCmp) && <circle cx={cx} cy={py(cCmp)} r={4} fill="var(--inset)" stroke="var(--muted)" strokeWidth={1.5} />}
            {Number.isFinite(cMain) && <circle cx={cx} cy={py(cMain)} r={4.5} fill="var(--accent)" stroke="var(--inset)" strokeWidth={2} />}
            <g>
              <rect x={bx} y={by} width={bw} height={bh} rx={3} fill="var(--panel)" stroke="var(--line)" />
              <text x={bx + 6} y={by + 12} fill="var(--ink)" fontSize={11} fontWeight={600}>
                {Number.isFinite(cMain) ? line1 : '–'}
              </text>
              {line2 && (
                <text x={bx + 6} y={by + 25} fill="var(--muted)" fontSize={11}>
                  {line2}
                </text>
              )}
            </g>
          </g>
        )}
      </svg>
    </div>
  );
}
