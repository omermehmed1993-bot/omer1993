import { useEffect, useMemo, useRef, useState } from 'react';
import { PRESETS, featureAt, runSweep, type Model, type Point } from '../core';
import { GROUND } from '../core';
import { ExportDialog } from './ExportDialog';
import { ModelEditor } from './ModelEditor';
import { MotionPanel } from './MotionPanel';
import { OptimizePanel } from './OptimizePanel';
import { Viewport } from './Viewport';
import { Pick } from './fields';
import { fmt } from './format';
import { ShapesPanel, type Picked } from './ShapesPanel';
import { ensureStored, dropMeshesExcept, heldMesh, loadMesh } from './shapeStore';
import type { ShapeMeta } from './shapes';
import { readPalette } from './viewport/theme';
import type { ShapeMark, ShownShape } from './viewport/shapes';

export interface Saved {
  model: Model;
  presetId: string;
  baseline: Point[] | null;
  /** Imported CAD shapes: their descriptions (the triangles are kept in the shape store). */
  shapes?: ShapeMeta[];
}

const STORE_KEY = 'mechanism-optimizer-v1';

function blankModel(): Model {
  return {
    name: 'New mechanism',
    points: [],
    bodies: [{ id: GROUND, name: 'Ground', mass: 0 }],
    joints: [],
    links: [],
    loads: [],
    gravity: [0, 0, -9.81],
    sweep: { driver: { kind: 'joint', id: '' }, from: 0, to: 30, steps: 30 },
    optimization: { variables: [], objective: { metric: '', aggregate: 'peak', goal: 'min' }, constraints: [] },
  };
}

export function loadSaved(hot: unknown): Saved {
  const valid = (s: unknown): s is Saved =>
    !!s && typeof s === 'object' && Array.isArray((s as Saved).model?.points) && Array.isArray((s as Saved).model?.bodies);
  if (valid(hot)) return hot;
  try {
    const raw = localStorage.getItem(STORE_KEY);
    const parsed: unknown = raw ? JSON.parse(raw) : null;
    if (valid(parsed)) return parsed;
  } catch {
    // storage unavailable: start from the example
  }
  return { model: PRESETS[0].make(), presetId: PRESETS[0].id, baseline: null };
}

export function App(props: { initial: Saved; onSnapshot: (get: () => Saved) => void }) {
  const [model, setModel] = useState<Model>(props.initial.model);
  const [presetId, setPresetId] = useState(props.initial.presetId);
  const [baseline, setBaseline] = useState<Point[] | null>(props.initial.baseline);
  const [shapes, setShapes] = useState<ShapeMeta[]>(() => (Array.isArray(props.initial.shapes) ? props.initial.shapes : []));
  /** Counts up when the triangles of stored shapes have been read, so the view draws them. */
  const [meshVersion, setMeshVersion] = useState(0);
  const [picking, setPicking] = useState(false);
  const [picked, setPicked] = useState<Picked | null>(null);
  const [exporting, setExporting] = useState(false);
  const exportButton = useRef<HTMLButtonElement>(null);
  // the dialog is taken off the page when it closes, so the keyboard is handed back to its button here
  const closeExport = () => {
    setExporting(false);
    window.setTimeout(() => exportButton.current?.focus(), 0);
  };
  /** A model opened from a file, so that Reset returns to it. */
  const opened = useRef<Model | null>(null);
  const [fitNonce, setFitNonce] = useState(0);
  const [selectedPoint, setSelectedPoint] = useState<string | null>(null);
  const [stepIndex, setStepIndex] = useState(0);
  /** A pair of parts picked in the clearance table: its gap is shown instead of the closest pair overall. */
  const [gapPair, setGapPair] = useState<{ a: string; b: string } | null>(null);
  const [playing, setPlaying] = useState(false);
  const [rightTab, setRightTab] = useState<'motion' | 'optimize'>('motion');
  const [seriesKey, setSeriesKey] = useState('');
  // One level of undo for Reset and the example picker: the model they replaced.
  const [undo, setUndo] = useState<Saved | null>(null);
  const undoFor = useRef<Model | null>(null);

  const result = useMemo(() => runSweep(model), [model]);

  // The earlier design is only comparable while the model still has the same points.
  const baselineModel = useMemo(() => {
    if (!baseline) return null;
    const same = baseline.length === model.points.length && baseline.every((p, i) => p.id === model.points[i].id);
    return same ? { ...model, points: baseline } : null;
  }, [baseline, model]);
  const baselineResult = useMemo(() => (baselineModel ? runSweep(baselineModel) : null), [baselineModel]);

  // Keep what the viewer built: across a new version of the page and across visits.
  const saved = useRef<Saved>({ model, presetId, baseline, shapes });
  saved.current = { model, presetId, baseline, shapes };
  useEffect(() => props.onSnapshot(() => saved.current), []);
  useEffect(() => {
    const t = window.setTimeout(() => {
      try {
        localStorage.setItem(STORE_KEY, JSON.stringify(saved.current));
      } catch {
        // storage unavailable
      }
      // whoever writes the model also keeps its shapes stored
      const kept = saved.current.shapes ?? [];
      if (kept.length > 0) void ensureStored(kept.map((s) => s.id));
    }, 400);
    return () => window.clearTimeout(t);
  }, [model, presetId, baseline, shapes]);

  // The triangles of the shapes kept from an earlier visit; what no shape refers to any more is cleared out.
  useEffect(() => {
    const ids = shapes.map((s) => s.id);
    if (ids.length === 0) {
      void dropMeshesExcept([]);
      return;
    }
    let live = true;
    void Promise.all(ids.map((id) => loadMesh(id))).then(() => {
      if (live) setMeshVersion((n) => n + 1);
      void dropMeshesExcept(ids);
    });
    return () => {
      live = false;
    };
  }, []);

  // What the 3D view draws of the shapes: those shown, in the colour of their part.
  const bodyKey = model.bodies.map((b) => b.id).join('|');
  // A shape whose part was removed belongs to no part: a part added later may get the same internal
  // id, and the shape must not attach itself to it.
  useEffect(() => {
    if (shapes.some((s) => s.body !== '' && !model.bodies.some((b) => b.id === s.body))) {
      setShapes((all) => all.map((s) => (s.body !== '' && !model.bodies.some((b) => b.id === s.body) ? { ...s, body: '' } : s)));
    }
  }, [bodyKey, shapes]);
  const shownShapes = useMemo<ShownShape[]>(() => {
    const palette = readPalette();
    const moving = model.bodies.filter((b) => b.id !== GROUND).map((b) => b.id);
    const out: ShownShape[] = [];
    for (const s of shapes) {
      const mesh = heldMesh(s.id);
      if (!mesh || !s.visible) continue;
      const i = result.bodyIds.indexOf(s.body) >= 0 ? result.bodyIds.indexOf(s.body) : moving.indexOf(s.body);
      // a shape whose part was deleted stands still, like one on Ground
      const body = model.bodies.some((b) => b.id === s.body) ? s.body : GROUND;
      out.push({ id: s.id, mesh, body, color: body === GROUND || i < 0 ? palette.ground : palette.bodies[i % palette.bodies.length] });
    }
    return out;
  }, [shapes, meshVersion, bodyKey, result.bodyIds.join('|')]);
  const shapeMark = useMemo<ShapeMark | null>(() => {
    if (!picked || !shapes.some((s) => s.id === picked.hit.shape && s.visible)) return null;
    const f = picked.feature;
    return {
      shape: picked.hit.shape,
      triangles: f.triangles,
      centre: f.centre,
      clicked: picked.hit.point,
      ...(f.kind === 'cylinder' ? { axis: f.axis, reach: Math.max(f.length / 2, f.radius) * 1.6 } : {}),
    };
  }, [picked, shapes]);

  // The undo offer lasts until the replacement model is edited.
  useEffect(() => {
    if (undo && model !== undoFor.current) setUndo(null);
  }, [model]);
  // A deleted point cannot stay selected.
  useEffect(() => {
    if (selectedPoint && !model.points.some((p) => p.id === selectedPoint)) setSelectedPoint(null);
  }, [model, selectedPoint]);

  const lastStep = Math.max(0, result.steps.length - 1);
  const shownStep = Math.min(stepIndex, lastStep);
  const activeSeries = result.series.some((s) => s.key === seriesKey)
    ? seriesKey
    : (result.series.find((s) => s.key === model.optimization.objective.metric)?.key ?? result.series[0]?.key ?? '');

  // Play the motion back and forth.
  useEffect(() => {
    if (!playing || lastStep === 0) return;
    let raf = 0;
    const t0 = performance.now();
    const start = shownStep;
    const period = 2600; // ms for one pass
    const tick = (now: number) => {
      const travelled = ((now - t0) / period) * lastStep + start;
      const cycle = travelled % (2 * lastStep);
      setStepIndex(Math.round(cycle <= lastStep ? cycle : 2 * lastStep - cycle));
      raf = requestAnimationFrame(tick);
    };
    raf = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(raf);
  }, [playing, lastStep]);

  const pristine = (id: string): Model =>
    id === 'file' && opened.current ? (JSON.parse(JSON.stringify(opened.current)) as Model) : (PRESETS.find((p) => p.id === id)?.make() ?? blankModel());
  const show = (next: Saved) => {
    setModel(next.model);
    setPresetId(next.presetId);
    setBaseline(next.baseline);
    setShapes(next.shapes ?? []);
    setPicked(null);
    setPicking(false);
    setSelectedPoint(null);
    setStepIndex(0);
    setPlaying(false);
    setSeriesKey('');
    setFitNonce((n) => n + 1);
  };
  const loadPreset = (id: string) => {
    const next = pristine(id);
    // Keep what is replaced when it holds work: anything that differs from its untouched example.
    const changed = JSON.stringify(model) !== JSON.stringify(pristine(presetId)) || baseline !== null || shapes.length > 0;
    setUndo(changed ? { model, presetId, baseline, shapes } : null);
    undoFor.current = next;
    // Reset keeps the imported shapes; another example starts without them.
    show({ model: next, presetId: id, baseline: null, shapes: id === presetId ? shapes : [] });
  };
  const openModel = (next: Model) => {
    opened.current = JSON.parse(JSON.stringify(next)) as Model;
    setUndo({ model, presetId, baseline, shapes });
    undoFor.current = next;
    show({ model: next, presetId: 'file', baseline: null, shapes: [] });
  };
  const undoReplace = () => {
    if (!undo) return;
    undoFor.current = null;
    setUndo(null);
    show(undo);
  };


  const step = result.steps[shownStep];
  const presetOptions = [
    ...PRESETS.map((p) => ({ value: p.id, label: p.make().name })),
    { value: 'blank', label: 'Empty model' },
    ...(presetId === 'file' ? [{ value: 'file', label: `${opened.current?.name || model.name || 'Model'} (opened file)` }] : []),
  ];

  return (
    <div className="app">
      <header className="topbar">
        <h1>Mechanism point optimizer</h1>
        <div className="topbar-controls">
          <label className="field-label" htmlFor="preset">
            Start from
          </label>
          <Pick label="Example to start from" value={presetId} options={presetOptions} onChange={loadPreset} />
          <button type="button" className="button button-quiet" onClick={() => loadPreset(presetId)}>
            Reset
          </button>
          <button type="button" className="button" ref={exportButton} onClick={() => setExporting(true)}>
            Export…
          </button>
          {undo && (
            <button
              type="button"
              className="button button-undo"
              onClick={undoReplace}
              title={`Bring back ${undo.model.name || 'the model'} as it was before`}
            >
              Undo
            </button>
          )}
        </div>
        <p className="units">Lengths in mm, forces in N, masses in kg. Z points up.</p>
      </header>

      <main className="workspace">
        <section className="pane pane-left" aria-label="Model">
          <ModelEditor
            model={model}
            update={(fn) => setModel(fn)}
            selectedPoint={selectedPoint}
            onSelectPoint={setSelectedPoint}
            shapeCount={shapes.length}
            shapesTab={
              <ShapesPanel
                model={model}
                update={(fn) => setModel(fn)}
                shapes={shapes}
                setShapes={(fn) => setShapes(fn)}
                onImported={() => {
                  setMeshVersion((n) => n + 1);
                  setFitNonce((n) => n + 1);
                }}
                picking={picking}
                onPicking={setPicking}
                picked={picked}
                onClearPicked={() => setPicked(null)}
                onSelectPoint={setSelectedPoint}
              />
            }
          />
        </section>

        <section className="stage" aria-label="3D view">
          <div className="stage-view">
            <Viewport
              model={model}
              result={result.steps.length > 0 ? result : null}
              stepIndex={shownStep}
              selectedPoint={selectedPoint}
              onSelectPoint={setSelectedPoint}
              compare={baselineModel && baselineResult && baselineResult.steps.length > 0 ? { model: baselineModel, result: baselineResult } : null}
              variables={rightTab === 'optimize' ? model.optimization.variables : undefined}
              gapPair={rightTab === 'motion' ? gapPair : null}
              shapes={shownShapes}
              shapeMark={shapeMark}
              onShapeHit={
                picking
                  ? (hit) => {
                      const mesh = heldMesh(hit.shape);
                      if (mesh) setPicked({ hit, feature: featureAt(mesh, hit.triangle) });
                    }
                  : null
              }
              fitKey={`${presetId}:${fitNonce}`}
            />
            {model.points.length === 0 && shownShapes.length === 0 && (
              <div className="stage-empty">
                <p>Add points on the left, then bodies and the joints between them.</p>
              </div>
            )}
          </div>
          <div className="transport">
            <button
              type="button"
              className="button"
              disabled={lastStep === 0}
              onClick={() => setPlaying((p) => !p)}
              aria-pressed={playing}
            >
              {playing ? 'Pause' : 'Play motion'}
            </button>
            <input
              className="scrub"
              type="range"
              min={0}
              max={lastStep}
              step={1}
              value={shownStep}
              disabled={lastStep === 0}
              aria-label="Position in the range of motion"
              onChange={(e) => {
                setPlaying(false);
                setStepIndex(Number(e.target.value));
              }}
            />
            <output className="readout">
              {step ? `${result.driverLabel} ${fmt(step.s)} ${result.driverUnit}` : 'No motion to show'}
              {step && step.past.length > 0 && <span className="readout-warn">past a travel stop</span>}
            </output>
          </div>
        </section>

        <section className="pane pane-right" aria-label="Results">
          <div className="tabs" role="tablist" aria-label="Results">
            <button type="button" role="tab" aria-selected={rightTab === 'motion'} className={rightTab === 'motion' ? 'tab is-active' : 'tab'} onClick={() => setRightTab('motion')}>
              Motion and forces
            </button>
            <button type="button" role="tab" aria-selected={rightTab === 'optimize'} className={rightTab === 'optimize' ? 'tab is-active' : 'tab'} onClick={() => setRightTab('optimize')}>
              Optimize points
            </button>
          </div>
          {rightTab === 'motion' ? (
            <MotionPanel
              model={model}
              update={(fn) => setModel(fn)}
              result={result}
              compare={baselineResult}
              stepIndex={shownStep}
              onStep={(i) => {
                setPlaying(false);
                setStepIndex(i);
              }}
              pair={gapPair}
              onPair={setGapPair}
              seriesKey={activeSeries}
              onSeries={setSeriesKey}
            />
          ) : (
            <OptimizePanel
              model={model}
              update={(fn) => setModel(fn)}
              result={result}
              selectedPoint={selectedPoint}
              hasBaseline={!!baselineModel}
              onApply={(points) => {
                setBaseline(model.points);
                setModel({ ...model, points });
              }}
              onUndo={() => {
                if (baseline) setModel({ ...model, points: baseline });
                setBaseline(null);
              }}
              onHideBaseline={() => setBaseline(null)}
            />
          )}
        </section>
      </main>
      {exporting && <ExportDialog model={model} shapeCount={shapes.length} onOpen={openModel} onClose={closeExport} />}
    </div>
  );
}
