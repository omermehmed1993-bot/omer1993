import { useEffect, useMemo, useRef, useState, type CSSProperties, type JSX } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import type { DesignVar, Model, SweepResult } from '../core';
import { buildMechanism, type MechanismView } from './viewport/build';
import { ShapeLayer, type ShapeHit, type ShapeMark, type ShownShape } from './viewport/shapes';
import { readPalette } from './viewport/theme';
import { fmt } from './format';

export interface ViewportProps {
  model: Model;
  /** Sweep of `model`. If null or it has no steps, draw the design configuration from model.points. */
  result: SweepResult | null;
  /** Index into result.steps to display (clamp it). */
  stepIndex: number;
  selectedPoint: string | null;
  onSelectPoint: (id: string | null) => void;
  /** An earlier design to draw as a faint ghost at the same stepIndex (e.g. before optimisation). */
  compare?: { model: Model; result: SweepResult } | null;
  /** Coordinates the optimiser may move: draw each point's allowed range as a faint box/segment. */
  variables?: DesignVar[];
  /** Two checked items ('body:<id>' or 'link:<id>') whose gap to show instead of the closest pair overall. */
  gapPair?: { a: string; b: string } | null;
  /** Imported CAD shapes to draw, each carried by its part. */
  shapes?: ShownShape[];
  /** A click on a shape (where no point is under the pointer) is reported here while this is set. */
  onShapeHit?: ((hit: ShapeHit) => void) | null;
  /** A face of a shape to mark. */
  shapeMark?: ShapeMark | null;
  /** When this string changes, re-frame the camera to fit the whole mechanism. */
  fitKey: string;
}

interface Ctx {
  renderer: THREE.WebGLRenderer;
  scene: THREE.Scene;
  camera: THREE.PerspectiveCamera;
  controls: OrbitControls;
  requestRender: () => void;
  width: number;
  height: number;
}

const FOV = 35;
const CLICK_SLOP = 4;
const NO_VARS: DesignVar[] = [];

const labelStyle: CSSProperties = {
  position: 'absolute',
  left: 0,
  top: 0,
  padding: '2px 7px',
  font: '500 12px/1.35 var(--font)',
  color: 'var(--ink)',
  background: 'var(--panel)',
  border: '1px solid var(--line)',
  borderRadius: 4,
  whiteSpace: 'nowrap',
  pointerEvents: 'none',
  display: 'none',
  boxShadow: '0 1px 3px rgba(0,0,0,0.12)',
};

function clampStep(result: SweepResult | null, i: number): number {
  const n = result?.steps?.length ?? 0;
  if (!n) return -1;
  if (!Number.isFinite(i)) return 0;
  return Math.max(0, Math.min(n - 1, Math.round(i)));
}

export function Viewport(props: ViewportProps): JSX.Element {
  const { model, result, stepIndex, selectedPoint, onSelectPoint, compare, variables, fitKey } = props;
  const gapA = props.gapPair?.a ?? null;
  const gapB = props.gapPair?.b ?? null;
  const wrapRef = useRef<HTMLDivElement>(null);
  const canvasHostRef = useRef<HTMLDivElement>(null);
  const selLabelRef = useRef<HTMLDivElement>(null);
  const hovLabelRef = useRef<HTMLDivElement>(null);
  const axisLabelsRef = useRef<HTMLDivElement>(null);
  const gapLabelRef = useRef<HTMLDivElement>(null);
  const ctxRef = useRef<Ctx | null>(null);
  const viewRef = useRef<MechanismView | null>(null);
  const layerRef = useRef<ShapeLayer | null>(null);
  const onShapeHitRef = useRef(props.onShapeHit ?? null);
  onShapeHitRef.current = props.onShapeHit ?? null;
  const shapes = props.shapes;
  const shapeMark = props.shapeMark ?? null;
  const picking = !!props.onShapeHit;
  const selectedRef = useRef<string | null>(selectedPoint);
  const hoveredRef = useRef<string | null>(null);
  const onSelectRef = useRef(onSelectPoint);
  const stepRef = useRef(0);
  const lastFit = useRef<string | null>(null);
  const [themeVersion, setThemeVersion] = useState(0);
  const [failed, setFailed] = useState(false);

  onSelectRef.current = onSelectPoint;
  selectedRef.current = selectedPoint;

  // Variables and the compare wrapper are often created inline by the parent; key them by content/identity of parts.
  const varsKey = JSON.stringify(variables ?? NO_VARS);
  const stableVars = useMemo(() => variables ?? NO_VARS, [varsKey]);
  const compareModel = compare?.model ?? null;
  const compareResult = compare?.result ?? null;

  // ---- labels (DOM overlay), positioned at every render --------------------------------
  const positionLabels = (ctx: Ctx) => {
    const view = viewRef.current;
    const v = new THREE.Vector3();
    const place = (el: HTMLElement | null, id: string | null) => {
      if (!el) return;
      const pt = id && view ? view.points.find((p) => p.id === id) : undefined;
      if (!pt || !pt.mesh.visible || !isVisible(pt.mesh)) {
        el.style.display = 'none';
        return;
      }
      pt.mesh.getWorldPosition(v).project(ctx.camera);
      if (v.z > 1 || v.z < -1) {
        el.style.display = 'none';
        return;
      }
      const x = ((v.x + 1) / 2) * ctx.width;
      const y = ((1 - v.y) / 2) * ctx.height;
      el.textContent = pt.name;
      el.style.display = 'block';
      el.style.transform = `translate(${Math.round(x + 12)}px, ${Math.round(y - 26)}px)`;
    };
    const sel = selectedRef.current;
    const hov = hoveredRef.current;
    place(selLabelRef.current, sel);
    place(hovLabelRef.current, hov && hov !== sel ? hov : null);
    // the gap between the two closest parts, next to the line drawn between them
    const gapEl = gapLabelRef.current;
    if (gapEl) {
      const g = view?.gap;
      if (g) v.copy(g.pos).project(ctx.camera);
      if (!g || v.z > 1 || v.z < -1) gapEl.style.display = 'none';
      else {
        const over = g.clearance < 0;
        gapEl.textContent = over ? `overlap ${fmt(-g.clearance)} mm` : `${fmt(g.clearance)} mm`;
        gapEl.style.color = over ? 'var(--crit)' : 'var(--ink)';
        gapEl.style.borderColor = over ? 'var(--crit)' : 'var(--line)';
        gapEl.style.display = 'block';
        gapEl.style.transform = `translate(${Math.round(((v.x + 1) / 2) * ctx.width + 10)}px, ${Math.round(((1 - v.y) / 2) * ctx.height + 6)}px)`;
      }
    }
    const host = axisLabelsRef.current;
    if (host && view) {
      const els = host.children;
      view.axisLabels.forEach((a, i) => {
        const el = els[i] as HTMLElement | undefined;
        if (!el) return;
        v.copy(a.pos).project(ctx.camera);
        if (v.z > 1 || v.z < -1) {
          el.style.display = 'none';
          return;
        }
        el.style.display = 'block';
        el.style.transform = `translate(${Math.round(((v.x + 1) / 2) * ctx.width - 4)}px, ${Math.round(((1 - v.y) / 2) * ctx.height - 8)}px)`;
      });
    }
  };

  // ---- renderer, camera, controls, observers (once) -----------------------------------
  useEffect(() => {
    const host = canvasHostRef.current;
    const wrap = wrapRef.current;
    if (!host || !wrap) return;
    let renderer: THREE.WebGLRenderer;
    try {
      renderer = new THREE.WebGLRenderer({ antialias: true, alpha: false });
    } catch {
      setFailed(true);
      return;
    }
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    const canvas = renderer.domElement;
    canvas.style.display = 'block';
    canvas.style.width = '100%';
    canvas.style.height = '100%';
    canvas.style.touchAction = 'none';
    canvas.style.outline = 'none';
    canvas.setAttribute('role', 'img');
    canvas.setAttribute('aria-label', '3D view of the mechanism');
    host.appendChild(canvas);

    const scene = new THREE.Scene();
    const camera = new THREE.PerspectiveCamera(FOV, 1, 0.1, 1e6);
    camera.up.set(0, 0, 1);
    camera.position.set(800, -1000, 600);
    const hemi = new THREE.HemisphereLight(0xffffff, 0x8a8f98, 1.6);
    hemi.position.set(0, 0, 1);
    const sun = new THREE.DirectionalLight(0xffffff, 1.6);
    sun.position.set(0.6, -0.8, 1.4);
    scene.add(hemi, sun, sun.target);

    const layer = new ShapeLayer();
    scene.add(layer.root);
    layerRef.current = layer;

    const controls = new OrbitControls(camera, canvas);
    controls.enableDamping = false;
    controls.screenSpacePanning = true;
    controls.mouseButtons = { LEFT: THREE.MOUSE.ROTATE, MIDDLE: THREE.MOUSE.DOLLY, RIGHT: THREE.MOUSE.PAN };
    controls.touches = { ONE: THREE.TOUCH.ROTATE, TWO: THREE.TOUCH.DOLLY_PAN };

    let raf = 0;
    const ctx: Ctx = {
      renderer,
      scene,
      camera,
      controls,
      width: 1,
      height: 1,
      requestRender: () => {
        if (raf) return;
        raf = requestAnimationFrame(() => {
          raf = 0;
          // keep the light coming from over the viewer's shoulder
          sun.position.copy(camera.position).sub(controls.target).normalize().add(new THREE.Vector3(0, 0, 0.8));
          scene.updateMatrixWorld();
          renderer.render(scene, camera);
          positionLabels(ctx);
        });
      },
    };
    ctxRef.current = ctx;
    controls.addEventListener('change', ctx.requestRender);

    const resize = () => {
      const w = Math.max(1, wrap.clientWidth);
      const h = Math.max(1, wrap.clientHeight);
      if (w === ctx.width && h === ctx.height) return;
      ctx.width = w;
      ctx.height = h;
      renderer.setSize(w, h, false);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      ctx.requestRender();
    };
    resize();
    const ro = new ResizeObserver(resize);
    ro.observe(wrap);

    // theme changes
    const bump = () => setThemeVersion((v) => v + 1);
    const mo = new MutationObserver(bump);
    mo.observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] });
    const mq = window.matchMedia ? window.matchMedia('(prefers-color-scheme: dark)') : null;
    mq?.addEventListener('change', bump);

    // picking: click (not drag) selects, hover shows a label
    const pick = (clientX: number, clientY: number): string | null => {
      const view = viewRef.current;
      if (!view) return null;
      const rect = canvas.getBoundingClientRect();
      const x = clientX - rect.left;
      const y = clientY - rect.top;
      scene.updateMatrixWorld();
      const v = new THREE.Vector3();
      const edge = new THREE.Vector3();
      const right = new THREE.Vector3().setFromMatrixColumn(camera.matrixWorld, 0);
      let best: string | null = null;
      let bestD = Infinity;
      let bestDepth = Infinity;
      for (const p of view.points) {
        if (!isVisible(p.mesh)) continue;
        p.mesh.getWorldPosition(v);
        const r = p.mesh.getWorldScale(edge).x;
        edge.copy(v).addScaledVector(right, r);
        v.project(camera);
        edge.project(camera);
        if (v.z > 1 || v.z < -1) continue;
        const sx = ((v.x + 1) / 2) * rect.width;
        const sy = ((1 - v.y) / 2) * rect.height;
        const rad = Math.abs(((edge.x - v.x) / 2) * rect.width);
        const dist = Math.hypot(sx - x, sy - y);
        const tol = Math.max(8, rad + 3);
        if (dist > tol) continue;
        // prefer the nearest to the cursor, then the nearest to the camera
        if (dist < bestD - 2 || (Math.abs(dist - bestD) <= 2 && v.z < bestDepth)) {
          best = p.id;
          bestD = dist;
          bestDepth = v.z;
        }
      }
      return best;
    };
    let down: { x: number; y: number; id: number } | null = null;
    const onDown = (e: PointerEvent) => {
      down = e.button === 0 ? { x: e.clientX, y: e.clientY, id: e.pointerId } : null;
    };
    const onUp = (e: PointerEvent) => {
      if (!down || e.pointerId !== down.id) return;
      const moved = Math.hypot(e.clientX - down.x, e.clientY - down.y);
      down = null;
      if (moved > CLICK_SLOP) return;
      const id = pick(e.clientX, e.clientY);
      const report = onShapeHitRef.current;
      if (!id && report) {
        // no point under the pointer: a click on a shape picks the face there
        const rect = canvas.getBoundingClientRect();
        const ray = new THREE.Raycaster();
        ray.setFromCamera(new THREE.Vector2(((e.clientX - rect.left) / rect.width) * 2 - 1, 1 - ((e.clientY - rect.top) / rect.height) * 2), camera);
        const hit = layer.pick(ray);
        if (hit) {
          report(hit);
          return;
        }
      }
      onSelectRef.current(id);
    };
    const onMove = (e: PointerEvent) => {
      if (e.buttons !== 0) return;
      const id = pick(e.clientX, e.clientY);
      canvas.style.cursor = id ? 'pointer' : onShapeHitRef.current ? 'crosshair' : '';
      if (id !== hoveredRef.current) {
        hoveredRef.current = id;
        viewRef.current?.setHighlight(selectedRef.current, id);
        ctx.requestRender();
      }
    };
    const onLeave = () => {
      if (hoveredRef.current !== null) {
        hoveredRef.current = null;
        viewRef.current?.setHighlight(selectedRef.current, null);
        ctx.requestRender();
      }
    };
    canvas.addEventListener('pointerdown', onDown);
    canvas.addEventListener('pointerup', onUp);
    canvas.addEventListener('pointermove', onMove);
    canvas.addEventListener('pointerleave', onLeave);

    return () => {
      lastFit.current = null;
      cancelAnimationFrame(raf);
      raf = 0;
      ro.disconnect();
      mo.disconnect();
      mq?.removeEventListener('change', bump);
      canvas.removeEventListener('pointerdown', onDown);
      canvas.removeEventListener('pointerup', onUp);
      canvas.removeEventListener('pointermove', onMove);
      canvas.removeEventListener('pointerleave', onLeave);
      controls.removeEventListener('change', ctx.requestRender);
      controls.dispose();
      viewRef.current?.dispose();
      viewRef.current = null;
      layer.dispose();
      layerRef.current = null;
      renderer.dispose();
      renderer.forceContextLoss();
      canvas.remove();
      ctxRef.current = null;
    };
  }, []);

  // ---- (re)build the scene content --------------------------------------------------------
  const [view, setView] = useState<MechanismView | null>(null);
  useEffect(() => {
    const ctx = ctxRef.current;
    if (!ctx) return;
    const palette = readPalette();
    ctx.renderer.setClearColor(new THREE.Color(palette.stage), 1);
    let built: MechanismView;
    try {
      built = buildMechanism({
        model,
        result,
        compare: compareModel ? { model: compareModel, result: compareResult as SweepResult } : null,
        variables: stableVars,
        palette,
      });
    } catch (err) {
      console.error('Viewport: could not build the scene', err);
      ctx.requestRender();
      return;
    }
    ctx.scene.add(built.root);
    viewRef.current = built;
    built.setStep(clampStep(result, stepRef.current));
    built.setHighlight(selectedRef.current, hoveredRef.current);
    setView(built);
    ctx.requestRender();
    return () => {
      built.dispose();
      if (viewRef.current === built) viewRef.current = null;
    };
  }, [model, result, compareModel, compareResult, stableVars, themeVersion]);

  // ---- step (cheap) ------------------------------------------------------------------------
  useEffect(() => {
    const s = clampStep(result, stepIndex);
    stepRef.current = s;
    const v = viewRef.current;
    if (!v) return;
    v.setGapPair(gapA && gapB ? { a: gapA, b: gapB } : null);
    v.setStep(s);
    layerRef.current?.place((body, out) => v.bodyMatrix(body, out));
    ctxRef.current?.requestRender();
  }, [stepIndex, result, view, gapA, gapB]);

  // ---- imported shapes ---------------------------------------------------------------------
  const [shapesVersion, setShapesVersion] = useState(0);
  useEffect(() => {
    const layer = layerRef.current;
    if (!layer) return;
    layer.set(shapes ?? []);
    const v = viewRef.current;
    if (v) layer.place((body, out) => v.bodyMatrix(body, out));
    setShapesVersion((n) => n + 1);
    ctxRef.current?.requestRender();
  }, [shapes, view]);
  useEffect(() => {
    const layer = layerRef.current;
    if (!layer) return;
    layer.mark(shapeMark, readPalette().accent, (viewRef.current?.pointRadius ?? 4) * 0.8);
    ctxRef.current?.requestRender();
  }, [shapeMark, shapesVersion, themeVersion]);
  useEffect(() => {
    const canvas = ctxRef.current?.renderer.domElement;
    if (canvas && !picking && canvas.style.cursor === 'crosshair') canvas.style.cursor = '';
  }, [picking]);

  // ---- selection -------------------------------------------------------------------------
  useEffect(() => {
    viewRef.current?.setHighlight(selectedPoint, hoveredRef.current);
    ctxRef.current?.requestRender();
  }, [selectedPoint, view]);

  // ---- framing -----------------------------------------------------------------------------
  const fit = () => {
    const ctx = ctxRef.current;
    const v = viewRef.current;
    if (!ctx || !v) return;
    // the mechanism over its whole motion, and the imported shapes where they are now
    const all = new THREE.Box3();
    const hasShapes = layerRef.current?.bounds(all) ?? false;
    const whole = v.bounds.clone();
    if (hasShapes) {
      const around = all.getBoundingSphere(new THREE.Sphere());
      if (v.points.length === 0) whole.copy(around);
      else {
        const gapTo = whole.center.distanceTo(around.center);
        if (gapTo + around.radius > whole.radius) {
          // the smallest sphere around both
          const reach = Math.max(whole.radius, around.radius, (gapTo + whole.radius + around.radius) / 2);
          if (gapTo > 1e-9 && reach > Math.max(whole.radius, around.radius)) whole.center.lerp(around.center, (reach - whole.radius) / gapTo);
          else if (around.radius > whole.radius) whole.center.copy(around.center);
          whole.radius = reach;
        }
      }
    }
    const { center, radius } = whole;
    const size = Math.max(v.diag, 2 * radius);
    const r = Math.max(radius, 1e-3);
    const vfov = THREE.MathUtils.degToRad(FOV);
    const hfov = 2 * Math.atan(Math.tan(vfov / 2) * ctx.camera.aspect);
    const dist = (r / Math.sin(Math.min(vfov, hfov) / 2)) * 1.18;
    const dir = new THREE.Vector3(1, -1.35, 0.85).normalize();
    ctx.camera.position.copy(center).addScaledVector(dir, dist);
    ctx.camera.near = Math.max(dist / 1000, size * 0.002);
    ctx.camera.far = dist + size * 60;
    ctx.camera.updateProjectionMatrix();
    ctx.controls.target.copy(center);
    ctx.controls.minDistance = size * 0.02;
    ctx.controls.maxDistance = size * 25;
    ctx.controls.update();
    ctx.requestRender();
  };
  useEffect(() => {
    if (!ctxRef.current || !viewRef.current || lastFit.current === fitKey) return;
    lastFit.current = fitKey;
    fit();
  }, [fitKey, view]);

  return (
    <div
      ref={wrapRef}
      style={{ position: 'relative', width: '100%', height: '100%', minWidth: 0, minHeight: 0, overflow: 'hidden', background: 'var(--stage)' }}
    >
      <div ref={canvasHostRef} style={{ position: 'absolute', inset: 0 }} />
      <div style={{ position: 'absolute', inset: 0, pointerEvents: 'none', overflow: 'hidden' }} aria-hidden="true">
        <div ref={axisLabelsRef}>
          {(view?.axisLabels ?? []).map((a) => (
            <div
              key={a.text}
              style={{
                position: 'absolute',
                left: 0,
                top: 0,
                font: '600 11px/1 var(--font)',
                color: a.color,
                display: 'none',
                pointerEvents: 'none',
              }}
            >
              {a.text}
            </div>
          ))}
        </div>
        <div ref={gapLabelRef} className="gap-label" style={{ ...labelStyle, fontWeight: 600, opacity: 0.94 }} />
        <div ref={hovLabelRef} style={labelStyle} />
        <div ref={selLabelRef} style={{ ...labelStyle, borderColor: 'var(--accent)', fontWeight: 600 }} />
      </div>
      {!failed && (
        <button type="button" className="button view-fit" onClick={fit} title="Frame the whole mechanism">
          Fit view
        </button>
      )}
      {failed && (
        <div
          role="img"
          aria-label="3D view of the mechanism"
          style={{ position: 'absolute', inset: 0, display: 'grid', placeItems: 'center', font: '13px var(--font)', color: 'var(--muted)' }}
        >
          3D view unavailable: this browser could not start WebGL.
        </div>
      )}
    </div>
  );
}

function isVisible(o: THREE.Object3D): boolean {
  for (let x: THREE.Object3D | null = o; x; x = x.parent) if (!x.visible) return false;
  return true;
}
