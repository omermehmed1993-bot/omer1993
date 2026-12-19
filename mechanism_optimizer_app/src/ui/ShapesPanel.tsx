// The Shapes tab: CAD files read into shapes that move with the parts, mass
// taken from them, and points placed on their holes, pins and faces.
import { useEffect, useRef, useState } from 'react';
import { GROUND, nearestVertex, type Feature, type Model, type Vec3 } from '../core';
import { Check, Num, Pick, RemoveButton, Text, type Option } from './fields';
import { fmt, uid } from './format';
import { UNIT_SCALE, readShapeFile, type FileUnit } from './importShapes';
import { dropMesh, heldMesh, storeMesh } from './shapeStore';
import { MATERIALS, bodyMassFromShapes, describeShape, featureText, freeBodyName, hasMass, massInUse, newShapeId, shapeMass, withHinge, withMassFromShapes, withPoint, type ShapeMeta } from './shapes';
import type { ShapeHit } from './viewport/shapes';

/** A face picked on a shape in the 3D view. */
export interface Picked {
  hit: ShapeHit;
  feature: Feature;
}

const NEW_PART = '+';
const OTHER = 'other';

const volumeText = (mm3: number) => (mm3 >= 1e6 ? `${fmt(mm3 / 1e6)} l` : `${fmt(mm3 / 1000)} cm³`);
const massText = (kg: number) => (kg >= 1 ? `${fmt(kg)} kg` : `${fmt(kg * 1000)} g`);
const at = (p: Vec3) => `(${p.map((v) => fmt(v)).join(', ')})`;

export function ShapesPanel(props: {
  model: Model;
  update: (fn: (m: Model) => Model) => void;
  shapes: ShapeMeta[];
  setShapes: (fn: (s: ShapeMeta[]) => ShapeMeta[]) => void;
  /** New shapes were added: frame the view. */
  onImported: () => void;
  picking: boolean;
  onPicking: (on: boolean) => void;
  picked: Picked | null;
  onClearPicked: () => void;
  onSelectPoint: (id: string | null) => void;
}) {
  const { model, shapes } = props;
  const [unit, setUnit] = useState<FileUnit>('mm');
  const [target, setTarget] = useState<string>(NEW_PART);
  const [busy, setBusy] = useState('');
  const [problem, setProblem] = useState('');
  const [done, setDone] = useState('');
  const fileRef = useRef<HTMLInputElement>(null);

  const bodyOptions: Option[] = model.bodies.map((b) => ({ value: b.id, label: b.id === GROUND ? 'Ground (stands still)' : b.name || '(unnamed)' }));
  const bodyName = (id: string) => model.bodies.find((b) => b.id === id)?.name ?? '(deleted part)';
  const edit = (id: string, fn: (s: ShapeMeta) => ShapeMeta) => props.setShapes((all) => all.map((s) => (s.id === id ? fn(s) : s)));

  const importFiles = async (files: File[]) => {
    setProblem('');
    setDone('');
    const added: ShapeMeta[] = [];
    const problems: string[] = [];
    let next = model;
    for (const file of files) {
      setBusy(`Reading ${file.name}…`);
      // let the message appear before a long read blocks the page
      await new Promise((r) => window.setTimeout(r, 30));
      try {
        const meshes = await readShapeFile(file, unit);
        for (const mesh of meshes) {
          let body = target;
          if (body === NEW_PART || !next.bodies.some((b) => b.id === body)) {
            body = uid('b', next.bodies.map((b) => b.id));
            next = { ...next, bodies: [...next.bodies, { id: body, name: freeBodyName(next, mesh.name), mass: 0 }] };
          }
          const id = newShapeId();
          await storeMesh(id, mesh);
          added.push(describeShape(id, mesh, body, 2700));
        }
      } catch (e) {
        const why = e instanceof Error ? e.message.replace(/\.$/, '') : 'It could not be read';
        // every message names its file: several are read at once
        problems.push(why.includes(file.name) || /STEP reader|STEP files can only/.test(why) ? `${why}.` : `${file.name}: ${why}.`);
      }
    }
    setBusy('');
    if (problems.length > 0) setProblem(problems.join(' '));
    if (added.length === 0) return;
    const withBodies = next;
    if (withBodies !== model) props.update((m) => ({ ...m, bodies: [...m.bodies, ...withBodies.bodies.filter((b) => !m.bodies.some((x) => x.id === b.id))] }));
    props.setShapes((all) => [...all, ...added]);
    const open = added.filter((s) => !s.closed);
    setDone(
      `${added.length} shape${added.length === 1 ? '' : 's'} added: ${added.map((s) => s.name).join(', ')}.` +
        (open.length > 0 ? ` Not a closed solid, so without mass: ${open.map((s) => s.name).join(', ')} (the file may be damaged, or hold surfaces only).` : ''),
    );
    props.onImported();
  };

  /** Said when a shape leaves a part whose mass was taken from its shapes: the part keeps that mass. */
  const massStays = (s: ShapeMeta): string => {
    const body = model.bodies.find((b) => b.id === s.body);
    if (!body || body.id === GROUND || !hasMass(s) || !massInUse(model, shapes, body.id)) return '';
    return `"${body.name}" keeps the mass, centre of mass and inertia that were taken with "${s.name}" on it (${massText(body.mass)}). ${
      shapes.some((x) => x.id !== s.id && x.body === body.id && hasMass(x)) ? 'Use the mass of its remaining shapes below' : 'Change them under Bodies'
    } if that is no longer right.`;
  };
  const remove = (s: ShapeMeta) => {
    setDone(massStays(s));
    void dropMesh(s.id);
    props.setShapes((all) => all.filter((x) => x.id !== s.id));
    if (props.picked?.hit.shape === s.id) props.onClearPicked();
  };
  const move = (s: ShapeMeta, body: string) => {
    setDone(massStays(s));
    edit(s.id, (x) => ({ ...x, body }));
  };

  // Escape leaves picking, wherever the keyboard is.
  useEffect(() => {
    if (!props.picking) return;
    const onKey = (e: KeyboardEvent) => {
      if (e.key === 'Escape') props.onPicking(false);
    };
    window.addEventListener('keydown', onKey);
    return () => window.removeEventListener('keydown', onKey);
  }, [props.picking]);
  // On a narrow screen the 3D view and this panel are a long way apart: go to the view to pick, and
  // come back to what was picked.
  const pickedCard = useRef<HTMLDivElement>(null);
  const stacked = () => window.matchMedia('(max-width: 1100px)').matches;
  const startPicking = (on: boolean) => {
    props.onPicking(on);
    if (on && stacked()) document.querySelector('.stage-view')?.scrollIntoView({ behavior: 'smooth', block: 'start' });
  };
  useEffect(() => {
    if (props.picked && stacked()) pickedCard.current?.scrollIntoView({ behavior: 'smooth', block: 'center' });
  }, [props.picked]);

  // ---- points from the picked face ----
  const picked = props.picked;
  const pickedShape = picked ? shapes.find((s) => s.id === picked.hit.shape) : undefined;
  const addPoint = (name: string, pos: Vec3, hinge?: { body: string; axis: Vec3 }) => {
    const made = withPoint(model, name, pos);
    const next = hinge ? withHinge(made.model, `${name} hinge`, hinge.body, made.id, hinge.axis) : made.model;
    props.update(() => next);
    props.onSelectPoint(made.id);
    const label = next.points.find((p) => p.id === made.id)?.name ?? name;
    setDone(`Added the point "${label}" at ${at(pos)}${hinge ? `, and a hinge between Ground and "${bodyName(hinge.body)}" about that axis. Change its two parts under Joints if it belongs between other parts.` : '.'}`);
  };

  const moving = model.bodies.filter((b) => b.id !== GROUND && shapes.some((s) => s.body === b.id));

  return (
    <>
      <p className="hint">
        Read the parts of your CAD model to see them move, to take their mass and to place points exactly on holes, pins
        and faces. A STEP file keeps the part names and places of an assembly. The shapes are drawn in the position the
        mechanism is drawn in.
      </p>
      <div className="field-row">
        <button type="button" className="button button-primary" disabled={busy !== ''} onClick={() => fileRef.current?.click()}>
          Open STEP, STL or OBJ…
        </button>
        <input
          ref={fileRef}
          type="file"
          accept=".step,.stp,.stl,.obj"
          multiple
          hidden
          aria-label="CAD files to read"
          onChange={(e) => {
            const files = [...(e.target.files ?? [])];
            e.target.value = '';
            if (files.length > 0) void importFiles(files);
          }}
        />
      </div>
      <div className="field-row">
        <span className="field-label">Put each shape on</span>
        <Pick
          label="The part each new shape moves with"
          className="grow"
          value={target}
          options={[{ value: NEW_PART, label: 'A new part named after it' }, ...bodyOptions]}
          onChange={setTarget}
        />
      </div>
      <div className="field-row">
        <span className="field-label">STL and OBJ files are in</span>
        <Pick
          label="Unit of STL and OBJ files"
          value={unit}
          options={(Object.keys(UNIT_SCALE) as FileUnit[]).map((u) => ({ value: u, label: u === 'in' ? 'inches' : u }))}
          onChange={(v) => setUnit(v as FileUnit)}
        />
        <span className="field-label">(a STEP file states its own)</span>
      </div>
      {busy && (
        <p className="now" role="status">
          {busy}
        </p>
      )}
      {problem && (
        <p className="issue issue-error" role="alert">
          {problem}
        </p>
      )}
      {done && (
        <p className="now" role="status">
          {done}
        </p>
      )}

      {shapes.length > 0 && (
        <ul className="cards" aria-label="Shapes">
          {shapes.map((s) => {
            const material = MATERIALS.find((m) => m.density === s.density);
            const known = !!heldMesh(s.id);
            return (
              <li key={s.id} className="card">
                <div className="card-head">
                  <Text label="Shape name" className="grow" value={s.name} onChange={(name) => edit(s.id, (x) => ({ ...x, name }))} />
                  <RemoveButton label={`Remove the shape ${s.name}`} onClick={() => remove(s)} />
                </div>
                <div className="field-row">
                  <span className="field-label">Moves with</span>
                  <Pick label={`${s.name} moves with`} className="grow" value={s.body} options={bodyOptions} onChange={(body) => move(s, body)} />
                  <Check checked={s.visible} onChange={(visible) => edit(s.id, (x) => ({ ...x, visible }))}>
                    Show
                  </Check>
                </div>
                <div className="field-row">
                  <span className="field-label">Material</span>
                  <Pick
                    label={`${s.name} material`}
                    className="grow"
                    value={material ? String(material.density) : OTHER}
                    options={[...MATERIALS.map((m) => ({ value: String(m.density), label: m.name })), { value: OTHER, label: 'Other density' }]}
                    onChange={(v) => v !== OTHER && edit(s.id, (x) => ({ ...x, density: Number(v) }))}
                  />
                  <Num label={`${s.name} density (kg/m³)`} min={0} step={50} value={s.density} onChange={(density) => edit(s.id, (x) => ({ ...x, density }))} />
                  <span className="field-label">kg/m³</span>
                </div>
                <p className="hint">
                  {s.size.map((v) => fmt(v)).join(' × ')} mm, {volumeText(s.volume)}, {massText(shapeMass(s).mass)} at this density,{' '}
                  {s.triangles.toLocaleString('en-US').replace(/,/g, '\u202f')} triangles.
                </p>
                {!model.bodies.some((b) => b.id === s.body) && (
                  <p className="issue">The part this shape moved with is no longer in the model, so it stands still. Choose the part it belongs to.</p>
                )}
                {!s.closed && (
                  <p className="issue">
                    This surface is not closed ({s.openEdges} open edge{s.openEdges === 1 ? '' : 's'}), so it encloses no volume: the
                    volume and mass above are not real and are not used for the mass of the part. Export it from CAD as a solid.
                  </p>
                )}
                {!known && (
                  <p className="issue">
                    The triangles of this shape are not stored in this browser, so it cannot be drawn. Open its file again and remove
                    this entry.
                  </p>
                )}
              </li>
            );
          })}
        </ul>
      )}

      {moving.length > 0 && (
        <section className="block">
          <h2>Mass from the shapes</h2>
          <p className="hint">
            Sets the part's mass, its centre of mass (as a point of its own) and its full inertia from all shapes on it, each at
            its density.
          </p>
          <ul className="rows">
            {moving.map((b) => {
              const got = bodyMassFromShapes(shapes, b.id);
              const count = shapes.filter((s) => s.body === b.id).length;
              const open = shapes.filter((s) => s.body === b.id && !s.closed).length;
              const inUse = massInUse(model, shapes, b.id);
              return (
                <li key={b.id} className="field-row">
                  <span className="grow">
                    <strong>{b.name}</strong>: {count} shape{count === 1 ? '' : 's'}, {got ? massText(got.mass) : 'no mass'}
                    {got ? ` (now ${b.mass > 0 ? massText(b.mass) : 'no mass'})` : ''}
                    {open > 0 ? `; ${open === count ? (count === 1 ? 'it is' : 'they are') : `${open} of them ${open === 1 ? 'is' : 'are'}`} not closed and left out` : ''}
                  </span>
                  <button type="button" className="button" disabled={!got || inUse} onClick={() => props.update((m) => withMassFromShapes(m, shapes, b.id))}>
                    {inUse ? 'In use' : 'Use this mass'}
                  </button>
                </li>
              );
            })}
          </ul>
        </section>
      )}

      {shapes.length > 0 && (
        <section className="block">
          <h2>Points on a shape</h2>
          <div className="field-row">
            <button type="button" className={props.picking ? 'button button-primary' : 'button'} aria-pressed={props.picking} onClick={() => startPicking(!props.picking)}>
              {props.picking ? 'Picking faces: click a shape' : 'Pick a face in the 3D view'}
            </button>
            {props.picking && (
              <button type="button" className="button button-quiet" onClick={() => props.onPicking(false)}>
                Stop
              </button>
            )}
          </div>
          <p className="hint">
            Click a hole, a pin or a flat face of a shape. The tool finds its centre and axis, and a point can be placed there
            exactly. Points are given for the drawn position, whichever position is shown. Escape stops picking. Faces are
            exact for STEP files; an STL or OBJ file has only triangles, so check the diameter it reports.
          </p>
          {picked && pickedShape && (
            <div className="card" aria-label="Picked face" ref={pickedCard}>
              <p className="now">
                <strong>{pickedShape.name}</strong>: {featureText(picked.feature)}.
              </p>
              <p className="hint">
                Centre {at(picked.feature.centre)}, clicked at {at(picked.hit.point)} mm.
              </p>
              <div className="button-row">
                {picked.feature.kind === 'cylinder' && (
                  <>
                    <button type="button" className="button" onClick={() => addPoint(`${pickedShape.name} axis`, picked.feature.centre)}>
                      Add point on its axis
                    </button>
                    {pickedShape.body !== GROUND && model.bodies.some((b) => b.id === pickedShape.body) && (
                      <button
                        type="button"
                        className="button"
                        onClick={() => picked.feature.kind === 'cylinder' && addPoint(`${pickedShape.name} axis`, picked.feature.centre, { body: pickedShape.body, axis: picked.feature.axis })}
                      >
                        Add point and hinge about it
                      </button>
                    )}
                  </>
                )}
                {picked.feature.kind === 'plane' && (
                  <button type="button" className="button" onClick={() => addPoint(`${pickedShape.name} face`, picked.feature.centre)}>
                    Add point at its middle
                  </button>
                )}
                {picked.feature.kind === 'sphere' && (
                  <button type="button" className="button" onClick={() => addPoint(`${pickedShape.name} ball centre`, picked.feature.centre)}>
                    Add point at its centre
                  </button>
                )}
                <button type="button" className="button" onClick={() => addPoint(`${pickedShape.name} point`, picked.hit.point)}>
                  Add point where clicked
                </button>
                <button
                  type="button"
                  className="button"
                  onClick={() => {
                    const mesh = heldMesh(pickedShape.id);
                    if (mesh) addPoint(`${pickedShape.name} corner`, nearestVertex(mesh, picked.hit.point).pos);
                  }}
                >
                  Add point at the nearest corner
                </button>
                <button type="button" className="button button-quiet" onClick={props.onClearPicked}>
                  Clear
                </button>
              </div>
            </div>
          )}
        </section>
      )}
    </>
  );
}
