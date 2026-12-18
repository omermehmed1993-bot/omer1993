// Files to take the mechanism elsewhere: MuJoCo and URDF for simulation with
// contact, and the model itself as JSON, which can also be read back in.
import { useEffect, useMemo, useRef, useState } from 'react';
import { MAX_STEPS, toMJCF, toURDF, validateModel, type Model } from '../core';

type Kind = 'mjcf' | 'urdf' | 'json' | 'open';

const TABS: { id: Kind; label: string }[] = [
  { id: 'mjcf', label: 'MuJoCo (MJCF)' },
  { id: 'urdf', label: 'URDF' },
  { id: 'json', label: 'Model file (JSON)' },
  { id: 'open', label: 'Open a model file' },
];

interface Downloads {
  save: (file: { filename: string; data: string | Blob }) => Promise<unknown>;
}
interface Hosted {
  use?: (name: string) => Promise<unknown>;
}

const fileName = (model: Model, ext: string) => `${(model.name || 'mechanism').replace(/[^A-Za-z0-9_-]+/g, '_').replace(/^_+|_+$/g, '') || 'mechanism'}.${ext}`;

/** Whether `value` has the parts of a model; the solver's own checks say the rest. */
function looksLikeModel(value: unknown): value is Model {
  const m = value as Partial<Model> | null;
  return (
    !!m &&
    typeof m === 'object' &&
    Array.isArray(m.points) &&
    Array.isArray(m.bodies) &&
    Array.isArray(m.joints) &&
    Array.isArray(m.links) &&
    Array.isArray(m.loads) &&
    Array.isArray(m.gravity) &&
    !!m.sweep &&
    !!m.optimization
  );
}

export function ExportDialog(props: { model: Model; shapeCount: number; onOpen: (model: Model) => void; onClose: () => void }) {
  const { model } = props;
  const [kind, setKind] = useState<Kind>('mjcf');
  const [note, setNote] = useState('');
  const [pasted, setPasted] = useState('');
  const [problem, setProblem] = useState('');
  const dialogRef = useRef<HTMLDialogElement>(null);
  const fileRef = useRef<HTMLInputElement>(null);
  // Saving a file: through the host when the page runs as a hosted artifact (it may offer none), by a link elsewhere.
  const hosted = (window as unknown as { claude?: Hosted }).claude;
  const [downloads, setDownloads] = useState<Downloads | null>(null);
  useEffect(() => {
    let live = true;
    hosted?.use?.('downloads').then(
      (d) => live && setDownloads((d as Downloads | null) ?? null),
      () => undefined,
    );
    return () => {
      live = false;
    };
  }, []);
  const canSave = hosted ? !!downloads : true;

  useEffect(() => {
    const d = dialogRef.current;
    if (d && !d.open) d.showModal();
  }, []);

  const made = useMemo(() => {
    try {
      if (kind === 'mjcf') return { ...toMJCF(model), name: fileName(model, 'xml'), failed: '' };
      if (kind === 'urdf') return { ...toURDF(model), name: fileName(model, 'urdf'), failed: '' };
      if (kind === 'json') return { text: JSON.stringify(model, null, 2), notes: [] as string[], name: fileName(model, 'json'), failed: '' };
    } catch (e) {
      return { text: '', notes: [] as string[], name: '', failed: e instanceof Error ? e.message : 'The file could not be written.' };
    }
    return { text: '', notes: [] as string[], name: '', failed: '' };
  }, [kind, model]);

  const blocking = useMemo(() => validateModel(model).filter((i) => i.level === 'error'), [model]);

  const copy = async () => {
    try {
      await navigator.clipboard.writeText(made.text);
      setNote('Copied.');
    } catch {
      setNote('Copying was refused by the browser. Select the text below and copy it by hand.');
    }
  };
  const save = async () => {
    try {
      if (downloads) await downloads.save({ filename: made.name, data: made.text });
      else {
        const url = URL.createObjectURL(new Blob([made.text], { type: 'text/plain' }));
        const a = document.createElement('a');
        a.href = url;
        a.download = made.name;
        a.click();
        window.setTimeout(() => URL.revokeObjectURL(url), 1000);
      }
      setNote(`Saved as ${made.name}.`);
    } catch {
      setNote('The file was not saved. Use Copy instead.');
    }
  };
  const open = (text: string) => {
    setProblem('');
    let value: unknown;
    try {
      value = JSON.parse(text);
    } catch {
      setProblem('This is not a model file: it is not valid JSON.');
      return;
    }
    // a file saved by this page, or a bare model
    const candidate = (value as { model?: unknown } | null)?.model ?? value;
    if (!looksLikeModel(candidate)) {
      setProblem('This is not a model file of this tool: it has no points, bodies, joints, rods, loads, range of motion and goal.');
      return;
    }
    // Sizes this page can show and work out without standing still for a long time.
    const counts: [string, number, number][] = [
      ['points', candidate.points.length, 2000],
      ['parts', candidate.bodies.length, 500],
      ['joints', candidate.joints.length, 500],
      ['rods and actuators', candidate.links.length, 500],
      ['loads', candidate.loads.length, 500],
    ];
    const tooMany = counts.find(([, n, most]) => n > most);
    if (tooMany) {
      setProblem(`This model has ${tooMany[1].toLocaleString('en-US')} ${tooMany[0]}; this tool takes up to ${tooMany[2].toLocaleString('en-US')}.`);
      return;
    }
    const steps = (candidate.sweep as { steps?: unknown }).steps;
    if (typeof steps !== 'number' || !Number.isFinite(steps) || steps < 1 || steps > MAX_STEPS) {
      setProblem(`This model file asks for ${typeof steps === 'number' ? steps.toLocaleString('en-US') : 'an unreadable number of'} steps in its range of motion; this tool takes 1 to ${MAX_STEPS}.`);
      return;
    }
    try {
      validateModel(candidate);
    } catch {
      setProblem('This model file is damaged: its contents cannot be checked.');
      return;
    }
    props.onOpen(candidate);
    props.onClose();
  };

  return (
    <dialog ref={dialogRef} className="dialog" aria-label="Export and open" onClose={props.onClose} onCancel={props.onClose}>
      <div className="dialog-head">
        <h2>Export</h2>
        <button type="button" className="button button-quiet" onClick={props.onClose}>
          Close
        </button>
      </div>
      <div className="tabs" role="tablist" aria-label="What to export">
        {TABS.map((t) => (
          <button
            key={t.id}
            type="button"
            role="tab"
            aria-selected={kind === t.id}
            className={kind === t.id ? 'tab is-active' : 'tab'}
            onClick={() => {
              setKind(t.id);
              setNote('');
              setProblem('');
            }}
          >
            {t.label}
          </button>
        ))}
      </div>

      {kind !== 'open' && (
        <div className="dialog-body">
          {kind === 'mjcf' && (
            <p className="hint">
              The mechanism for MuJoCo, where it can be simulated over time with contact between parts: joints, loops, rods,
              actuators, stops, masses, and the round bars of the parts as collision shapes. Lengths are in metres there.
            </p>
          )}
          {kind === 'urdf' && (
            <p className="hint">
              The mechanism for ROS and other tools that read URDF. URDF holds a tree of links only, so joints that close a loop,
              rods, actuators and loads are listed in the notes below instead of in the file.
            </p>
          )}
          {kind === 'json' && (
            <p className="hint">
              The model as this tool keeps it, to store or to send to someone. Open it again under "Open a model file".
              {props.shapeCount > 0 ? ' Imported CAD shapes are not part of the file.' : ''}
            </p>
          )}
          {blocking.length > 0 && kind !== 'json' && (
            <p className="issue issue-error">The model has errors (see the list under the 3D view); the file may not load until they are corrected.</p>
          )}
          {made.failed ? (
            <p className="issue issue-error">{made.failed}</p>
          ) : (
            <>
              <div className="button-row">
                <button type="button" className="button button-primary" onClick={copy}>
                  Copy
                </button>
                {canSave && (
                  <button type="button" className="button" onClick={save}>
                    Save as {made.name}
                  </button>
                )}
                <span className="now" role="status">
                  {note}
                </span>
              </div>
              <textarea className="export-text" readOnly aria-label="File contents" value={made.text} spellCheck={false} onFocus={(e) => e.currentTarget.select()} />
              {made.notes.length > 0 && (
                <>
                  <h3>What to know about this file</h3>
                  <ul className="export-notes">
                    {made.notes.map((n, i) => (
                      <li key={i}>{n}</li>
                    ))}
                  </ul>
                </>
              )}
            </>
          )}
        </div>
      )}

      {kind === 'open' && (
        <div className="dialog-body">
          <p className="hint">Replaces the model shown now with one saved earlier as a model file. Undo in the top bar brings the current one back.</p>
          <div className="button-row">
            <button type="button" className="button" onClick={() => fileRef.current?.click()}>
              Choose a file…
            </button>
            <input
              ref={fileRef}
              type="file"
              accept=".json,application/json"
              hidden
              aria-label="Model file to open"
              onChange={(e) => {
                const file = e.target.files?.[0];
                e.target.value = '';
                if (file) void file.text().then(open, () => setProblem('The file could not be read.'));
              }}
            />
            <span className="field-label">or paste its contents:</span>
          </div>
          <textarea className="export-text" aria-label="Model file contents to open" value={pasted} spellCheck={false} onChange={(e) => setPasted(e.target.value)} />
          <div className="button-row">
            <button type="button" className="button button-primary" disabled={pasted.trim() === ''} onClick={() => open(pasted)}>
              Open this model
            </button>
          </div>
          {problem && (
            <p className="issue issue-error" role="alert">
              {problem}
            </p>
          )}
        </div>
      )}
    </dialog>
  );
}
