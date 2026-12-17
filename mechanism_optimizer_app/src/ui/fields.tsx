import { useEffect, useRef, useState } from 'react';

const show = (v: number): string => (Number.isFinite(v) ? String(Math.round(v * 1000) / 1000) : '');

/** Number input that tolerates half-typed values ("-", "1.") and reports only real numbers. */
export function Num(props: {
  value: number;
  onChange: (v: number) => void;
  label: string;
  id?: string;
  step?: number;
  min?: number;
  className?: string;
}) {
  const [text, setText] = useState(show(props.value));
  const focused = useRef(false);
  useEffect(() => {
    if (!focused.current) setText(show(props.value));
  }, [props.value]);
  return (
    <input
      id={props.id}
      className={`num ${props.className ?? ''}`}
      type="text"
      inputMode="decimal"
      aria-label={props.label}
      title={props.label}
      value={text}
      onFocus={(e) => {
        focused.current = true;
        e.currentTarget.select();
      }}
      onBlur={() => {
        focused.current = false;
        setText(show(props.value));
      }}
      onChange={(e) => {
        const t = e.target.value.replace(',', '.');
        setText(t);
        const n = Number(t);
        if (t.trim() !== '' && Number.isFinite(n) && (props.min === undefined || n >= props.min)) props.onChange(n);
      }}
      onKeyDown={(e) => {
        if (e.key !== 'ArrowUp' && e.key !== 'ArrowDown') return;
        e.preventDefault();
        const step = (props.step ?? 1) * (e.shiftKey ? 10 : 1);
        const next = Math.round((props.value + (e.key === 'ArrowUp' ? step : -step)) * 1000) / 1000;
        if (props.min === undefined || next >= props.min) {
          props.onChange(next);
          setText(show(next));
        }
      }}
    />
  );
}

export function Text(props: { value: string; onChange: (v: string) => void; label: string; className?: string }) {
  return (
    <input
      className={`text ${props.className ?? ''}`}
      type="text"
      aria-label={props.label}
      title={props.label}
      value={props.value}
      onChange={(e) => props.onChange(e.target.value)}
    />
  );
}

export interface Option {
  value: string;
  label: string;
  group?: string;
}

export function Pick(props: {
  value: string;
  options: Option[];
  onChange: (v: string) => void;
  label: string;
  className?: string;
}) {
  const known = props.options.some((o) => o.value === props.value);
  const groups: string[] = [];
  for (const o of props.options) if (o.group && !groups.includes(o.group)) groups.push(o.group);
  return (
    <select
      className={`pick ${props.className ?? ''} ${known ? '' : 'is-missing'}`}
      aria-label={props.label}
      title={props.label}
      value={known ? props.value : ''}
      onChange={(e) => props.onChange(e.target.value)}
    >
      {!known && <option value="">Choose…</option>}
      {groups.length === 0
        ? props.options.map((o) => (
            <option key={o.value} value={o.value}>
              {o.label}
            </option>
          ))
        : groups.map((g) => (
            <optgroup key={g} label={g}>
              {props.options
                .filter((o) => o.group === g)
                .map((o) => (
                  <option key={o.value} value={o.value}>
                    {o.label}
                  </option>
                ))}
            </optgroup>
          ))}
    </select>
  );
}

export function Check(props: { checked: boolean; onChange: (v: boolean) => void; children: React.ReactNode }) {
  return (
    <label className="check">
      <input type="checkbox" checked={props.checked} onChange={(e) => props.onChange(e.target.checked)} />
      <span>{props.children}</span>
    </label>
  );
}

export function RemoveButton(props: { label: string; onClick: () => void }) {
  return (
    <button type="button" className="icon-button" aria-label={props.label} title={props.label} onClick={props.onClick}>
      <svg viewBox="0 0 16 16" width="14" height="14" aria-hidden="true">
        <path d="M4 4l8 8M12 4l-8 8" stroke="currentColor" strokeWidth="1.6" strokeLinecap="round" fill="none" />
      </svg>
    </button>
  );
}
