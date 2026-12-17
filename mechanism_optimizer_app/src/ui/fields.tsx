import { useEffect, useId, useRef, useState } from 'react';

/** Three decimals for ordinary values; four significant figures for small ones (an inertia of 0.00028 is not 0). */
const show = (v: number): string => {
  if (!Number.isFinite(v)) return '';
  const a = Math.abs(v);
  return String(a >= 1 || a < 1e-9 ? Math.round(v * 1000) / 1000 : Number(v.toPrecision(4)));
};

/** Reads typed text as a number. A single comma is taken as a decimal mark (3,5 is 3.5). */
export function parseNumber(text: string): number {
  const t = text.trim();
  if (t === '') return NaN;
  const commas = (t.match(/,/g) ?? []).length;
  if (commas > 1 || (commas === 1 && t.includes('.'))) return NaN;
  if (!/^[+-]?(\d+([.,]\d*)?|[.,]\d+)(e[+-]?\d+)?$/i.test(t)) return NaN;
  return Number(t.replace(',', '.'));
}

/** What is wrong with a value for a field with these limits, or '' if it is fine. */
export function rangeProblem(n: number, min?: number, max?: number, integer?: boolean): string {
  if (!Number.isFinite(n)) return 'Enter a number';
  if (integer && !Number.isInteger(n)) return 'Must be a whole number';
  if (min !== undefined && max !== undefined && (n < min || n > max)) return `Between ${show(min)} and ${show(max)}`;
  if (min !== undefined && n < min) return `Must be ${show(min)} or more`;
  if (max !== undefined && n > max) return `Must be ${show(max)} or less`;
  return '';
}

/**
 * Number input that tolerates half-typed values ("-", "1.") and reports only valid numbers.
 * A value it cannot accept marks the field in red while typing; on leaving the field the
 * last valid value comes back and the reason stays readable for a few seconds: in a line
 * under the field when `hint` is set, otherwise as the field's tooltip.
 */
export function Num(props: NumProps & { value: number; onChange: (v: number) => void }) {
  return <NumberInput {...props} optional={false} onChange={(v) => v !== undefined && props.onChange(v)} />;
}

/**
 * Like Num, for a value that may be left unset: an empty field means "not set" and reports
 * `undefined`. `placeholder` is shown while the field is empty.
 */
export function OptionalNum(props: NumProps & { value: number | undefined; onChange: (v: number | undefined) => void; placeholder?: string }) {
  return <NumberInput {...props} optional />;
}

interface NumProps {
  label: string;
  id?: string;
  step?: number;
  min?: number;
  max?: number;
  integer?: boolean;
  hint?: boolean;
  className?: string;
}

function NumberInput(
  props: NumProps & {
    value: number | undefined;
    onChange: (v: number | undefined) => void;
    optional: boolean;
    placeholder?: string;
  },
) {
  const shown = (v: number | undefined) => (v === undefined ? '' : show(v));
  const keptText = (v: number | undefined) => (v === undefined ? 'kept it empty' : `kept ${show(v)}`);
  const [text, setText] = useState(shown(props.value));
  const [problem, setProblem] = useState('');
  const [after, setAfter] = useState('');
  const focused = useRef(false);
  const timer = useRef<number | null>(null);
  const hintId = useId();
  useEffect(() => {
    if (!focused.current) setText(shown(props.value));
  }, [props.value]);
  useEffect(
    () => () => {
      if (timer.current !== null) window.clearTimeout(timer.current);
    },
    [],
  );
  const message = problem || after;
  const check = (n: number) => rangeProblem(n, props.min, props.max, props.integer);
  return (
    <>
      <input
        id={props.id}
        className={`num ${props.className ?? ''} ${message ? 'is-invalid' : ''}`}
        type="text"
        inputMode="decimal"
        aria-label={props.label}
        aria-invalid={message ? true : undefined}
        aria-describedby={message && props.hint ? hintId : undefined}
        title={message ? `${props.label}: ${message}` : props.label}
        placeholder={props.placeholder}
        value={text}
        onFocus={(e) => {
          focused.current = true;
          setAfter('');
          e.currentTarget.select();
        }}
        onBlur={() => {
          focused.current = false;
          setText(shown(props.value));
          if (problem) {
            setAfter(`${problem}; ${keptText(props.value)}`);
            setProblem('');
            if (timer.current !== null) window.clearTimeout(timer.current);
            timer.current = window.setTimeout(() => setAfter(''), 5000);
          }
        }}
        onChange={(e) => {
          const t = e.target.value;
          setText(t);
          if (props.optional && t.trim() === '') {
            // An empty optional field is a valid answer: the value is not set.
            setProblem('');
            props.onChange(undefined);
            return;
          }
          const n = parseNumber(t);
          // Half-typed text ("", "-", ".", "1e") is not an error yet; it is simply not applied.
          const halfTyped = !Number.isFinite(n) && /^[+-]?[.,]?$|e[+-]?$/i.test(t.trim());
          const why = halfTyped ? '' : check(n);
          setProblem(why);
          if (!halfTyped && !why) props.onChange(n);
        }}
        onKeyDown={(e) => {
          if (e.key !== 'ArrowUp' && e.key !== 'ArrowDown') return;
          e.preventDefault();
          const step = (props.step ?? 1) * (e.shiftKey ? 10 : 1);
          const from = props.value ?? 0;
          const next = Math.round((from + (e.key === 'ArrowUp' ? step : -step)) * 1000) / 1000;
          if (!check(next)) {
            props.onChange(next);
            setText(show(next));
            setProblem('');
          }
        }}
      />
      {props.hint && message && (
        <span id={hintId} className="num-hint" role="status">
          {message}
        </span>
      )}
    </>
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
    <button
      type="button"
      className="icon-button"
      aria-label={props.label}
      title={props.label}
      // Keep the click and focus to this button: the row around it selects on click and focus.
      onFocus={(e) => e.stopPropagation()}
      onClick={(e) => {
        e.stopPropagation();
        props.onClick();
      }}
    >
      <svg viewBox="0 0 16 16" width="14" height="14" aria-hidden="true">
        <path d="M4 4l8 8M12 4l-8 8" stroke="currentColor" strokeWidth="1.6" strokeLinecap="round" fill="none" />
      </svg>
    </button>
  );
}
