/** A number for display: about four significant figures, no trailing noise. */
export function fmt(v: number): string {
  if (!Number.isFinite(v)) return '–';
  const a = Math.abs(v);
  const digits = a >= 1000 ? 0 : a >= 100 ? 1 : a >= 10 ? 2 : 3;
  const s = groupThousands(v.toLocaleString('en-US', { maximumFractionDigits: digits }));
  return s === '-0' ? '0' : s;
}

/** Narrow no-break space: groups thousands without a comma, which an input could read as a decimal mark. */
export const THIN = '\u202f';

/** Replace the comma thousands separator of an en-US formatted number with a narrow no-break space. */
export function groupThousands(s: string): string {
  return s.replace(/,/g, THIN);
}

export function percentChange(before: number, after: number): string {
  if (!Number.isFinite(before) || !Number.isFinite(after) || before === 0) return '';
  if (before * after < 0) return ''; // a percentage of a value that changed sign says nothing
  const p = ((after - before) / Math.abs(before)) * 100;
  const a = Math.abs(p);
  const digits = a < 10 ? 1 : 0;
  if (a < 0.05) return '0%'; // would read "−0.0%"
  return `${p > 0 ? '+' : '−'}${groupThousands(a.toLocaleString('en-US', { minimumFractionDigits: digits, maximumFractionDigits: digits }))}%`;
}

export const AXIS_NAME = ['X', 'Y', 'Z'] as const;

export function uid(prefix: string, taken: Iterable<string>): string {
  const used = new Set(taken);
  for (let i = 1; ; i++) {
    const id = `${prefix}${i}`;
    if (!used.has(id)) return id;
  }
}

/** A share as a percentage without sign: 0.096 reads "9.6%". */
export function percentOf(share: number): string {
  if (!Number.isFinite(share)) return '–';
  const p = 100 * share;
  return `${groupThousands(p.toLocaleString('en-US', { maximumFractionDigits: p < 10 ? 1 : 0 }))}%`;
}
