// Colours for the 3D view, read from the CSS custom properties in tokens.css.

export interface Palette {
  stage: string;
  stageGrid: string;
  ink: string;
  muted: string;
  line: string;
  panel: string;
  accent: string;
  load: string;
  ground: string;
  good: string;
  crit: string;
  bodies: string[];
}

const FALLBACK: Palette = {
  stage: '#dfe5eb',
  stageGrid: '#c3ccd6',
  ink: '#15202b',
  muted: '#586675',
  line: '#c9d1d9',
  panel: '#f9fafb',
  accent: '#2148c0',
  load: '#c2410c',
  ground: '#6b7785',
  good: '#1b7a4b',
  crit: '#b3261e',
  bodies: ['#2f6f8f', '#8a5a16', '#6d4aa3', '#2e7d5b', '#a33d5c', '#4f5d75'],
};

export function readPalette(): Palette {
  if (typeof document === 'undefined') return FALLBACK;
  const cs = getComputedStyle(document.documentElement);
  const v = (name: string, fb: string) => cs.getPropertyValue(name).trim() || fb;
  return {
    stage: v('--stage', FALLBACK.stage),
    stageGrid: v('--stage-grid', FALLBACK.stageGrid),
    ink: v('--ink', FALLBACK.ink),
    muted: v('--muted', FALLBACK.muted),
    line: v('--line', FALLBACK.line),
    panel: v('--panel', FALLBACK.panel),
    accent: v('--accent', FALLBACK.accent),
    load: v('--load', FALLBACK.load),
    ground: v('--ground', FALLBACK.ground),
    good: v('--good', FALLBACK.good),
    crit: v('--crit', FALLBACK.crit),
    bodies: FALLBACK.bodies.map((fb, i) => v(`--body-${i + 1}`, fb)),
  };
}
