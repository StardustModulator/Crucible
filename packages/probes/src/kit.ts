// The probe-authoring kit: small builders so every probe looks and behaves the same.
// Rules enforced by test/probes.test.ts:
//   • prompt ≤ 8 words; every text/label ≤ 3 words (math symbols count as words when space-separated)
//   • 4 non-empty hint levels: H1 focus · H2 direction · H3 bracket · H4 sub-step
//   • truth reachable with the widget and judged correct; a clearly wrong answer judged wrong
//   • reveal shows the truth in role 'truth'; hints use role 'hint'
import type { El2, El3, El, Scene2, Scene3, Role, ProbeDef, Prediction, Pose2 } from '@crucible/engine';
import { defineProbe } from '@crucible/engine';
import type { Rng, V2, V3 } from '@crucible/math';

export { defineProbe };
export type { ProbeDef, El, El2, El3, Scene2, Scene3, Role, Rng, V2, V3, Pose2, Prediction };

// ───────────── numbers ─────────────
/** Round to the nearest multiple of `step` (and clean float noise). */
export const snapTo = (x: number, step: number) => Number((Math.round(x / step) * step).toFixed(10));
/** Short display for numbers: integers as-is, otherwise ≤ 2 decimals. */
export const n = (x: number, d = 2) => (Number.isInteger(x) ? String(x) : String(Number(x.toFixed(d)))).replace('-', '−');
export const PI = Math.PI;
/** Narrow a number[] (from @crucible/math) to a fixed-size tuple. */
export const v2 = (x: readonly number[]): V2 => [x[0]!, x[1]!];
export const v3 = (x: readonly number[]): V3 => [x[0]!, x[1]!, x[2]!];
export const DEG = Math.PI / 180;

// ───────────── scenes ─────────────
/** A 2D scene. View is [x0, y0, x1, y1] in world units (y up). */
export const scene2 = (view: readonly [number, number, number, number], ...els: (El2 | false | null | undefined)[]): Scene2 =>
  ({ dim: 2, view, els: els.filter(Boolean) as El2[] });
export const scene3 = (els: (El3 | false | null | undefined)[], view?: Scene3['view']): Scene3 =>
  ({ dim: 3, ...(view ? { view } : {}), els: els.filter(Boolean) as El3[] });

/** A number-line scene from `from` to `to`; leaves vertical room for hops and labels. */
export const lineScene = (from: number, to: number, ...els: (El2 | false | null | undefined)[]) =>
  scene2([from - 0.8, -2.2, to + 0.8, 2.6], { k: 'numberline', from, to, step: 1, role: 'fixed' }, ...els);

/** A planar grid scene centred on the origin with half-width `r`. */
export const gridScene = (r: number, ...els: (El2 | false | null | undefined)[]) =>
  scene2([-r, -r, r, r], { k: 'grid', step: 1, role: 'fixed' }, ...els);

/** A hop drawn as an arc over the number line from a to b. */
export function hop(a: number, b: number, role: Role = 'given', label?: string, h = 0.9): El2[] {
  const H = Math.min(h + Math.abs(b - a) * 0.06, 1.8);
  return [
    { k: 'param', f: (s) => [a + (b - a) * s, H * 4 * s * (1 - s)], from: 0, to: 0.97, role, width: 2.5 },
    { k: 'arrow', from: [a + (b - a) * 0.97, H * 4 * 0.97 * 0.03], to: [b, 0.02], role, width: 2.5 },
    ...(label ? [{ k: 'text', at: [(a + b) / 2 - 0.2, H + 0.35], text: label, role, size: 16 } as El2] : []),
  ];
}
/** n equal hops of size `step` starting at a. */
export const hops = (a: number, step: number, count: number, role: Role = 'given') =>
  Array.from({ length: count }, (_, k) => hop(a + k * step, a + (k + 1) * step, role, undefined, 0.6)).flat();

/** A row of dots (a "pile") starting at `at`, `cols` per row. */
export function pile(count: number, at: V2, role: Role = 'given', cols = 5, gap = 0.45): El2 {
  const pts: V2[] = [];
  for (let k = 0; k < count; k++) pts.push([at[0] + (k % cols) * gap, at[1] - Math.floor(k / cols) * gap]);
  return { k: 'dots', pts, role, size: 7 };
}

// ───────────── hints ─────────────
/** H1 focus: a ring around the thing that matters. */
export const ring = (at: V2, r = 0.45): El2 => ({ k: 'circle', c: at, r, role: 'hint' });
/** H2 direction: an amber arrow. */
export const nudge = (from: V2, to: V2, label?: string): El2 => ({ k: 'arrow', from, to, role: 'hint', ...(label ? { label } : {}) });
/** H3 bracket on a number line (or along y = `y`). */
export const bracket = (a: number, b: number, y = 0): El2 => ({ k: 'interval', a, b, y, role: 'hint' });
/** A short amber note (≤ 3 words / symbols). */
export const note = (at: V2, text: string, size = 16): El2 => ({ k: 'text', at, text, role: 'hint', size });
/** Amber tick / marker point. */
/** H1 for text or a formula: an amber box centred on `at`, w × h world units. */
export const box = (at: V2, w: number, h = 0.6): El2 => ({ k: 'polyline', closed: true, role: 'hint', width: 2.5,
  pts: [[at[0] - w / 2, at[1] - h / 2], [at[0] + w / 2, at[1] - h / 2], [at[0] + w / 2, at[1] + h / 2], [at[0] - w / 2, at[1] + h / 2]] });
export const mark = (at: V2, label?: string): El2 => ({ k: 'point', at, role: 'hint', ...(label ? { label } : {}) });

export const ring3 = (at: V3, r = 0.25): El3 => ({ k: 'sphere3', c: at, r, role: 'hint', opacity: 0.25 });
export const nudge3 = (from: V3, to: V3, label?: string): El3 => ({ k: 'arrow3', from, to, role: 'hint', ...(label ? { label } : {}) });
export const note3 = (at: V3, text: string): El3 => ({ k: 'text3', at, text, role: 'hint' });

// ───────────── reveal ─────────────
export const truthPoint = (at: V2, label?: string): El2 => ({ k: 'point', at, role: 'truth', size: 8, ...(label ? { label } : {}) });
export const truthArrow = (from: V2, to: V2, label?: string): El2 => ({ k: 'arrow', from, to, role: 'truth', width: 3, ...(label ? { label } : {}) });
export const truthText = (at: V2, text: string, size = 20): El2 => ({ k: 'text', at, text, role: 'truth', size });
export const truthFrame = (pose: Pose2, label?: string): El2 => ({ k: 'frame', pose, role: 'truth', ...(label ? { label } : {}) });

/** Pick k distinct integers in [lo, hi]. */
export function distinct(r: Rng, k: number, lo: number, hi: number): number[] {
  const all = Array.from({ length: hi - lo + 1 }, (_, i) => lo + i);
  return r.shuffle(all).slice(0, k);
}
/** Shuffle options and report where the correct one landed. */
export function shuffled<T>(r: Rng, correct: T, wrong: T[]): { options: T[]; answer: number } {
  const idx = r.shuffle(Array.from({ length: wrong.length + 1 }, (_, i) => i));
  const all = [correct, ...wrong];
  return { options: idx.map((i) => all[i]!), answer: idx.indexOf(0) };
}
/** For order-steps probes: shuffle tile indices so the start is never already correct. */
export function scramble(r: Rng, count: number): number[] {
  const ids = Array.from({ length: count }, (_, i) => i);
  for (let tries = 0; tries < 20; tries++) { r.shuffle(ids); if (ids.some((x, i) => x !== i)) break; }
  return ids;
}
