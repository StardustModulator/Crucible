// A probe is one kind of prediction task for one concept. It is pure: a generator of fresh
// instances, the truth, a declarative scene, a prediction widget, a judge and four visual hints.
import type { Rng, V2, V3, Mat } from '@crucible/math';
import { dist, angleDiff, maxAbsDiff, rotationAngle, mul, transpose, rotOf, transOf } from '@crucible/math';
import type { Scene, El, Pose2 } from './scene.ts';

/** The whole prompt vocabulary (DESIGN §4.3). Each pattern fixes its default prompt and widget kind. */
export const PATTERNS = {
  'place-point': 'Where does the point land?',
  'place-vector': 'Draw the result.',
  'place-frame': 'Where does the frame end up?',
  'set-value': 'How big is it?',
  'set-angle': 'What angle is it?',
  'sketch-curve': 'Sketch what happens next.',
  'pick-picture': 'Which one is right?',
  'order-steps': 'Put the steps in order.',
  'mark-interval': 'Where is it true?',
  'count': 'How many?',
} as const;
export type Pattern = keyof typeof PATTERNS;

/** Prediction widgets. Each produces a typed prediction value. */
export type Widget =
  /** `through`: also draw the whole line from this anchor through the dragged point (aim a line or axis; judge the direction with a custom `judge`). */
  | { k: 'point'; start?: V2; snap?: number; through?: V2 }
  | { k: 'vector'; from: V2; start?: V2; snap?: number }
  | { k: 'frame'; start: Pose2; snap?: { pos: number; ang: number } }
  | { k: 'value'; min: number; max: number; step: number; start?: number; display?: 'slider' | 'numberline' }
  | { k: 'angle'; center: V2; start?: number; radius?: number; snap?: number }
  | { k: 'count'; max: number; start?: number }
  | { k: 'choice'; options: readonly Scene[]; tall?: boolean }     // tall: taller cards for tall pictures (arm poses, polygons with cones)
  | { k: 'pick'; options: readonly Scene[]; tall?: boolean }           // pick every option that fits; truth = sorted indices
  | { k: 'order'; tiles: readonly string[] }            // each tile ≤ 3 words or symbols
  | { k: 'sketch'; from: number; to: number; samples: number; yMin: number; yMax: number }
  | { k: 'interval'; min: number; max: number; step: number }
  | { k: 'point3'; start: V3; snap?: number }
  | { k: 'frame3'; start: Mat };                        // rotate + translate a 3D frame

export type Prediction = V2 | Pose2 | number | number[] | V3 | Mat | [number, number];

export interface Judged { ok: boolean; err: number }

export interface ProbeDef<I = any, P extends Prediction = any> {
  id: string;                       // "<concept-id>/<kebab>"
  concept: string;
  pattern: Pattern;
  prompt?: string;                  // ≤ 8 words; defaults to the pattern's prompt
  /** Optional per-instance prompt (≤ 8 words), e.g. "fewest" vs "most"; `prompt` stays the listing text. */
  promptFor?(i: I): string;
  difficulty: 1 | 2 | 3 | 4 | 5;
  generate(r: Rng): I;
  /** The stage at cause-progress t ∈ [0, 1]; t = 1 is the settled state shown while predicting. */
  scene(i: I, t: number): Scene;
  /** Seconds the cause animation lasts (0 = static). */
  cause?: number;
  widget(i: I): Widget;
  truth(i: I): P;
  /** Tolerance for the default judge (units of the widget: distance, radians, value …). */
  tolerance?: number;
  judge?(p: P, i: I): Judged;
  /** Optional elements that follow the learner's current prediction while they predict (e.g. the arm turns as the
   *  angle is dragged, the 3D picture updates with a slider). Never reveal the truth here (no role 'truth'). */
  live?(i: I, p: P): El[];
  /** Truth overlay shown on reveal (use role 'truth'). */
  reveal(i: I): El[];
  /** Four cumulative visual hint levels: H1 focus · H2 direction · H3 bracket · H4 sub-step. */
  hints(i: I): [El[], El[], El[], El[]];
  /** Specific wrong-answer patterns → targeted hint (and an optional detour concept). */
  misconceptions?: { test(p: P, i: I): boolean; hint(i: I, p?: P): El[]; detour?: string }[];  // hint may see the learner's answer
}

export const defineProbe = <I, P extends Prediction>(p: ProbeDef<I, P>): ProbeDef<I, P> => p;

const isPose = (x: unknown): x is Pose2 => typeof x === 'object' && x !== null && 't' in x && 'x' in x;

/** Default judging by widget kind. */
export function judge<I>(probe: ProbeDef<I, any>, i: I, p: Prediction): Judged {
  if (probe.judge) return probe.judge(p, i);
  const w = probe.widget(i), t = probe.truth(i) as Prediction, tol = probe.tolerance;
  switch (w.k) {
    case 'point': case 'vector': case 'point3': {
      const e = dist(p as number[], t as number[]); return { ok: e <= (tol ?? 0.15), err: e };
    }
    case 'angle': { const e = angleDiff(p as number, t as number); return { ok: e <= (tol ?? (8 * Math.PI) / 180), err: e }; }
    case 'value': { const e = Math.abs((p as number) - (t as number)); return { ok: e <= (tol ?? w.step / 2 + 1e-9), err: e }; }
    case 'count': case 'choice': { const e = p === t ? 0 : 1; return { ok: e === 0, err: e }; }
    case 'pick': {
      const a = new Set(p as number[]), b = new Set(t as number[]);
      const e = [...a].filter((x) => !b.has(x)).length + [...b].filter((x) => !a.has(x)).length; return { ok: e === 0, err: e };
    }
    case 'order': { const e = (p as number[]).filter((x, k) => x !== (t as number[])[k]).length; return { ok: e === 0, err: e }; }
    case 'interval': {
      const [a, b] = p as [number, number], [c, d] = t as [number, number];
      const e = Math.max(Math.abs(a - c), Math.abs(b - d)); return { ok: e <= (tol ?? w.step / 2 + 1e-9), err: e };
    }
    case 'frame': {
      if (!isPose(p) || !isPose(t)) return { ok: false, err: Infinity };
      const ep = Math.hypot(p.x - t.x, p.y - t.y), ea = angleDiff(p.t, t.t);
      const tp = tol ?? 0.2, ta = (10 * Math.PI) / 180;
      return { ok: ep <= tp && ea <= ta, err: ep / tp + ea / ta };
    }
    case 'frame3': {
      const P = p as Mat, T = t as Mat;
      const ea = rotationAngle(mul(transpose(rotOf(P)), rotOf(T))), ep = dist(transOf(P), transOf(T));
      const tp = tol ?? 0.2, ta = (12 * Math.PI) / 180;
      return { ok: ep <= tp && ea <= ta, err: ep / tp + ea / ta };
    }
    case 'sketch': return judgeSketch(w, p as number[], t as number[], tol === undefined ? {} : { tol });
  }
}

type SketchWidget = Extract<Widget, { k: 'sketch' }>;
/**
 * Where a sampled curve peaks (x): the middle of the run of samples around its highest one that lie
 * within `band` of the top, so a flat-topped stroke peaks at its centre, not at its first sample.
 */
export function peakX(w: SketchWidget, ys: readonly number[], band = 0.02 * (w.yMax - w.yMin)): number {
  if (!ys.length) return w.from;
  let k = 0;
  ys.forEach((y, j) => { if (y > ys[k]!) k = j; });
  let lo = k, hi = k;
  while (lo > 0 && ys[lo - 1]! >= ys[k]! - band) lo--;
  while (hi < ys.length - 1 && ys[hi + 1]! >= ys[k]! - band) hi++;
  return w.from + ((w.to - w.from) * ((lo + hi) / 2)) / Math.max(1, ys.length - 1);
}

/**
 * The sketch judge: the RMS distance to the truth samples, within `tol` (default 0.12 of the y span).
 * With `peak` (x units), the sketch's highest point must also lie within `peak` of the truth's, so a hump
 * of the right height in the wrong place (a symmetric guess at a lopsided curve) is not accepted.
 * `err` is the RMS; a misplaced peak fails whatever the RMS.
 */
export function judgeSketch(w: SketchWidget, p: readonly number[], t: readonly number[], opts: { tol?: number; peak?: number } = {}): Judged {
  const rms = Math.sqrt(p.reduce((s, x, k) => s + (x - t[k]!) ** 2, 0) / p.length);
  const near = rms <= (opts.tol ?? 0.12 * (w.yMax - w.yMin));
  const placed = opts.peak === undefined || Math.abs(peakX(w, p) - peakX(w, t)) <= opts.peak + 1e-9;
  return { ok: near && placed, err: rms };
}

export const promptOf = (p: ProbeDef, i?: unknown) => (i !== undefined && p.promptFor ? p.promptFor(i) : p.prompt ?? PATTERNS[p.pattern]);
export { maxAbsDiff };

/** The value a widget shows before the learner touches it (null where there is none: choice, sketch, 3D point without a start). */
export function startValue(w: Widget, sc: Scene): Prediction | null {
  switch (w.k) {
    case 'point': { if (w.start) return w.start; if (sc.dim !== 2) return null; const [a, b, c, d] = sc.view; return [(a + c) / 2, (b + d) / 2]; }
    case 'vector': return w.start ?? [w.from[0] + 1, w.from[1] + 0.5];
    case 'frame': return w.start;
    case 'value': return w.start ?? (w.display === 'numberline' ? (w.min + w.max) / 2 : w.min);
    case 'angle': return w.start ?? 0.6;
    case 'count': return w.start ?? 0;
    case 'choice': return null;
    case 'pick': return [];
    case 'order': return w.tiles.map((_, k) => k);
    case 'interval': return [w.min + (w.max - w.min) * 0.3, w.min + (w.max - w.min) * 0.6];
    case 'sketch': return null;
    case 'point3': return w.start;
    case 'frame3': return w.start;
  }
}

