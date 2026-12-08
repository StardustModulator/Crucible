import { readFileSync } from 'node:fs';
// The quality gate every probe must pass. Run: npx vitest run packages/probes
// (filter one layer: PROBES=arith npx vitest run packages/probes)
import { describe, it, expect } from 'vitest';
import { load } from '../../content/src/graph.ts';
import { judge, promptOf, PATTERNS, type ProbeDef, type Widget, type Prediction, type Scene, type El } from '@crucible/engine';
import { rng } from '@crucible/math';
import { ALL } from '../src/index.ts';

const g = load();
const only = process.env.PROBES;
const fileList = process.env.PROBES_FILE ? new Set<string>(JSON.parse(readFileSync(process.env.PROBES_FILE, 'utf8'))) : null;
const probes = ALL.filter((p) => (!only || p.concept.startsWith(only) || p.id.startsWith(only)) && (!fileList || fileList.has(p.concept)));
const SEEDS = Array.from({ length: 30 }, (_, k) => 1 + k * 7919);

const words = (s: string) => s.trim().split(/\s+/).filter(Boolean).length;
/** Words in a label: only tokens with 2+ letters count — math (7 + 2 = 9, θ, x²) is free. */
// sub/superscript groups (R_ab, Ad_(g), e^(ξθ)) are notation, not words
const MARK = /_(\{[^}]*\}|\([^)]*\)|[\p{L}\p{N}\p{M}′]+)|\^(\{[^}]*\}|\([^)]*\)|[^\s_^{}()]\p{M}*)/gu;
const wordsIn = (s: string) => s.replace(MARK, '').trim().split(/\s+/).filter((t) => /\p{L}{2,}/u.test(t) && !/^(sin|cos|tan|exp|log|ln|det|tr|max|min|rank|span|ker|im|Ad|ad)\b/.test(t)).length;

/** Every text/label in a tree of elements. */
function texts(x: unknown, out: string[] = []): string[] {
  if (Array.isArray(x)) x.forEach((y) => texts(y, out));
  else if (x && typeof x === 'object') for (const [k, v] of Object.entries(x)) {
    if ((k === 'text' || k === 'label') && typeof v === 'string') out.push(v);
    else if (typeof v === 'object') texts(v, out);
  }
  return out;
}
/** Every number in a scene must be finite; function-valued elements are sampled. */
function finite(x: unknown, path = ''): string | null {
  if (typeof x === 'number') return Number.isFinite(x) ? null : path;
  if (typeof x === 'function') return null;
  if (Array.isArray(x)) { for (let i = 0; i < x.length; i++) { const r = finite(x[i], `${path}[${i}]`); if (r) return r; } return null; }
  if (x && typeof x === 'object') {
    const e = x as Record<string, unknown>;
    if (typeof e.f === 'function' && typeof e.from === 'number' && typeof e.to === 'number') {
      for (let s = 0; s <= 8; s++) {
        const t = (e.from as number) + (((e.to as number) - (e.from as number)) * s) / 8;
        const y = (e.f as (t: number) => unknown)(t);
        const r = finite(y, `${path}.f(${t})`); if (r) return r;
      }
    }
    for (const [k, v] of Object.entries(e)) { const r = finite(v, `${path}.${k}`); if (r) return r; }
  }
  return null;
}

/** The value a widget holds before the learner touches it (mirrors the app's widgets). */
function startValue(w: Widget, sc: Scene): Prediction | null {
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

/** A clearly wrong prediction for the widget. */
function wrongValue(w: Widget, t: Prediction): Prediction {
  switch (w.k) {
    case 'point': case 'vector': { const [x, y] = t as [number, number]; return [x + 1.5, y - 1.5]; }
    case 'point3': { const [x, y, z] = t as number[]; return [x! + 1.2, y! - 1.2, z! + 1.2]; }
    case 'frame': { const p = t as { t: number; x: number; y: number }; return { t: p.t + Math.PI / 2, x: p.x + 1.5, y: p.y }; }
    case 'frame3': { const T = t as number[][]; return T.map((r, i) => r.map((v, j) => (j === 3 && i < 3 ? v + 1.2 : v))); }
    case 'angle': return (t as number) + Math.PI / 3;
    case 'value': { const x = t as number, d = Math.max((w.max - w.min) * 0.25, w.step * 3); return x + d <= w.max ? x + d : x - d; }
    case 'count': return (t as number) + 1 <= w.max ? (t as number) + 1 : (t as number) - 1;
    case 'choice': return ((t as number) + 1) % w.options.length;
    case 'pick': { const s = new Set(t as number[]); s.has(0) ? s.delete(0) : s.add(0); return [...s].sort((a, b) => a - b); }
    case 'order': { const o = [...(t as number[])]; [o[0], o[1]] = [o[1]!, o[0]!]; return o; }
    case 'interval': { const [a, b] = t as [number, number], d = Math.max((w.max - w.min) * 0.25, w.step * 3); return b + d <= w.max ? [a + d, b + d] : [a - d, b - d]; }
    case 'sketch': return (t as number[]).map((y) => y + (w.yMax - w.yMin) * 0.4 * (y > (w.yMin + w.yMax) / 2 ? -1 : 1));
  }
}

function reachable(w: Widget, t: Prediction, sc: Scene): string | null {
  switch (w.k) {
    case 'value': {
      const x = t as number;
      if (typeof x !== 'number') return 'truth not a number';
      if (x < w.min - 1e-9 || x > w.max + 1e-9) return `truth ${x} outside [${w.min}, ${w.max}]`;
      return null;
    }
    case 'count': return Number.isInteger(t) && (t as number) >= 0 && (t as number) <= w.max ? null : `count truth ${t} not in 0..${w.max}`;
    case 'choice': return Number.isInteger(t) && (t as number) >= 0 && (t as number) < w.options.length ? null : 'choice truth out of range';
    case 'pick': { const o = t as number[]; return o.length > 0 && o.every((x) => Number.isInteger(x) && x >= 0 && x < w.options.length) && new Set(o).size === o.length ? null : 'pick truth must be distinct option indices, at least one'; }
    case 'order': { const o = t as number[]; return o.length === w.tiles.length && [...o].sort((a, b) => a - b).every((x, k) => x === k) ? null : 'order truth not a permutation'; }
    case 'interval': { const [a, b] = t as [number, number]; return a <= b && a >= w.min - 1e-9 && b <= w.max + 1e-9 ? null : 'interval truth out of range'; }
    case 'sketch': return (t as number[]).length === w.samples ? null : 'sketch truth has wrong sample count';
    case 'point': case 'vector': {
      if (sc.dim !== 2) return 'point widget on a 3D scene';
      const [x, y] = t as [number, number], [a, b, c, d] = sc.view;
      return x >= a && x <= c && y >= b && y <= d ? null : `truth (${x}, ${y}) outside view`;
    }
    case 'frame': { if (sc.dim !== 2) return 'frame widget on a 3D scene'; const p = t as { x: number; y: number }; const [a, b, c, d] = sc.view; return p.x >= a && p.x <= c && p.y >= b && p.y <= d ? null : 'frame truth outside view'; }
    case 'point3': case 'frame3': return sc.dim === 3 ? null : '3D widget on a 2D scene';
    case 'angle': return null;
  }
}

describe(`probes (${probes.length})`, () => {
  it('have unique ids prefixed by an existing concept', () => {
    const ids = new Set<string>();
    for (const p of probes) {
      expect(ids.has(p.id), `duplicate ${p.id}`).toBe(false); ids.add(p.id);
      expect(g.byId.has(p.concept), `${p.id}: unknown concept ${p.concept}`).toBe(true);
      expect(p.id.startsWith(`${p.concept}/`), `${p.id}: id must start with "${p.concept}/"`).toBe(true);
      expect(p.pattern in PATTERNS, `${p.id}: unknown pattern`).toBe(true);
      expect(words(promptOf(p)), `${p.id}: prompt "${promptOf(p)}" > 8 words`).toBeLessThanOrEqual(8);
    }
  });

  for (const p of probes) {
    it(p.id, () => check(p));
  }
});

function check(p: ProbeDef) {
  let startCorrect = 0;
  for (const seed of SEEDS) {
    const tag = `${p.id} seed ${seed}`;
    const i = p.generate(rng(seed));
    expect(JSON.stringify(p.generate(rng(seed))), `${tag}: generate not deterministic`).toBe(JSON.stringify(i));
    if (p.promptFor) expect(words(promptOf(p, i)), `${tag}: prompt "${promptOf(p, i)}" > 8 words`).toBeLessThanOrEqual(8);
    const sc = p.scene(i, 1), sc0 = p.scene(i, 0);
    expect(finite(sc), `${tag}: non-finite number in scene at`).toBe(null);
    expect(finite(sc0), `${tag}: non-finite number in scene(t=0) at`).toBe(null);
    const w = p.widget(i), t = p.truth(i);
    expect(finite(t), `${tag}: non-finite truth`).toBe(null);
    expect(reachable(w, t, sc), `${tag}: unreachable truth`).toBe(null);
    const ok = judge(p, i, t);
    expect(ok.ok, `${tag}: truth judged wrong (err ${ok.err})`).toBe(true);
    const bad = judge(p, i, wrongValue(w, t));
    expect(bad.ok, `${tag}: a clearly wrong answer judged right`).toBe(false);
    const s = startValue(w, sc);
    if (s !== null && judge(p, i, s).ok) startCorrect++;

    const hints = p.hints(i);
    expect(hints.length, `${tag}: need 4 hint levels`).toBe(4);
    hints.forEach((h, k) => {
      expect(h.length, `${tag}: hint level ${k + 1} empty`).toBeGreaterThan(0);
      expect(h.some((e: El) => e.role === 'hint'), `${tag}: hint level ${k + 1} has no role 'hint' element`).toBe(true);
      expect(finite(h), `${tag}: non-finite in hint ${k + 1}`).toBe(null);
    });
    const rev = p.reveal(i);
    expect(rev.some((e: El) => e.role === 'truth'), `${tag}: reveal needs a role 'truth' element`).toBe(true);
    expect(finite(rev), `${tag}: non-finite in reveal`).toBe(null);
    const liveEls = p.live ? [p.live(i, t as never), p.live(i, wrongValue(w, t) as never)] : [];
    for (const le of liveEls) {
      expect(finite(le), `${tag}: non-finite in live`).toBe(null);
      expect(le.some((e: El) => e.role === 'truth'), `${tag}: live elements must not use role 'truth'`).toBe(false);
    }
    const misHints = (p.misconceptions ?? []).map((m) => m.hint(i, wrongValue(w, t)));
    for (const mh of misHints) expect(mh.length, `${tag}: empty misconception hint`).toBeGreaterThan(0);

    // targeted notes for a wrong answer may run to 5 words; everything else on screen stays ≤ 3
    for (const s2 of texts(misHints)) expect(wordsIn(s2), `${tag}: note "${s2}" > 5 words`).toBeLessThanOrEqual(5);
    const all = [...texts(sc), ...texts(hints), ...texts(rev), ...texts(liveEls), ...(w.k === 'order' ? w.tiles : []), ...(w.k === 'choice' || w.k === 'pick' ? texts(w.options) : [])];
    for (const s2 of all) expect(wordsIn(s2), `${tag}: text "${s2}" > 3 words`).toBeLessThanOrEqual(3);
    if (w.k === 'choice' || w.k === 'pick') for (const o of w.options) expect(finite(o), `${tag}: non-finite in choice`).toBe(null);
  }
  // Committing without touching the widget must almost never be right.
  expect(startCorrect, `${p.id}: the untouched widget is already correct in ${startCorrect}/${SEEDS.length} seeds`).toBeLessThanOrEqual(3);
}

