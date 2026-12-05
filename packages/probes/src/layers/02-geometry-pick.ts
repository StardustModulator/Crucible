// Multi-select ("pick every one that fits") probes for geometry.
import { defineProbe, scene2, note, ring, type El2, type V2, type Rng } from '../kit.ts';

type Shape = { pts: V2[]; convex: boolean };
const reg = (n: number, r = 1, rot = 0): V2[] => Array.from({ length: n }, (_, k) => [r * Math.cos(rot + (2 * Math.PI * k) / n), r * Math.sin(rot + (2 * Math.PI * k) / n)] as V2);
const star = (n: number): V2[] => Array.from({ length: 2 * n }, (_, k) => { const r = k % 2 ? 0.45 : 1, a = Math.PI / 2 + (Math.PI * k) / n; return [r * Math.cos(a), r * Math.sin(a)] as V2; });
const POOL: Shape[] = [
  { pts: reg(3, 1, Math.PI / 2), convex: true },
  { pts: reg(4, 1, Math.PI / 4), convex: true },
  { pts: reg(5, 1, Math.PI / 2), convex: true },
  { pts: reg(6, 1), convex: true },
  { pts: [[-1, -0.6], [1, -0.6], [1, 0.6], [-1, 0.6]], convex: true },
  { pts: [[0, -1], [0.7, 0], [0, 1], [-0.7, 0]], convex: true },
  { pts: star(5), convex: false },
  { pts: [[-1, -1], [1, -1], [1, -0.2], [-0.2, -0.2], [-0.2, 1], [-1, 1]], convex: false },            // L
  { pts: [[-1, -0.8], [0, -0.1], [1, -0.8], [0, 1]], convex: false },                                  // arrowhead
  { pts: [[-1, -1], [1, -1], [1, 1], [0.25, 1], [0, 0.2], [-0.25, 1], [-1, 1]], convex: false },       // notched square
  { pts: [[-1, 0.2], [-0.3, 0.2], [-0.3, 1], [0.3, 1], [0.3, 0.2], [1, 0.2], [1, -0.2], [0.3, -0.2], [0.3, -1], [-0.3, -1], [-0.3, -0.2], [-1, -0.2]], convex: false }, // plus
];

const card = (s: Shape): ReturnType<typeof scene2> => scene2([-1.4, -1.4, 1.4, 1.4], { k: 'polyline', pts: s.pts, closed: true, fill: true, role: 'given', width: 2.5 });

function pickShapes(r: Rng): number[] {
  const conv = POOL.map((s, k) => (s.convex ? k : -1)).filter((k) => k >= 0), non = POOL.map((s, k) => (s.convex ? -1 : k)).filter((k) => k >= 0);
  const nc = r.int(2, 4); // 2–4 convex of 6 cards
  const a = r.shuffle([...conv]).slice(0, nc), b = r.shuffle([...non]).slice(0, 6 - nc);
  return r.shuffle([...a, ...b]);
}

// The main stage: one convex and one dented example with the "segment test".
const L: V2[] = [[-4.6, -1.2], [-2.2, -1.2], [-2.2, 1.2], [-4.6, 1.2]];
const DENT: V2[] = [[1.6, -1.2], [4.4, -1.2], [4.4, 1.2], [3.3, 1.2], [3, -0.2], [2.7, 1.2], [1.6, 1.2]];
const base = (): El2[] => [
  { k: 'polyline', pts: L, closed: true, fill: true, role: 'given', width: 2.5 },
  { k: 'polyline', pts: DENT, closed: true, fill: true, role: 'given', width: 2.5 },
  { k: 'text', at: [0, 2.3], text: 'Every segment inside?', size: 22, role: 'given' },
];

export const probes = [
  defineProbe<{ ids: number[] }, number[]>({
    id: 'geometry.convex-set/pick-all', concept: 'geometry.convex-set', pattern: 'pick-picture',
    prompt: 'Pick every convex shape', difficulty: 2,
    generate: (r) => ({ ids: pickShapes(r) }),
    scene: () => scene2([-6, -3, 6, 3], ...base()),
    widget: ({ ids }) => ({ k: 'pick', options: ids.map((k) => card(POOL[k]!)) }),
    truth: ({ ids }) => ids.map((k, i) => (POOL[k]!.convex ? i : -1)).filter((i) => i >= 0),
    reveal: ({ ids }) => [
      ...base(),
      { k: 'text', at: [0, -2.4], text: ids.map((k, i) => (POOL[k]!.convex ? String.fromCharCode(65 + i) : '')).filter(Boolean).join(' · '), size: 26, role: 'truth' },
    ],
    hints: ({ ids }) => {
      const h1: El2[] = [{ k: 'segment', a: [-4.2, -0.8], b: [-2.6, 0.9], role: 'hint', width: 3 }, note([-3.4, -2], 'stays inside')];
      const h2: El2[] = [...h1, { k: 'segment', a: [2.2, 0.9], b: [3.9, 0.9], role: 'hint', width: 3 }, ring([3, 1.0], 0.45), note([3, -2], 'leaves: a dent')];
      const h3: El2[] = [...h2, note([0, -2.6], `${ids.filter((k) => POOL[k]!.convex).length} are convex`, 20)];
      const first = ids.findIndex((k) => !POOL[k]!.convex);
      const h4: El2[] = [...h3, note([0, -1.9], `${String.fromCharCode(65 + first)} has a dent`, 18)];
      return [h1, h2, h3, h4];
    },
    misconceptions: [
      { test: (p) => p.length === 6, hint: () => [note([0, -2.6], 'not all of them', 20)] },
    ],
  }),
];
