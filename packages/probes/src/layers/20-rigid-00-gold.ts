// Gold-standard 3D probes (frame3 / point3 widgets). Other rigid-layer files copy these patterns.
import { defineProbe, scene3, nudge3, note3, ring3, DEG, n, v3, type El3, type V3, type Role } from '../kit.ts';
import { rotX, rotY, rotZ, homog, mulV, type Mat } from '@crucible/math';

const I4: Mat = homog(rotZ(0), [0, 0, 0]);
const axisRot = (ax: 'x' | 'y' | 'z', a: number) => (ax === 'x' ? rotX(a) : ax === 'y' ? rotY(a) : rotZ(a));
const AX: Record<'x' | 'y' | 'z', V3> = { x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };
const add3 = (a: readonly number[], b: readonly number[]): V3 => [a[0]! + b[0]!, a[1]! + b[1]!, a[2]! + b[2]!];
const sc3 = (a: readonly number[], s: number): V3 => [a[0]! * s, a[1]! * s, a[2]! * s];
const dist3 = (a: readonly number[], b: readonly number[]) => Math.hypot(a[0]! - b[0]!, a[1]! - b[1]!, a[2]! - b[2]!);
/** Column j of a 3×3 (or the rotation part of a 4×4): the j-th axis of the turned frame. */
const col = (R: Mat, j: number): V3 => [R[0]![j]!, R[1]![j]!, R[2]![j]!];
const tidy = (x: number) => (Math.abs(x) < 1e-9 ? 0 : x);
const vecText = (v: readonly number[]) => `(${v.map((x) => n(tidy(x))).join(', ')})`;
/** A frame with its axis letters at the tips (axis colours when given/fixed, the role colour otherwise). */
const lettered = (R: Mat, o: V3, len: number, role: Role, label?: string, prime = ''): El3[] => [
  { k: 'frame3', g: homog(R, o), len, role, ...(label ? { label } : {}) },
  ...[0, 1, 2].map((j): El3 => ({ k: 'text3', at: add3(o, sc3(col(R, j), len + 0.18)), text: `${'xyz'[j]}${prime}`, role: role === 'given' || role === 'fixed' ? (['x', 'y', 'z'] as const)[j]! : role })),
];

/** Turn a frame about one axis by a quarter/half turn; predict the new frame. */
const rotFrame = defineProbe<{ ax: 'x' | 'y' | 'z'; deg: number }, Mat>({
  id: 'rigid.rotation-matrix/turn-frame', concept: 'rigid.rotation-matrix', pattern: 'place-frame', prompt: 'Where do the axes end up?', difficulty: 2,
  generate: (r) => ({ ax: r.pick(['x', 'y', 'z'] as const), deg: r.pick([90, -90, 180]) }),
  scene: ({ ax, deg }) => scene3([
    { k: 'floor', size: 4, step: 0.5 },
    ...lettered(rotZ(0), [0, 0, 0], 1.2, 'fixed', 'A'),
    { k: 'axis3', point: [0, 0, 0], dir: AX[ax], length: 3.2, role: 'accent' },
    { k: 'text3', at: [AX[ax][0] * 1.7, AX[ax][1] * 1.7, AX[ax][2] * 1.7 + 0.15], text: `${deg > 0 ? '+' : ''}${deg}° about ${ax}`, role: 'accent' },
  ], { distance: 5.5, target: [0, 0, 0.3] }),
  // the frame before the turn: B starts lined up with A (the turn is what the learner predicts)
  widget: () => ({ k: 'frame3', start: I4 }),
  truth: ({ ax, deg }) => homog(axisRot(ax, deg * DEG), [0, 0, 0]),
  reveal: ({ ax, deg }) => {
    const R = axisRot(ax, deg * DEG);
    // each turned axis is a column of R: name column 1 at the turned x tip
    return [...lettered(R, [0, 0, 0], 1.2, 'truth', 'B', '′'), { k: 'text3', at: add3(sc3(col(R, 0), 1.75), [0, 0, -0.22]), text: `col 1 = ${vecText(col(R, 0))}`, role: 'truth' }];
  },
  hints: ({ ax, deg }) => {
    const others = (['x', 'y', 'z'] as const).filter((a) => a !== ax);
    const moved = v3(mulV(axisRot(ax, deg * DEG), AX[others[0]!]));
    return [
      [ring3([AX[ax][0] * 1.2, AX[ax][1] * 1.2, AX[ax][2] * 1.2]), note3([AX[ax][0] * 1.2, AX[ax][1] * 1.2, AX[ax][2] * 1.2 + 0.3], `${ax} stays`)],
      [nudge3(AX[others[0]!], moved, deg > 0 ? 'counter-clockwise' : 'clockwise')],
      [{ k: 'path3', role: 'hint', pts: Array.from({ length: 13 }, (_, k) => v3(mulV(axisRot(ax, (deg * DEG * k) / 12), AX[others[0]!]))) }],
      [{ k: 'arrow3', from: [0, 0, 0], to: moved, role: 'hint', label: `${others[0]} →` }, { k: 'arrow3', from: [0, 0, 0], to: v3(mulV(axisRot(ax, deg * DEG), AX[others[1]!])), role: 'hint', label: `${others[1]} →` }],
    ];
  },
});

/** Body points to pick from (body coords): on an axis, at a box corner, on an edge. */
const BODY_Q: readonly V3[] = [[1, 0, 0], [0, 1, 0], [0.6, 0.35, 0.2], [-0.6, 0.35, 0]];
const BOX_HALF: V3 = [0.6, 0.35, 0.2];
type BodyPt = { turn: 'yaw' | 'pitch'; deg: number; p: V3; q: V3 };
const bodyR = ({ turn, deg }: BodyPt): Mat => (turn === 'yaw' ? rotZ(deg * DEG) : rotY(deg * DEG));
const bodyTruth = (i: BodyPt): V3 => add3(i.p, mulV(bodyR(i), i.q));
/** The walk from B's origin along B's own axes, one leg per non-zero body coordinate. */
const legs = (i: BodyPt): [V3, V3, number][] => {
  const R = bodyR(i), out: [V3, V3, number][] = [];
  let at = i.p;
  for (let j = 0; j < 3; j++) if (Math.abs(i.q[j]!) > 1e-9) { const nx = add3(at, sc3(col(R, j), i.q[j]!)); out.push([at, nx, j]); at = nx; }
  return out;
};
/** Where the untouched ? waits: beside B, on the side (along S's x or y) farthest from the answer. */
const bodyStart = (i: BodyPt): V3 => {
  const t = bodyTruth(i), sides: V3[] = [[1.4, 0, 0.3], [-1.4, 0, 0.3], [0, 1.4, 0.3], [0, -1.4, 0.3]].map((d) => add3(i.p, d));
  return sides.reduce((a, b) => (dist3(b, t) > dist3(a, t) + 1e-9 ? b : a));
};
/** Camera yaw near the default view, turned so that no B axis and not the answer's step points at the camera. */
const bodyYaw = (i: BodyPt): number => {
  const R = bodyR(i), d = mulV(R, i.q), dn = Math.hypot(...d), dirs = [col(R, 0), col(R, 1), col(R, 2), sc3(d, 1 / dn)], P = 0.45;
  const cost = (y: number) => Math.max(...dirs.map((u) => Math.abs(Math.cos(P) * (Math.cos(y) * u[0]! + Math.sin(y) * u[1]!) + Math.sin(P) * u[2]!))) + 0.05 * Math.abs(y + 0.9);
  return Array.from({ length: 17 }, (_, k) => -0.9 + (k - 8) * 0.1).reduce((u, v) => (cost(v) < cost(u) - 1e-9 ? v : u));
};

/** A body frame sits at a pose; where is the body point q (in body coords) in the fixed frame? */
const bodyPoint = defineProbe<BodyPt, V3>({
  id: 'rigid.body-frame/body-point', concept: 'rigid.body-frame', pattern: 'place-point', prompt: 'Where is the body point in space?', difficulty: 2,
  generate: (r) => {
    const turn = r.pick(['yaw', 'yaw', 'pitch'] as const);
    if (turn === 'yaw') return { turn, deg: r.pick([45, 90, 135, 180, -90, -45]), p: [r.int(-1, 1), r.int(-1, 1), r.pick([0, 0.5, 1])], q: r.pick(BODY_Q) };
    // a pitch leaves body y alone, so (0, 1, 0) would read the same in both frames: skip it
    return { turn, deg: r.pick([90, -90]), p: [r.int(-1, 1), r.int(-1, 1), r.pick([1, 1.5])], q: r.pick(BODY_Q.filter((q) => q[1] !== 1)) };
  },
  scene: (i) => {
    const g = homog(bodyR(i), i.p);
    return scene3([
      { k: 'floor', size: 5, step: 0.5 },
      ...lettered(rotZ(0), [0, 0, 0], 0.8, 'fixed', 'S'),
      ...lettered(bodyR(i), i.p, 0.8, 'given', 'B'),
      { k: 'box3', g, half: BOX_HALF, role: 'given', opacity: 0.18 },
      { k: 'text3', at: add3(i.p, [0, 0, i.turn === 'yaw' ? 1.3 : 1.0]), text: `body ${vecText(i.q)}` },
    ], { distance: 7, target: [i.p[0], i.p[1], i.p[2] * 0.5 + 0.3], yaw: bodyYaw(i) });
  },
  widget: (i) => ({ k: 'point3', start: bodyStart(i) }),
  truth: bodyTruth,
  tolerance: 0.25,
  reveal: (i) => {
    const t = bodyTruth(i);
    return [
      ...legs(i).map(([a, b]): El3 => ({ k: 'arrow3', from: a, to: b, role: 'truth' })),
      { k: 'point3', at: t, role: 'truth', size: 0.1, label: vecText(t.map((x) => Math.round(x * 100) / 100)) },
    ];
  },
  hints: (i) => {
    const R = bodyR(i), L = legs(i), [a0, b0, j0] = L[0]!;
    const axName = (j: number) => `${'xyz'[j]}_B`;
    return [
      [ring3(i.p, 0.3), note3(add3(i.p, [0, 0, -0.45]), 'start at B')],
      [nudge3(a0, add3(a0, sc3(col(R, j0), Math.sign(i.q[j0]!) * 0.6)), `along ${axName(j0)}`)],
      // B's own axes, extended: the walk runs along these, not along S's
      [0, 1, 2].map((j): El3 => ({ k: 'segment3', a: add3(i.p, sc3(col(R, j), -1.2)), b: add3(i.p, sc3(col(R, j), 1.2)), role: 'hint', dash: true })),
      // the walk, all but its last leg (a single leg is walked halfway)
      L.length > 1
        ? [...L.slice(0, -1).map(([a, b]): El3 => ({ k: 'arrow3', from: a, to: b, role: 'hint' })), note3(add3(L[L.length - 1]![0], [0, 0, 0.35]), `then ${axName(L[L.length - 1]![2])}`)]
        : [{ k: 'arrow3', from: a0, to: add3(a0, sc3(col(R, j0), i.q[j0]! / 2)), role: 'hint' }, note3(add3(a0, add3(sc3(col(R, j0), i.q[j0]! / 2), [0, 0, 0.35])), 'halfway there')],
    ];
  },
  misconceptions: [
    { test: (q, i) => dist3(add3(i.p, i.q), bodyTruth(i)) > 0.4 && dist3(q, add3(i.p, i.q)) < 0.25, hint: () => [note3([0, 0, 1.6], 'use B’s axes, not S’s')] },
    { test: (q, i) => dist3(i.p, [0, 0, 0]) > 0.4 && dist3(mulV(bodyR(i), i.q), bodyTruth(i)) > 0.4 && dist3(q, mulV(bodyR(i), i.q)) < 0.25, hint: () => [note3([0, 0, 1.6], 'start from B’s origin')] },
  ],
});

export const probes = [rotFrame, bodyPoint];
export type { El3 };
