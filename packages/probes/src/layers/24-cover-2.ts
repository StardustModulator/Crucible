// Coverage, part 2: book items nothing trained yet.
//   physics.gear-reduction          — N : 1 gears: torque × N, speed ÷ N, backlash; direct drive (motor-torque, backlash, direct-drive)
//   grasp.multifingered-hand        — what powers a prosthetic hand (what-drives-it)
//   rigid.rdot-rinv-skew            — rigidity forces the skew pattern; RᵀṘ is skew too (third-tip, body-side)
//   rigid.angular-velocity-relation — ω^s = (ṘRᵀ)∨, ω^b = (RᵀṘ)∨ from a changing R (from-matrix)
//   rigid.body-velocity             — V^b of a one-joint link is constant in B's axes (vb-over-turn)
//   vectors.triple-product          — a·(b×c) = (a×b)·c: same box, other base; reversed order flips the sign (swap-base, set-swapped)
//   rigid.rotation-eigen            — ω̂ sends ω to 0 and turns the plane ⟂ ω a quarter turn: 0, ±i (hat-twice, hat-eigen-set)
//   rigid.quaternion-compose        — additions too; applying to a point costs more with quaternions (count-ops, cheaper-where)
//   rigid.unit-quaternion           — |QP| = |Q||P|: unit stays unit (product-stays-unit)
//   rigid.cayley                    — the entries of R_a for a = (s, 0, 0) (entry-sketch)
//   jacobian.tool-acceleration      — ẍ = Jθ̈ + J̇θ̇ (tip-accel, line-joint-rates)
//   nonholonomic.bracket-loop-net-motion — g₂ read at q₀ + εg₁ changes by ε(∂g₂/∂q)g₁ (g2-shift)
//   nonholonomic.flows-dont-commute — φ^{g₁} ∘ φ^{g₂}: the rightmost flow acts first (read-composition)
import {
  defineProbe, scene2, scene3, ring, note, nudge, mark, box, ring3, nudge3, note3,
  truthPoint, truthArrow, truthText, n, PI, DEG,
  type El2, type El3, type V2, type V3, type Role, type Scene2,
} from '../kit.ts';
import { homog, rotX, rotZ, mul, transpose, vee, cross, rk4, twoLinkIK, type Mat } from '@crucible/math';

// ───────────── small helpers (local to this layer) ─────────────
type P2 = readonly number[];
const vv = (a: P2): V2 => [a[0]!, a[1]!];
const txt = (at: P2, text: string, role: Role = 'given', size = 17): El2 => ({ k: 'text', at: vv(at), text, role, size });
const seg = (a: P2, b: P2, role: Role = 'given', width = 2, dash = false): El2 =>
  ({ k: 'segment', a: vv(a), b: vv(b), role, width, ...(dash ? { dash } : {}) });
const arr = (from: P2, to: P2, role: Role = 'given', width = 2.5, label?: string): El2 =>
  ({ k: 'arrow', from: vv(from), to: vv(to), role, width, ...(label ? { label } : {}) });
const pt = (at: P2, role: Role = 'given', size = 6, label?: string): El2 => ({ k: 'point', at: vv(at), role, size, ...(label ? { label } : {}) });
const circ = (c: P2, r: number, role: Role = 'fixed', dash = false, fill = false, width = 2): El2 =>
  ({ k: 'circle', c: vv(c), r, role, width, ...(dash ? { dash } : {}), ...(fill ? { fill } : {}) });
const arcEl = (c: P2, r: number, a0: number, a1: number, role: Role = 'given', width = 2): El2 =>
  ({ k: 'arc', c: vv(c), r, a0: Math.min(a0, a1), a1: Math.max(a0, a1), role, width });
const poly = (pts: readonly P2[], role: Role = 'given', width = 2, closed = false, fill = false, dash = false): El2 =>
  ({ k: 'polyline', pts: pts.map(vv), role, width, closed, fill, ...(dash ? { dash } : {}) });
const rect = (x0: number, y0: number, x1: number, y1: number, role: Role = 'given', fill = false, width = 2): El2 =>
  poly([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], role, width, true, fill);
const curveEl = (f: (x: number) => number, from: number, to: number, role: Role = 'given', width = 2.5, dash = false): El2 =>
  ({ k: 'curve', f, from, to, role, width, ...(dash ? { dash } : {}) });
const P = (t: number, r = 1, c: P2 = [0, 0]): V2 => [c[0]! + r * Math.cos(t), c[1]! + r * Math.sin(t)];
const add = (a: P2, b: P2): V2 => [a[0]! + b[0]!, a[1]! + b[1]!];
const sub = (a: P2, b: P2): V2 => [a[0]! - b[0]!, a[1]! - b[1]!];
const scale = (a: P2, k: number): V2 => [a[0]! * k, a[1]! * k];
const norm2 = (a: P2) => Math.hypot(a[0]!, a[1]!);
const near2 = (a: P2, b: P2, tol = 0.25) => norm2(sub(a, b)) <= tol;
const cl = (x: number) => Number(x.toFixed(9)) + 0;
const clV = (a: P2): V2 => [cl(a[0]!), cl(a[1]!)];
const xsOf = (a: number, b: number, k: number) => Array.from({ length: k }, (_, j) => a + ((b - a) * j) / (k - 1));
const rms = (p: readonly number[], q: readonly number[]) => Math.sqrt(p.reduce((s, x, k) => s + (x - q[k]!) ** 2, 0) / p.length);
const inView = (p: P2, v: readonly number[], m = 0.2) => p[0]! >= v[0]! + m && p[0]! <= v[2]! - m && p[1]! >= v[1]! + m && p[1]! <= v[3]! - m;
/** A curved spin arrow round c, counter-clockwise when w > 0. */
const spin2 = (c: P2, w: number, r: number, role: Role, a0 = 0.3 * PI): El2[] => {
  const s = Math.sign(w) || 1, a1 = a0 + s * 1.3 * PI;
  return [arcEl(c, r, a0, a1, role, 2), arr(P(a1 - s * 0.3, r, c), P(a1, r, c), role, 2.5)];
};
/** A gear: rim, teeth and three spokes. */
function gear(c: P2, R: number, role: Role, phase = 0, count = Math.round(R * 9)): El2[] {
  const N = Math.max(6, count), tl = Math.min(0.16, 0.25 * R);
  const teeth = Array.from({ length: N }, (_, k) => {
    const a = phase + (2 * PI * k) / N;
    return seg(P(a, R - 0.04, c), P(a, R + tl, c), role, 3);
  });
  return [circ(c, R - 0.04, role, false, false, 2), ...teeth, ...[0, 1, 2].map((k) => seg(c, P(phase + (2 * PI * k) / 3, 0.7 * R, c), role, 2)), pt(c, role, 4)];
}

// ═════════════════════════ physics.gear-reduction ═════════════════════════
// 1. A geared joint holds a link level against a weight W at lever ℓ: the motor needs W·ℓ / N.
interface MtI { W: number; l: number; N: number }
const mtT = ({ W, l, N }: MtI) => cl((W * l) / N);
const MT_J: V2 = [0, 0], MT_RG = 1.0, MT_RP = 0.35, MT_M: V2 = [-(MT_RG + MT_RP + 0.08), 0];
const mtTip = (l: number): V2 => [0.6 + 1.5 * l, 0];
const motorTorque = defineProbe<MtI, number>({
  id: 'physics.gear-reduction/motor-torque', concept: 'physics.gear-reduction', pattern: 'set-value', prompt: 'Set the motor torque that holds the link.', difficulty: 2,
  generate: (r) => {
    for (;;) {
      const i = { W: r.pick([10, 20, 30, 40]), l: r.pick([0.5, 1, 1.5, 2]), N: r.pick([5, 10, 20, 50]) }, t = mtT(i);
      if (Math.abs(t * 4 - Math.round(t * 4)) < 1e-9 && t >= 0.5 && t <= 10 && i.W * i.l > 10) return i;
    }
  },
  scene: ({ W, l, N }) => {
    const tip = mtTip(l);
    return scene2([-3.2, -3.4, 4.6, 2.4],
      ...gear(MT_J, MT_RG, 'given', 0, 28), ...gear(MT_M, MT_RP, 'accent', 0.2, 10),
      seg(MT_J, tip, 'given', 7), rect(tip[0] - 0.3, -1.6, tip[0] + 0.3, -1.0, 'given', true), seg(tip, [tip[0], -1.0], 'given', 1.5),
      arr([tip[0], -1.7], [tip[0], -2.6], 'accent', 3, `W = ${W} N`),
      seg([0, 0.15], [0, 1.6], 'fixed', 1, true), seg([tip[0], 0.15], [tip[0], 1.6], 'fixed', 1, true), seg([0, 1.45], [tip[0], 1.45], 'fixed', 1.5), txt([tip[0] / 2, 1.8], `ℓ = ${n(l)} m`, 'fixed', 15),
      txt([MT_M[0], 0.75], 'motor', 'accent', 14), txt([0, -1.45], 'joint', 'given', 14),
      txt([-2.2, 1.9], `${N} : 1`, 'given', 22), txt([2.6, 1.9], 'motor torque?', 'accent', 15));
  },
  widget: () => ({ k: 'value', min: 0, max: 10, step: 0.25, start: 0, display: 'slider' }),
  truth: mtT,
  reveal: (i) => [truthText([1.2, -3.1], `${i.W}·${n(i.l)} ÷ ${i.N} = ${n(mtT(i))} N·m`, 17), ...spin2(MT_M, 1, MT_RP + 0.3, 'truth')],
  hints: (i) => [
    [ring(MT_J, 0.5), ring(mtTip(i.l), 0.4)],
    [note([2.6, 1.3], 'gears multiply torque', 15)],
    [note([1.2, -3.1], `joint needs ${i.W}·${n(i.l)}`, 15)],
    [note([-2.2, 1.3], `÷ ${i.N} at motor`, 15)],
  ],
  misconceptions: [
    { test: (p, i) => Math.abs(p - Math.min(10, i.W * i.l)) < 0.13, hint: () => [note([2.6, 0.9], 'gears multiply torque', 14)] },
    { test: (p, i) => Math.abs(p - i.W / i.N) < 0.13 && i.l !== 1, hint: () => [note([2.6, 0.9], 'the lever counts too', 14)] },
  ],
});

// 2. Backlash: the motor (÷ N) goes forward, back, forward; the joint waits at each reversal until the gap closes.
interface BlI { A: number; D: number; E: number; b: number }
const BL_T = 6, BL_S = 31;
const blMotor = ({ A, D, E }: BlI) => (t: number) => t <= 2.5 ? (A * t) / 2.5 : t <= 4.5 ? A - (D * (t - 2.5)) / 2 : A - D + (E * (t - 4.5)) / 1.5;
/** The joint lies in the band [m, m + b]: forward the teeth push it at m, backward it rides at m + b. */
function blJoint(i: BlI): (t: number) => number {
  const m = blMotor(i), K = 1200, ys: number[] = [];
  let y = 0;
  for (let k = 0; k <= K; k++) { const x = m((BL_T * k) / K); y = Math.min(Math.max(y, x), x + i.b); ys.push(y); }
  return (t: number) => ys[Math.max(0, Math.min(K, Math.round((t / BL_T) * K)))]!;
}
const blTruth = (i: BlI) => xsOf(0, BL_T, BL_S).map((t) => cl(blJoint(i)(t)));
const blMotorS = (i: BlI) => xsOf(0, BL_T, BL_S).map((t) => blMotor(i)(t));
const backlash = defineProbe<BlI, number[]>({
  id: 'physics.gear-reduction/backlash', concept: 'physics.gear-reduction', pattern: 'sketch-curve', prompt: 'Sketch the joint angle over time.', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i = { A: r.pick([3.5, 4]), D: r.pick([2, 2.5]), E: r.pick([1.5, 2, 2.5]), b: r.pick([1, 1.25, 1.5]) };
      if (i.E > i.b + 0.4 && rms(blTruth(i), blMotorS(i)) > 0.6) return i;
    }
  },
  scene: (i) => scene2([-3.6, -1.2, 6.8, 5.6],
    arr([0, 0], [6.5, 0], 'fixed', 1.5), arr([0, -0.5], [0, 5.2], 'fixed', 1.5), txt([6.4, -0.45], 't', 'fixed', 15), txt([0.75, 5.2], 'angle', 'fixed', 14),
    ...[1, 2, 3, 4].flatMap((y) => [seg([-0.1, y], [0.1, y], 'fixed', 1.5), txt([-0.35, y], String(y), 'fixed', 12)]),
    curveEl(blMotor(i), 0, BL_T, 'accent', 2, true), txt([2.5, i.A + 0.4], 'motor ÷ N', 'accent', 14),
    // the mesh: one motor tooth between two joint teeth, with play b
    rect(-3.2, 2.2, -2.6, 3.4, 'given', true), rect(-1.6, 2.2, -1.0, 3.4, 'given', true), rect(-2.05, 2.6, -1.6, 4.2, 'accent', true),
    seg([-2.6, 2.0], [-2.05, 2.0], 'fixed', 2.5), txt([-2.3, 1.55], `gap ${n(i.b)}`, 'fixed', 14), txt([-2.1, 4.6], 'mesh', 'fixed', 14)),
  widget: () => ({ k: 'sketch', from: 0, to: BL_T, samples: BL_S, yMin: -0.5, yMax: 5 }),
  truth: blTruth,
  tolerance: 0.4,
  reveal: (i) => [curveEl(blJoint(i), 0, BL_T, 'truth', 3), seg([2.5, i.A], [2.5 + (2 * i.b) / i.D, i.A], 'truth', 5), truthText([3.6, i.A + 1.0], 'teeth lift off', 15)],
  hints: (i) => {
    const t1 = 2.5 + (2 * i.b) / i.D, t2 = 4.5 + (1.5 * i.b) / i.E;
    return [
      [ring([2.5, i.A], 0.35), ring([4.5, i.A - i.D], 0.35)],
      [note([4.3, 4.7], 'teeth lose contact', 14)],
      [seg([2.5, i.A], [t1, i.A], 'hint', 3), seg([4.5, i.A - i.D + i.b], [t2, i.A - i.D + i.b], 'hint', 3)],
      [seg([t1, i.A], [4.5, i.A - i.D + i.b], 'hint', 2, true), note([4.6, i.A - i.D + i.b + 0.6], `back: ${n(i.b)} above`, 13)],
    ];
  },
  misconceptions: [
    { test: (p, i) => rms(p, blMotorS(i)) < 0.4, hint: () => [note([4.3, 4.2], 'the gap: joint waits', 14)] },
  ],
});

// 3. Direct drive or gears: which joint follows a reversal at once, holds most, or turns fastest?
type DdK = 'direct' | 'one' | 'two';
type DdM = 'gap' | 'torque' | 'fast';
interface DdI { mode: DdM; r1: number; ra: number; rb: number; order: DdK[] }
const ddRatio = (i: DdI, k: DdK) => (k === 'direct' ? 1 : k === 'one' ? i.r1 : i.ra * i.rb);
const ddTruthK = (i: DdI): DdK => (i.mode === 'torque' ? (i.r1 > i.ra * i.rb ? 'one' : 'two') : 'direct');
const PIN = 10;   // pinion teeth
function ddCard(i: DdI, k: DdK): Scene2 {
  const els: El2[] = [rect(0, -0.45, 1.1, 0.45, 'given', true), txt([0.55, -0.85], 'motor', 'fixed', 13), seg([1.1, 0], [1.5, 0], 'given', 3)];
  const RP = 0.28, Rof = (r: number) => Math.min(0.8, RP * r);
  let hub: V2;
  if (k === 'direct') { hub = [2.6, 0]; els.push(seg([1.5, 0], hub, 'given', 3)); }
  else if (k === 'one') {
    const Rg = Rof(i.r1), c: V2 = [1.5 + 2 * RP + Rg + 0.1, 0];
    els.push(...gear([1.5 + RP, 0], RP, 'given', 0, 6), ...gear(c, Rg, 'given', 0.1, Math.min(26, 6 * i.r1)),
      txt([1.5 + RP, RP + 0.4], `${PIN}`, 'accent', 12), txt([c[0], Rg + 0.42], `${PIN * i.r1}`, 'accent', 12));
    hub = c;
  } else {
    const Ra = Rof(i.ra), Rb = Rof(i.rb), c2: V2 = [1.5 + 2 * RP + Ra + 0.1, 0], c3: V2 = [c2[0] + Ra + 0.55, 0], c4: V2 = [c3[0] + RP + Rb + 0.1, 0];
    els.push(...gear([1.5 + RP, 0], RP, 'given', 0, 6), ...gear(c2, Ra, 'given', 0.1, 6 * i.ra), seg(c2, c3, 'given', 3),
      ...gear(c3, RP, 'given', 0.3, 6), ...gear(c4, Rb, 'given', 0.2, 6 * i.rb),
      txt([1.5 + RP, RP + 0.4], `${PIN}`, 'accent', 12), txt([c2[0], Ra + 0.42], `${PIN * i.ra}`, 'accent', 12),
      txt([c3[0], RP + 0.4], `${PIN}`, 'accent', 12), txt([c4[0], Rb + 0.42], `${PIN * i.rb}`, 'accent', 12), txt([(c2[0] + c3[0]) / 2, -0.95], 'shaft', 'fixed', 11));
    hub = c4;
  }
  els.push(seg(hub, add(hub, [0.5, -1.3]), 'given', 6), pt(hub, 'given', 6));
  return scene2([-0.3, -1.8, 6.4, 1.6], ...els);
}
const DD_P: Record<DdM, string> = { gap: 'Which joint follows a reversal at once?', torque: 'Which joint can hold the most load?', fast: 'Which joint turns fastest?' };
const directDrive = defineProbe<DdI, number>({
  id: 'physics.gear-reduction/direct-drive', concept: 'physics.gear-reduction', pattern: 'pick-picture', prompt: 'Pick the joint: geared or direct?', difficulty: 2,
  promptFor: (i) => DD_P[i.mode],
  generate: (r) => {
    for (;;) {
      const i: DdI = { mode: r.pick(['gap', 'gap', 'torque', 'fast'] as DdM[]), r1: r.pick([3, 4, 5, 6]), ra: r.pick([2, 3]), rb: r.pick([2, 3]), order: r.shuffle(['direct', 'one', 'two'] as DdK[]) };
      if (i.r1 !== i.ra * i.rb) return i;
    }
  },
  scene: (i) => scene2([-3.2, -2.2, 3.2, 2.2],
    rect(-2.6, -0.5, -1.4, 0.5, 'given', true), txt([-2.0, -0.9], 'same motor', 'fixed', 14),
    ...(i.mode === 'gap' ? [...spin2([-2.0, 0], 1, 0.85, 'accent', 0.2 * PI), ...spin2([-2.0, 0], -1, 1.15, 'accent', 0.8 * PI), txt([0.9, 1.4], 'forward, then back', 'accent', 15)]
      : i.mode === 'torque' ? [arr([2.7, 1.2], [2.7, -1.2], 'accent', 4, 'load'), txt([0.9, 1.6], 'same motor torque', 'accent', 15)]
        : [...spin2([-2.0, 0], 1, 0.85, 'accent', 0.2 * PI), txt([0.9, 1.4], 'same motor speed', 'accent', 15)]),
    txt([0.9, -1.6], 'teeth counts shown', 'fixed', 14)),
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => ddCard(i, k)) }),
  truth: (i) => i.order.indexOf(ddTruthK(i)),
  reveal: (i) => [truthText([0.9, -0.4], i.mode === 'torque' ? `torque × ${ddRatio(i, ddTruthK(i))}` : i.mode === 'gap' ? 'direct: no gap' : 'no gears: ×1 speed', 17)],
  hints: (i) => i.mode === 'torque' ? [
    [box([0.9, -1.6], 3.6, 0.6)],
    [note([0.9, 0.6], 'torque × teeth ratio', 14)],
    [note([0.9, 0.1], 'two stages multiply', 14)],
    [note([0.9, -0.4], `${i.ra} × ${i.rb} vs ${i.r1}`, 15)],
  ] : i.mode === 'gap' ? [
    [ring([-2.0, 0], 1.3)],
    [note([0.9, 0.6], 'meshes have play', 14)],
    [note([0.9, 0.1], 'meshes add play', 14)],
    [note([0.9, -0.4], 'no teeth?', 14)],
  ] : [
    [ring([-2.0, 0], 1.0)],
    [note([0.9, 0.6], 'big gear: slower', 14)],
    [note([0.9, 0.1], 'speed ÷ teeth ratio', 14)],
    [note([0.9, -0.4], 'ratio 1 wins', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.mode !== 'torque' && i.order[p] === 'two', hint: () => [note([0.9, -1.0], 'more gears, more gaps', 14)] },
    { test: (p, i) => i.mode === 'torque' && i.order[p] === 'direct', hint: () => [note([0.9, -1.0], 'no gears: torque × 1', 14)] },
    { test: (p, i) => i.mode === 'torque' && i.order[p] !== 'direct' && i.order[p] !== ddTruthK(i), hint: () => [note([0.9, -1.0], 'multiply both stages', 14)] },
  ],
});

// ═════════════════════════ grasp.multifingered-hand ═════════════════════════
// Prosthetic hands by what moves them: nothing, the other hand, a body motion pulling a cable, a battery.
type HdK = 'shell' | 'knob' | 'cable' | 'battery';
interface HdI { kind: HdK; order: HdK[] }
const handEls = (kind: HdK, role: Role): El2[] => {
  const fingers = kind === 'shell' ? [rect(1.2, -0.75, 2.3, 0.75, role, true)]
    : [0.5, 0, -0.5].map((y) => rect(1.2, y - 0.17, 2.3, y + 0.17, role, false, 2));
  return [rect(-3.0, -0.55, 0, 0.55, role, false, 2), rect(0, -0.8, 1.2, 0.8, role, kind === 'shell', 2), ...fingers];
};
const hdMech = (kind: HdK): El2[] => {
  switch (kind) {
    case 'shell': return [txt([0, 1.4], 'no moving parts', 'fixed', 14)];
    case 'knob': return [circ([-0.25, 0.85], 0.28, 'accent', false, true), ...[0, 1, 2, 3, 4, 5].map((k) => seg(P(k * PI / 3, 0.28, [-0.25, 0.85]), P(k * PI / 3, 0.42, [-0.25, 0.85]), 'accent', 2)), seg([-0.25, 0.6], [1.3, 0.5], 'accent', 1.5), txt([-0.3, 1.55], 'wrist knob', 'accent', 14)];
    case 'cable': return [poly([[2.2, 0.5], [0.6, 0.5], [0.2, 0.62], [-2.8, 0.62], [-3.6, 1.4], [-4.2, 1.9]], 'accent', 2), circ([-4.4, 2.05], 0.3, 'accent', false, false, 2.5), txt([-3.0, 1.75], 'strap', 'accent', 14)];
    case 'battery': return [circ([0.5, 0], 0.32, 'accent', false, true), txt([0.5, -0.02], 'M', 'given', 13), rect(-2.4, -0.3, -1.4, 0.3, 'accent', true),
      poly([[0.2, 0.08], [-1.4, 0.08]], 'accent', 1.5), poly([[0.2, -0.08], [-1.4, -0.08]], 'accent', 1.5), txt([-1.9, 0.75], '+ −', 'accent', 14)];
  }
};
const hdPath = (kind: HdK): V2[] => kind === 'cable' ? [[-4.2, 1.9], [-2.8, 0.62], [0.6, 0.5], [2.2, 0.5]] : kind === 'battery' ? [[-1.9, 0], [0.5, 0], [2.2, 0]] : kind === 'knob' ? [[-0.25, 0.85], [1.3, 0.5], [2.2, 0.5]] : [[0.6, 0], [1.6, 0]];
const HD_CARD: Record<HdK, string> = { shell: 'nothing', knob: 'other hand', cable: 'shoulder shrug', battery: 'battery' };
function hdCard(k: HdK): Scene2 {
  const v = [-1.8, -1.6, 1.8, 1.8] as const;
  switch (k) {
    case 'shell': return scene2(v, circ([0, 0.2], 0.8, 'given', false, false, 2.5), seg(P(0.75 * PI, 0.8, [0, 0.2]), P(1.75 * PI, 0.8, [0, 0.2]), 'given', 2.5), txt([0, -1.2], HD_CARD[k], 'given', 14));
    case 'knob': return scene2(v, rect(-0.9, -0.2, 0.3, 0.5, 'given'), ...[-0.6, -0.2, 0.2].map((x) => rect(x, 0.5, x + 0.22, 1.2, 'given')), ...spin2([0.9, 0.3], 1, 0.45, 'accent'), txt([0, -1.2], HD_CARD[k], 'given', 14));
    case 'cable': return scene2(v, circ([0, 1.1], 0.35, 'given'), poly([[-1.1, 0.1], [-0.4, 0.45], [0.4, 0.45], [1.1, 0.1]], 'given', 2.5), seg([0, 0.45], [0, -0.7], 'given', 2.5),
      arr([0.75, 0.1], [0.75, 0.75], 'accent', 2.5), txt([0, -1.2], HD_CARD[k], 'given', 14));
    case 'battery': return scene2(v, rect(-0.9, -0.4, 0.8, 0.6, 'given', false, 2.5), rect(0.8, -0.05, 1.0, 0.25, 'given', true), txt([-0.45, 0.1], '−', 'given', 18), txt([0.4, 0.1], '+', 'given', 18), txt([0, -1.2], HD_CARD[k], 'given', 14));
  }
}
const whatDrivesIt = defineProbe<HdI, number>({
  id: 'grasp.multifingered-hand/what-drives-it', concept: 'grasp.multifingered-hand', pattern: 'pick-picture', prompt: 'What moves these fingers?', difficulty: 1,
  generate: (r) => ({ kind: r.pick(['shell', 'knob', 'cable', 'battery'] as HdK[]), order: r.shuffle(['shell', 'knob', 'cable', 'battery'] as HdK[]) }),
  scene: ({ kind }) => scene2([-5.0, -2.0, 3.2, 2.6], ...handEls(kind, 'given'), ...hdMech(kind), txt([1.7, -1.5], 'prosthetic hand', 'fixed', 14)),
  widget: ({ order }) => ({ k: 'choice', options: order.map(hdCard) }),
  truth: ({ kind, order }) => order.indexOf(kind),
  reveal: ({ kind }) => [poly(hdPath(kind), 'truth', 4), truthText([-2.0, -1.5], HD_CARD[kind], 16)],
  hints: ({ kind }) => [
    [kind === 'shell' ? ring([1.75, 0], 0.9) : ring(hdPath(kind)[0]!, 0.5)],
    [note([-2.0, 2.3], 'follow the energy', 14)],
    [poly(hdPath(kind), 'hint', 3, false, false, true)],
    [note([-2.0, -1.5], kind === 'shell' ? 'nothing to drive' : kind === 'knob' ? 'someone turns it' : kind === 'cable' ? 'a body pull' : 'stored energy', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.kind === 'battery' && i.order[p] === 'cable', hint: () => [note([-2.0, -1.0], 'wires, not a cable', 14)] },
    { test: (p, i) => i.kind === 'cable' && i.order[p] === 'battery', hint: () => [note([-2.0, -1.0], 'cable = body pull', 14)] },
    { test: (p, i) => i.kind === 'shell' && i.order[p] !== 'shell', hint: () => [note([-2.0, -1.0], 'nothing in it moves', 14)] },
  ],
});

// ═════════════════════════ 3D helpers ═════════════════════════
const add3 = (a: readonly number[], b: readonly number[]): V3 => [a[0]! + b[0]!, a[1]! + b[1]!, a[2]! + b[2]!];
const sc3 = (a: readonly number[], s: number): V3 => [a[0]! * s, a[1]! * s, a[2]! * s];
const len3 = (a: readonly number[]) => Math.hypot(a[0]!, a[1]!, a[2]!);
const cl3 = (a: readonly number[]): V3 => [cl(a[0]!), cl(a[1]!), cl(a[2]!)];
const near3 = (a: readonly number[], b: readonly number[], tol = 0.25) => len3([a[0]! - b[0]!, a[1]! - b[1]!, a[2]! - b[2]!]) <= tol;
const arr3 = (from: V3, to: V3, role: Role = 'given', label?: string, width = 3): El3 => ({ k: 'arrow3', from, to, role, width, ...(label ? { label } : {}) });
const t3 = (at: V3, text: string, role: Role = 'given', size?: number): El3 => ({ k: 'text3', at, text, role, ...(size ? { size } : {}) });
const seg3 = (a: V3, b: V3, role: Role = 'given', dash = false, width = 2.5): El3 => ({ k: 'segment3', a, b, role, width, ...(dash ? { dash } : {}) });
const fmt3 = (a: readonly number[]) => `(${a.map((x) => n(cl(x))).join(', ')})`;
const cam = (distance: number, target: V3, yaw = -0.9, pitch = 0.45) => ({ distance, target, yaw, pitch });
const I4: Mat = homog(rotZ(0), [0, 0, 0]);
const fm = (x: number) => n(cl(x));
const rowStr = (r: readonly number[]) => r.map((x) => fm(x).padStart(2, ' ')).join('   ');
const mat3 = (A: Mat, at: V3, label: string, role: Role = 'given'): El3[] =>
  [t3(at, label, role, 14), ...A.map((r, k) => t3(add3(at, [0, 0, -0.35 * (k + 1)]), `[ ${rowStr(r)} ]`, role, 13))];

// ═════════════════════════ rigid.rdot-rinv-skew ═════════════════════════
// 1. Frame B turns about its origin; the x and y tips' velocities are given (in B's axes). Where does ż point?
interface TtI { a: number; b: number; c: number }
const ttZdot = ({ a, b }: TtI): V3 => [b, -a, 0];
const ttT = (i: TtI): V3 => cl3(add3([0, 0, 1], ttZdot(i)));
const thirdTip = defineProbe<TtI, V3>({
  id: 'rigid.rdot-rinv-skew/third-tip', concept: 'rigid.rdot-rinv-skew', pattern: 'place-point', prompt: 'Place the tip of z’s velocity arrow.', difficulty: 4,
  generate: (r) => ({ a: r.pick([-1, -0.5, 0.5, 1]), b: r.pick([-1, -0.5, 0.5, 1]), c: r.pick([-1, 0, 1]) }),
  scene: ({ a, b, c }) => scene3([
    { k: 'floor', size: 3, step: 0.5 },
    { k: 'frame3', g: I4, len: 1, role: 'given', label: 'B' },
    arr3([1, 0, 0], [1, c, -b], 'accent', 'ẋ', 3), arr3([0, 1, 0], [-c, 1, a], 'accent', 'ẏ', 3),
    { k: 'point3', at: [0, 0, 1], role: 'given', size: 0.07, label: 'z tip' },
    t3([-1.6, 1.6, 2.3], `ẋ = ${fmt3([0, c, -b])}`, 'accent'), t3([-1.6, 1.6, 1.9], `ẏ = ${fmt3([-c, 0, a])}`, 'accent'), t3([-1.6, 1.6, 1.5], 'rigid, turning', 'fixed'),
  ], cam(6, [0, 0, 0.5])),
  widget: () => ({ k: 'point3', start: [-1.2, 1.2, 1.9], snap: 0.05 }),
  truth: ttT,
  tolerance: 0.2,
  reveal: (i) => [arr3([0, 0, 1], ttT(i), 'truth', 'ż', 4), t3([-1.6, 1.6, 1.1], 'RᵀṘ is skew', 'truth')],
  hints: (i) => [
    [ring3([0, 0, 1], 0.2)],
    [note3([-1.6, 1.6, 1.1], 'x·z, y·z stay 0'), note3([-1.6, 1.6, 0.75], 'z·z stays 1')],
    [seg3([1, 0, 0], [1, 0, -i.b], 'hint', true, 3), note3([1.3, 0, -i.b], `ẋ·z = ${fm(-i.b)}`)],
    [seg3([0, 1, 0], [0, 1, i.a], 'hint', true, 3), note3([0, 1.3, i.a], `ẏ·z = ${fm(i.a)}`)],
  ],
  misconceptions: [
    { test: (p, i) => near3(p, add3([0, 0, 1], [-i.b, i.a, 0]), 0.2), hint: () => [note3([-1.6, 1.6, 0.4], 'opposite sign: ż·x = −ẋ·z')] },
    { test: (p) => Math.abs(p[2] - 1) > 0.3, hint: () => [note3([-1.6, 1.6, 0.4], 'its length is fixed')] },
  ],
});

// 2. Numeric R and Ṙ: pick every product that comes out skew.
type BsK = 'RtRd' | 'RdRt' | 'Rd' | 'Rdt' | 'RdR' | 'R';
const BS_L: Record<BsK, string> = { RtRd: 'RᵀṘ', RdRt: 'ṘRᵀ', Rd: 'Ṙ', Rdt: 'Ṙᵀ', RdR: 'ṘR', R: 'R' };
interface BsI { ax: 'x' | 'z'; deg: number; w: number; cards: BsK[] }
const rotA = (ax: 'x' | 'z', a: number) => (ax === 'x' ? rotX(a) : rotZ(a));
const bsR = (i: BsI) => rotA(i.ax, i.deg * DEG);
const bsRd = (i: BsI) => rotA(i.ax, i.deg * DEG + PI / 2).map((r, k) => r.map((x, j) => cl(i.w * (x - ((i.ax === 'x' ? k === 0 && j === 0 : k === 2 && j === 2) ? 1 : 0)))));
const bsMat = (i: BsI, k: BsK): number[][] => {
  const R = bsR(i), Rd = bsRd(i);
  const M = k === 'RtRd' ? mul(transpose(R), Rd) : k === 'RdRt' ? mul(Rd, transpose(R)) : k === 'Rd' ? Rd : k === 'Rdt' ? transpose(Rd) : k === 'RdR' ? mul(Rd, R) : R;
  return M.map((r) => r.map(cl));
};
const isSkew = (A: number[][]) => A.every((r, k) => r.every((x, j) => Math.abs(x + A[j]![k]!) < 1e-6));
const bsCard = (i: BsI, k: BsK): Scene2 => scene2([-2.2, -1.7, 2.2, 1.7], txt([0, 1.3], BS_L[k], 'accent', 18),
  { k: 'matrix', at: [-1.6, 0.85], rows: bsMat(i, k).map((r) => r.map((x) => fm(x))), role: 'given', cell: 22 });
const bodySide = defineProbe<BsI, number[]>({
  id: 'rigid.rdot-rinv-skew/body-side', concept: 'rigid.rdot-rinv-skew', pattern: 'pick-picture', prompt: 'Pick every matrix that is skew.', difficulty: 3,
  generate: (r) => ({ ax: r.pick(['x', 'z'] as const), deg: r.pick([0, 30, 60, 90, 90]), w: r.pick([1, 2]),
    cards: r.shuffle(['RtRd', 'RdRt', 'Rd', ...r.shuffle(['Rdt', 'RdR', 'R'] as BsK[]).slice(0, 2)] as BsK[]) }),
  scene: (i) => scene2([-5.2, -2.6, 5.2, 2.6],
    txt([-4.4, 1.6], 'R =', 'given', 18), { k: 'matrix', at: [-3.8, 2.2], rows: bsR(i).map((r) => r.map((x) => fm(x))), role: 'given', cell: 28 },
    txt([0.9, 1.6], 'Ṙ =', 'accent', 18), { k: 'matrix', at: [1.5, 2.2], rows: bsRd(i).map((r) => r.map((x) => fm(x))), role: 'accent', cell: 28 },
    txt([-2.6, -2.0], `turn about ${i.ax}`, 'fixed', 15), txt([2.6, -2.0], `θ = ${i.deg}°, θ̇ = ${i.w}`, 'fixed', 15)),
  widget: (i) => ({ k: 'pick', options: i.cards.map((k) => bsCard(i, k)) }),
  truth: (i) => i.cards.map((k, j) => (isSkew(bsMat(i, k)) ? j : -1)).filter((j) => j >= 0),
  reveal: (i) => [truthText([0, -1.3], i.cards.filter((k) => isSkew(bsMat(i, k))).map((k) => BS_L[k]).join(', '), 18)],
  hints: (i) => [
    [note([0, -0.4], 'diagonal must be 0', 14)],
    [note([0, -0.9], 'skew: Aᵀ = −A', 14)],
    [note([0, -1.4], 'RRᵀ = I, differentiate', 14)],
    [note([0, -1.9], i.deg === 0 ? 'θ = 0: R = I' : 'compare (1,2) and (2,1)', 14)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((j) => i.cards[j] === 'Rd') && !isSkew(bsMat(i, 'Rd')), hint: () => [note([3.4, -0.9], 'Ṙ alone is not skew', 14)] },
    { test: (p, i) => i.cards.some((k, j) => (k === 'RtRd' || k === 'RdRt') && !p.includes(j)), hint: () => [note([3.4, -0.9], 'both products are skew', 14)] },
    { test: (p, i) => i.deg === 0 && i.cards.some((k, j) => (k === 'Rd' || k === 'Rdt') && !p.includes(j)), hint: () => [note([3.4, -0.9], 'R = I here', 14)] },
  ],
});

// ═════════════════════════ rigid.angular-velocity-relation ═════════════════════════
// R(t) = Rz(α)Rx(θ(t)) or Rx(θ(t))Rz(α): read ω^s = (ṘRᵀ)∨ or ω^b = (RᵀṘ)∨ off the matrices.
interface FmI { form: 0 | 1; al: number; th: number; w: number; ask: 's' | 'b' }
const dRx = (a: number) => [[0, 0, 0], [0, -Math.sin(a), -Math.cos(a)], [0, Math.cos(a), -Math.sin(a)]];
const fmR = ({ form, al, th }: FmI) => (form === 0 ? mul(rotZ(al * DEG), rotX(th * DEG)) : mul(rotX(th * DEG), rotZ(al * DEG))).map((r) => r.map(cl));
const fmRd = ({ form, al, th, w }: FmI) => (form === 0 ? mul(rotZ(al * DEG), dRx(th * DEG)) : mul(dRx(th * DEG), rotZ(al * DEG))).map((r) => r.map((x) => cl(w * x)));
const fmWs = (i: FmI): V3 => cl3(vee(mul(fmRd(i), transpose(fmR(i)))));
const fmWb = (i: FmI): V3 => cl3(vee(mul(transpose(fmR(i)), fmRd(i))));
const fmT = (i: FmI) => (i.ask === 's' ? fmWs(i) : fmWb(i));
const fromMatrix = defineProbe<FmI, V3>({
  id: 'rigid.angular-velocity-relation/from-matrix', concept: 'rigid.angular-velocity-relation', pattern: 'place-point', prompt: 'Place the tip of ω from R and Ṙ.', difficulty: 4,
  promptFor: (i) => (i.ask === 's' ? 'Place the tip of ω^s.' : 'Place the tip of ω^b.'),
  generate: (r) => ({ form: r.pick([0, 1] as const), al: r.pick([90, -90]), th: r.pick([0, 90]), w: r.pick([-1.5, -1, 1, 1.5]), ask: r.pick(['s', 'b'] as const) }),
  scene: (i) => scene3([
    { k: 'floor', size: 3, step: 0.5 },
    { k: 'frame3', g: I4, len: 0.9, role: 'fixed', label: 'S' },
    { k: 'frame3', g: homog(fmR(i), [0, 0, 0]), len: 1.3, role: 'given', label: 'B' },
    ...mat3(fmR(i), [-2.2, 2.2, 3.0], 'R ='), ...mat3(fmRd(i), [-2.2, 2.2, 1.4], 'Ṙ =', 'accent'),
    t3([2.0, -2.0, 2.6], i.ask === 's' ? 'ω^s = ?' : 'ω^b = ?', 'accent', 16),
  ], cam(7.5, [0, 0, 0.6], -0.8, 0.4)),
  widget: () => ({ k: 'point3', start: [0.8, -0.8, 1.6], snap: 0.05 }),
  truth: fmT,
  tolerance: 0.2,
  reveal: (i) => [arr3([0, 0, 0], fmT(i), 'truth', i.ask === 's' ? 'ω^s' : 'ω^b', 4), ...mat3(i.ask === 's' ? mul(fmRd(i), transpose(fmR(i))) : mul(transpose(fmR(i)), fmRd(i)), [2.0, -2.0, 2.2], i.ask === 's' ? 'ṘRᵀ =' : 'RᵀṘ =', 'truth')],
  hints: (i) => {
    const t = fmT(i), k = t.findIndex((x) => Math.abs(x) > 1e-6);
    const e: V3 = [k === 0 ? Math.sign(t[0]) : 0, k === 1 ? Math.sign(t[1]) : 0, k === 2 ? Math.sign(t[2]) : 0];
    return [
      [note3([2.0, -2.0, 2.2], i.ask === 's' ? 'ṘRᵀ: Ṙ first' : 'RᵀṘ: Rᵀ first')],
      [note3([2.0, -2.0, 1.8], 'read (3,2), (1,3), (2,1)')],
      [nudge3([0, 0, 0], e, 'this way')],
      [{ k: 'axis3', point: [0, 0, 0], dir: t, length: 4, role: 'hint', width: 2 }],
    ];
  },
  misconceptions: [
    { test: (p, i) => !near3(fmWs(i), fmWb(i), 0.4) && near3(p, i.ask === 's' ? fmWb(i) : fmWs(i), 0.2), hint: (i) => [note3([2.0, -2.0, 1.2], i.ask === 's' ? 'that is RᵀṘ: body' : 'that is ṘRᵀ: spatial')] },
    { test: (p, i) => near3(p, sc3(fmT(i), -1), 0.2), hint: () => [note3([2.0, -2.0, 1.2], 'read below the diagonal')] },
  ],
});

// ═════════════════════════ rigid.body-velocity ═════════════════════════
// The one-joint link of the book's example: B's own-axes velocity v^b is the same arrow at every angle.
interface VbI { l2: number; w: number }
const VB_J: V2 = [-3.9, 0.3], VB_K = 0.7, VB_S = 25;
const vbB = (l2: number, th: number): V2 => add(VB_J, scale([-Math.sin(th), Math.cos(th)], VB_K * l2));
const vbFrame = (l2: number, th: number, role: Role, len = 0.55): El2[] => {
  const o = vbB(l2, th);
  return [arr(o, add(o, scale([Math.cos(th), Math.sin(th)], len)), role === 'given' ? 'x' : role, 2), arr(o, add(o, scale([-Math.sin(th), Math.cos(th)], len)), role === 'given' ? 'y' : role, 2)];
};
const vbTruth = ({ l2, w }: VbI) => xsOf(0, 2 * PI, VB_S).map(() => cl(-l2 * w));
const vbOverTurn = defineProbe<VbI, number[]>({
  id: 'rigid.body-velocity/vb-over-turn', concept: 'rigid.body-velocity', pattern: 'sketch-curve', prompt: 'Sketch v^b_x as the link turns once.', difficulty: 3,
  generate: (r) => ({ l2: r.pick([1, 1.5, 2]), w: r.pick([-1, 1]) }),
  scene: ({ l2, w }) => {
    const A: V2 = [VB_J[0], VB_J[1] - 2.5];
    return scene2([-6.4, -3.2, 6.9, 3.2],
      arr(A, add(A, [0.6, 0]), 'fixed', 2), arr(A, add(A, [0, 0.6]), 'fixed', 2), txt(add(A, [-0.35, -0.3]), 'A', 'fixed', 15),
      seg(A, VB_J, 'fixed', 1.5, true), circ(VB_J, VB_K * l2, 'fixed', true, false, 1.2),
      { k: 'arm', pts: [VB_J, vbB(l2, 0)], role: 'given', width: 5, base: false }, pt(VB_J, 'given', 7), ...vbFrame(l2, 0, 'given'),
      txt(add(vbB(l2, 0), [-0.4, 0.3]), 'B', 'given', 15), ...spin2(VB_J, w, 0.4, 'accent'), txt([-5.6, 2.7], `θ̇ = ${w}, l₂ = ${n(l2)}`, 'accent', 15),
      arr([0, 0], [6.6, 0], 'fixed', 1.5), arr([0, -2.8], [0, 2.9], 'fixed', 1.5), txt([6.6, -0.4], 'θ', 'fixed', 15), txt([0.75, 2.8], 'v^b_x', 'fixed', 15),
      ...[1, 2].map((k) => seg([k * PI, -0.12], [k * PI, 0.12], 'fixed', 1.5)), txt([PI, -0.45], 'π', 'fixed', 14), txt([2 * PI, -0.45], '2π', 'fixed', 14),
      ...[-2, -1, 1, 2].map((y) => txt([-0.35, y], n(y), 'fixed', 12)));
  },
  widget: () => ({ k: 'sketch', from: 0, to: 2 * PI, samples: VB_S, yMin: -2.5, yMax: 2.5 }),
  truth: vbTruth,
  reveal: ({ l2, w }) => [curveEl(() => -l2 * w, 0, 2 * PI, 'truth', 3), ...[0.5 * PI, PI].flatMap((th) => [arr(vbB(l2, th), add(vbB(l2, th), scale([Math.cos(th), Math.sin(th)], -0.5 * l2 * w)), 'truth', 2.5)]),
    truthText([3.2, 2.6], `v^b = (${n(-l2 * w)}, 0)`, 16)],
  hints: ({ l2, w }) => [
    [ring(vbB(l2, 0), 0.45)],
    [arr(vbB(l2, 0), add(vbB(l2, 0), [-0.5 * l2 * w, 0]), 'hint', 2.5, 'ṗ')],
    [...vbFrame(l2, 0.5 * PI, 'hint', 0.45), ...vbFrame(l2, PI, 'hint', 0.45), note([3.2, 2.6], 'same in B’s axes', 14)],
    [mark([0, -l2 * w])],
  ],
  misconceptions: [
    { test: (p, { l2, w }) => rms(p, xsOf(0, 2 * PI, VB_S).map((t) => -l2 * w * Math.cos(t))) < 0.6, hint: () => [note([3.2, -2.6], 'that is ṗ_x: A’s axes', 14)] },
    { test: (p, { l2, w }) => rms(p, xsOf(0, 2 * PI, VB_S).map(() => l2 * w)) < 0.6, hint: () => [note([3.2, -2.6], 'check the sign', 14)] },
  ],
});

// ═════════════════════════ vectors.triple-product ═════════════════════════
// One slanted box a, b, c; the six orderings of u·(v×w) and which equal +V.
type Ex = { lab: string; u: 0 | 1 | 2; v: 0 | 1 | 2; w: 0 | 1 | 2; cyc: boolean };   // (u×v)·w as a base u, v and a third edge w
const EXS: Ex[] = [
  { lab: '(a×b)·c', u: 0, v: 1, w: 2, cyc: true }, { lab: 'b·(c×a)', u: 2, v: 0, w: 1, cyc: true }, { lab: 'c·(a×b)', u: 0, v: 1, w: 2, cyc: true },
  { lab: 'c·(b×a)', u: 1, v: 0, w: 2, cyc: false }, { lab: 'a·(c×b)', u: 2, v: 1, w: 0, cyc: false }, { lab: 'b·(a×c)', u: 0, v: 2, w: 1, cyc: false },
];
interface TpI { p: number; q1: number; q2: number; r1: number; r2: number; r3: number }
const tpVecs = (i: TpI): V3[] => [[i.p, 0, 0], [i.q1, i.q2, 0], [i.r1, i.r2, i.r3]];
const tpV = (i: TpI) => i.p * i.q2 * i.r3;
const pr = (v: readonly number[]): V2 => [v[0]! + 0.8 * v[1]!, v[2]! + 0.45 * v[1]!];
const tpGen = (r: { pick: <T>(a: readonly T[]) => T }): TpI => ({ p: r.pick([1, 2, 3]), q1: r.pick([0, 1]), q2: r.pick([1, 2]), r1: r.pick([0, 1]), r2: r.pick([0, 1]), r3: r.pick([1, 2, 3]) });
function boxEls(i: TpI, ex: Ex | null, role: Role, fit: readonly [number, number, number, number]): El2[] {
  const V = tpVecs(i);
  const corners = [0, 1, 2, 3, 4, 5, 6, 7].map((m) => add3(add3(sc3(V[0]!, m & 1), sc3(V[1]!, (m >> 1) & 1)), sc3(V[2]!, (m >> 2) & 1)));
  const ps = corners.map(pr), x0 = Math.min(...ps.map((p) => p[0])), x1 = Math.max(...ps.map((p) => p[0])), y0 = Math.min(...ps.map((p) => p[1])), y1 = Math.max(...ps.map((p) => p[1]));
  const s = Math.min((fit[2] - fit[0]) / (x1 - x0), (fit[3] - fit[1]) / (y1 - y0));
  const o: V2 = [(fit[0] + fit[2]) / 2 - (s * (x0 + x1)) / 2, (fit[1] + fit[3]) / 2 - (s * (y0 + y1)) / 2];
  const q = (x: readonly number[]) => add(o, scale(pr(x), s));
  const edges: El2[] = [];
  for (let m = 0; m < 8; m++) for (let b = 0; b < 3; b++) if (!(m & (1 << b))) edges.push(seg(q(corners[m]!), q(corners[m | (1 << b)]!), 'fixed', 1.3));
  const els: El2[] = [...edges, ...[0, 1, 2].map((k) => arr(q([0, 0, 0]), q(V[k]!), role, 2.5, 'abc'[k]!))];
  if (ex) {
    const U = V[ex.u]!, W = V[ex.v]!, nrm = cross(U, W), L = len3(nrm) || 1, ctr = sc3(add3(U, W), 0.5);
    els.unshift(poly([q([0, 0, 0]), q(U), q(add3(U, W)), q(W)], 'accent', 1.5, true, true));
    els.push(arr(q(ctr), q(add3(ctr, sc3(nrm, 1.2 / L))), 'accent', 3), seg(q(ctr), q(add3(ctr, V[ex.w]!)), 'given', 1.5, true));
  }
  return els;
}
interface SbI extends TpI { cards: number[] }
const swapBase = defineProbe<SbI, number[]>({
  id: 'vectors.triple-product/swap-base', concept: 'vectors.triple-product', pattern: 'pick-picture', prompt: 'Pick every product equal to +V.', difficulty: 3,
  generate: (r) => ({ ...tpGen(r), cards: r.shuffle([0, 1, 2, 3, 4, 5]).slice(0, 5) }),
  scene: (i) => scene2([-4.8, -2.2, 4.8, 3.6], ...boxEls(i, null, 'given', [-4.4, -1.8, 0, 3.0]), txt([2.6, 2.9], `a·(b×c) = ${tpV(i)}`, 'given', 18), txt([2.6, 2.2], '= V', 'given', 18)),
  widget: (i) => ({ k: 'pick', options: i.cards.map((k) => scene2([-2.6, -2.2, 2.6, 2.6], ...boxEls(i, EXS[k]!, 'given', [-2.2, -2.0, 2.2, 1.6]), txt([0, 2.2], EXS[k]!.lab, 'given', 17))) }),
  truth: (i) => i.cards.map((k, j) => (EXS[k]!.cyc ? j : -1)).filter((j) => j >= 0),
  reveal: (i) => [truthText([2.6, 1.3], i.cards.filter((k) => EXS[k]!.cyc).map((k) => EXS[k]!.lab).join('  '), 15), truthText([2.6, 0.6], 'cyclic: +V', 16)],
  hints: () => [
    [box([2.6, 2.9], 3.2, 0.6)],
    [note([2.6, 0.6], 'same box', 14)],
    [note([2.6, 0.0], 'a → b → c → a', 15)],
    [note([2.6, -0.6], 'reversed order: −V', 14)],
  ],
  misconceptions: [
    { test: (p, i) => p.some((j) => !EXS[i.cards[j]!]!.cyc), hint: () => [note([2.6, -1.3], 'reversed: sign flips', 14)] },
    { test: (p, i) => i.cards.some((k, j) => EXS[k]!.cyc && !p.includes(j)), hint: () => [note([2.6, -1.3], 'cyclic: same volume', 14)] },
  ],
});
interface SsI extends TpI { ex: number }
const setSwapped = defineProbe<SsI, number>({
  id: 'vectors.triple-product/set-swapped', concept: 'vectors.triple-product', pattern: 'set-value', prompt: 'Set the value of the new product.', difficulty: 2,
  generate: (r) => ({ ...tpGen(r), ex: r.int(0, 5) }),
  scene: (i) => {
    const V = tpVecs(i);
    return scene2([-4.8, -2.2, 5.2, 3.8], ...boxEls(i, null, 'given', [-4.4, -1.8, 0.6, 3.2]),
      ...V.map((v, k) => txt([3.2, 3.2 - 0.6 * k], `${'abc'[k]} = ${fmt3(v)}`, 'given', 15)),
      txt([3.2, 1.2], `a·(b×c) = ${tpV(i)}`, 'given', 16), txt([3.2, 0.4], `${EXS[i.ex]!.lab} = ?`, 'accent', 18));
  },
  widget: () => ({ k: 'value', min: -20, max: 20, step: 1, start: 0, display: 'slider' }),
  truth: (i) => (EXS[i.ex]!.cyc ? 1 : -1) * tpV(i),
  reveal: (i) => [...boxEls(i, EXS[i.ex]!, 'truth', [-4.4, -1.8, 0.6, 3.2]).filter((e) => e.k !== 'segment' || e.role !== 'fixed'), truthText([3.2, -0.4], `${EXS[i.ex]!.cyc ? '' : '−'}${tpV(i)}`, 20)],
  hints: (i) => [
    [box([3.2, 0.4], 3.0, 0.6)],
    [note([3.2, -0.4], 'same box', 15)],
    [note([3.2, -1.0], 'a → b → c → a', 14)],
    [note([3.2, -1.6], EXS[i.ex]!.cyc ? 'order: cyclic' : 'order: reversed', 14)],
  ],
  misconceptions: [
    { test: (p, i) => p === -(EXS[i.ex]!.cyc ? 1 : -1) * tpV(i), hint: (i) => [note([3.2, -1.9], EXS[i.ex]!.cyc ? 'cyclic: same sign' : 'reversed: sign flips', 14)] },
  ],
});

// ═════════════════════════ rigid.rotation-eigen ═════════════════════════
// 1. ω̂ applied twice: the axis goes to 0, a vector in the plane ⟂ ω turns a half turn (−v): ω̂ acts like i.
interface HtI { ax: 0 | 1 | 2; v: V3; onAxis: boolean }
const E3: V3[] = [[1, 0, 0], [0, 1, 0], [0, 0, 1]];
const htW = (i: HtI) => E3[i.ax]!;
const htT = (i: HtI): V3 => (i.onAxis ? [0, 0, 0] : cl3(sc3(i.v, -1)));
const hatTwice = defineProbe<HtI, V3>({
  id: 'rigid.rotation-eigen/hat-twice', concept: 'rigid.rotation-eigen', pattern: 'place-point', prompt: 'Place the tip of ω̂(ω̂v).', difficulty: 3,
  generate: (r) => {
    const ax = r.int(0, 2) as 0 | 1 | 2, onAxis = r() < 0.3;
    if (onAxis) return { ax, v: sc3(E3[ax]!, r.pick([1, 1.5])), onAxis };
    const [a, b] = r.pick([[1, 0], [0, 1], [1, 1], [-1, 1], [1.5, 0], [0, -1], [1, -1]] as const);
    const o = [0, 1, 2].filter((k) => k !== ax), v: number[] = [0, 0, 0];
    v[o[0]!] = a; v[o[1]!] = b;
    return { ax, v: cl3(v), onAxis };
  },
  scene: (i) => scene3([
    { k: 'frame3', g: I4, len: 0.6, role: 'fixed' },
    { k: 'plane3', point: [0, 0, 0], normal: htW(i), size: 3.4, role: 'fixed' },
    arr3([0, 0, 0], sc3(htW(i), 1.6), 'accent', 'ω', 4), arr3([0, 0, 0], i.v, 'given', 'v', 4),
    t3([-1.8, 1.8, 2.4], 'ω̂v = ω × v', 'fixed'), t3([-1.8, 1.8, 2.0], 'ω̂(ω̂v) = ?', 'accent', 15),
  ], cam(6.5, [0, 0, 0.3])),
  widget: () => ({ k: 'point3', start: [1.4, 1.4, 1.6], snap: 0.05 }),
  truth: htT,
  tolerance: 0.2,
  reveal: (i) => [arr3([0, 0, 0], cl3(cross(htW(i), i.v)), 'truth', 'ω̂v', 3), { k: 'point3', at: htT(i), role: 'truth', size: 0.09 },
    ...(i.onAxis ? [] : [arr3([0, 0, 0], htT(i), 'truth', '−v', 4)]), t3([-1.8, 1.8, 1.6], i.onAxis ? 'λ = 0' : 'λ² = −1: λ = ±i', 'truth')],
  hints: (i) => {
    const wv = cl3(cross(htW(i), i.v));
    return [
      [ring3(i.v, 0.22)],
      [note3([-1.8, 1.8, 1.6], i.onAxis ? 'ω × ω = ?' : 'ω × v: quarter turn')],
      [i.onAxis ? ring3([0, 0, 0], 0.25) : { k: 'path3', pts: xsOf(0, PI / 2, 10).map((t) => add3(sc3(i.v, Math.cos(t)), sc3(wv, Math.sin(t)))), role: 'hint', width: 3 }],
      [i.onAxis ? note3([-1.8, 1.8, 1.2], 'then ω̂0 = 0') : arr3([0, 0, 0], wv, 'hint', 'ω̂v', 3), note3([-1.8, 1.8, 0.8], 'apply it twice')],
    ];
  },
  misconceptions: [
    { test: (p, i) => near3(p, i.v, 0.2), hint: (i) => [note3([-1.8, 1.8, 0.4], i.onAxis ? 'ω̂ sends ω to 0' : 'two quarter turns: −v')] },
    { test: (p, i) => !i.onAxis && near3(p, cross(htW(i), i.v), 0.2), hint: () => [note3([-1.8, 1.8, 0.4], 'apply ω̂ twice')] },
  ],
});

// 2. Which dot set are the eigenvalues — of ω̂, or of R = e^(ω̂θ)?
type EsK = 'hat' | 'oneI' | 'real' | 'rot';
interface EsI { mode: 'hat' | 'R'; th: number; order: EsK[] }
const KE = 1.3;
const esPts = (k: EsK, th: number): V2[] => {
  const c = (r: number, a: number): V2 => P(a * DEG, KE * r);
  switch (k) {
    case 'hat': return [[0, 0], c(1, 90), c(1, -90)];
    case 'oneI': return [c(1, 0), c(1, 90), c(1, -90)];
    case 'real': return [[0, 0], c(1, 0), c(1, 180)];
    case 'rot': return [c(1, 0), c(1, th), c(1, -th)];
  }
};
const planeEls = (o: P2, role: Role = 'fixed'): El2[] => [seg(add(o, [-2.0, 0]), add(o, [2.0, 0]), role, 1.2), seg(add(o, [0, -2.0]), add(o, [0, 2.0]), role, 1.2), circ(o, KE, role, true, false, 1.2)];
const hatEigenSet = defineProbe<EsI, number>({
  id: 'rigid.rotation-eigen/hat-eigen-set', concept: 'rigid.rotation-eigen', pattern: 'pick-picture', prompt: 'Which dots are the eigenvalues?', difficulty: 3,
  promptFor: (i) => (i.mode === 'hat' ? 'Which dots are the eigenvalues of ω̂?' : 'Which dots are the eigenvalues of R?'),
  generate: (r) => ({ mode: r.pick(['hat', 'R'] as const), th: r.pick([60, 120, 135, 45]), order: r.shuffle(['hat', 'oneI', 'real', 'rot'] as EsK[]) }),
  scene: (i) => scene2([-5.0, -2.4, 5.0, 2.4],
    arr([-3.2, -1.6], [-3.2, 1.8], 'accent', 3, 'ω'), arcEl([-3.2, 0.4], 0.8, -0.3 * PI, 1.1 * PI, 'given', 2), arr(P(1.05 * PI, 0.8, [-3.2, 0.4]), P(1.1 * PI, 0.8, [-3.2, 0.4]), 'given', 2.5),
    txt([-3.2, -2.05], `θ = ${i.th}°`, 'given', 15), txt([-0.6, 1.9], i.mode === 'hat' ? 'ω̂ = hat of ω' : 'R = e^(ω̂θ)', 'accent', 18),
    ...planeEls([2.8, 0]), txt([4.7, -0.35], 'Re', 'fixed', 13), txt([3.15, 2.1], 'Im', 'fixed', 13)),
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => scene2([-2.2, -2.2, 2.2, 2.2], ...planeEls([0, 0]), ...esPts(k, i.th).map((p) => pt(p, 'given', 8)))) }),
  truth: (i) => i.order.indexOf(i.mode === 'hat' ? 'hat' : 'rot'),
  reveal: (i) => {
    const o: V2 = [2.8, 0], A = esPts('hat', i.th).map((p) => add(o, p)), B = esPts('rot', i.th).map((p) => add(o, p));
    return i.mode === 'hat'
      ? [...A.map((p) => pt(p, 'truth', 8)), ...A.map((p, k) => arr(p, B[k]!, 'truth', 1.5)), truthText([-0.6, -1.9], '0, ±i → 1, e^(±iθ)', 15)]
      : [...B.map((p) => pt(p, 'truth', 8)), truthText([-0.6, -1.9], '1, e^(±iθ)', 16)];
  },
  hints: (i) => i.mode === 'hat' ? [
    [ring([-3.2, 1.5], 0.45)],
    [note([-0.6, 1.0], 'ω̂ω = ω × ω = 0', 14)],
    [note([-0.6, 0.3], 'plane ⟂ ω: quarter turn', 14)],
    [note([-0.6, -0.4], 'quarter turn = × i', 14)],
  ] : [
    [ring([-3.2, 1.5], 0.45)],
    [note([-0.6, 1.0], 'Rω = ω', 14)],
    [note([-0.6, 0.3], 'plane ⟂ ω: turn θ', 14)],
    [note([-0.6, -0.4], 'turn θ = × e^(iθ)', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.mode === 'hat' && i.order[p] === 'rot', hint: () => [note([-0.6, -1.2], 'that is R, not ω̂', 14)] },
    { test: (p, i) => i.mode === 'R' && i.order[p] === 'hat', hint: () => [note([-0.6, -1.2], 'that is ω̂, not R', 14)] },
    { test: (p, i) => i.order[p] === 'real', hint: () => [note([-0.6, -1.2], 'a turn is not real', 14)] },
  ],
});

// ═════════════════════════ rigid.quaternion-compose ═════════════════════════
// 1. Count the operations: additions for products, and both counts for applying to a vector.
type CoM = 'matmat' | 'quatquat' | 'matvec' | 'quatvec';
type CoO = 'mult' | 'add';
interface CoI { mode: CoM; op: CoO }
const CO_T: Record<CoM, Record<CoO, number>> = { matmat: { mult: 27, add: 18 }, quatquat: { mult: 16, add: 12 }, matvec: { mult: 9, add: 6 }, quatvec: { mult: 24, add: 14 } };
const CO_CASES: CoI[] = [{ mode: 'matmat', op: 'add' }, { mode: 'quatquat', op: 'add' }, { mode: 'matvec', op: 'mult' }, { mode: 'matvec', op: 'add' }, { mode: 'quatvec', op: 'mult' }, { mode: 'quatvec', op: 'add' }];
const grid3 = (x: number, y: number, role: Role, s: string): El2[] => [seg([x, y + 0.4], [x, y - 1.6], role, 2), seg([x + 2.2, y + 0.4], [x + 2.2, y - 1.6], role, 2),
  ...[0, 1, 2].flatMap((r) => [0, 1, 2].map((c) => txt([x + 0.4 + c * 0.7, y - r * 0.6], `${s}${r + 1}${c + 1}`, role, 12)))];
const col3 = (x: number, y: number, role: Role, s: string): El2[] => [seg([x, y + 0.4], [x, y - 1.6], role, 2), seg([x + 0.8, y + 0.4], [x + 0.8, y - 1.6], role, 2),
  ...[0, 1, 2].map((r) => txt([x + 0.4, y - r * 0.6], `${s}${r + 1}`, role, 12))];
function coScene(i: CoI): El2[] {
  switch (i.mode) {
    case 'matmat': return [...grid3(0.4, 1.6, 'given', 'a'), txt([3.1, 1.0], '·', 'given', 28), ...grid3(3.6, 1.6, 'accent', 'b'), txt([7.2, 1.0], '= AB', 'given', 20)];
    case 'matvec': return [...grid3(1.0, 1.6, 'given', 'r'), txt([3.7, 1.0], '·', 'given', 28), ...col3(4.2, 1.6, 'accent', 'x'), txt([6.4, 1.0], '= Rx', 'given', 20)];
    case 'quatquat': return [txt([5.5, 1.9], 'qp = (q₀p₀ − q·p,', 'given', 17), txt([5.5, 1.0], 'q₀p + p₀q + q×p)', 'given', 17), txt([5.5, 0.2], 'q, p: 3 entries', 'fixed', 14)];
    case 'quatvec': return [txt([2.0, 1.9], '(q₀² − q·q)·x', 'given', 16), txt([4.1, 1.9], '+', 'given', 18), txt([6.4, 1.9], '(2q₀)·(q×x)', 'given', 16), txt([8.4, 1.9], '+', 'given', 18),
      txt([5.5, 1.0], '(2(x·q))·q', 'given', 16), txt([5.5, 0.2], 'q, x: 3 entries', 'fixed', 14)];
  }
}
const CO_H: Record<CoM, Record<CoO, [string, string, string]>> = {
  matmat: { mult: ['', '', ''], add: ['entry = row · column', 'one entry: 2 adds', '9 entries'] },
  quatquat: { mult: ['', '', ''], add: ['q·p: 2, then −: 1', 'each vector entry: 3', '3 + 3·3'] },
  matvec: { mult: ['entry = row · x', 'one row: 3', '3 rows'], add: ['entry = row · x', 'one row: 2 adds', '3 rows'] },
  quatvec: { mult: ['q₀²: 1, q·q: 3, ·x: 3', 'q×x: 6, 2q₀: 1, ·: 3', 'x·q: 3, 2·: 1, ·q: 3'], add: ['q₀² − q·q: 3', 'q×x: 3, x·q: 2', 'two vector sums: 6'] },
};
const countOps = defineProbe<CoI, number>({
  id: 'rigid.quaternion-compose/count-ops', concept: 'rigid.quaternion-compose', pattern: 'count', prompt: 'How many operations does this take?', difficulty: 3,
  promptFor: (i) => (i.op === 'mult' ? 'How many multiplications does this need?' : 'How many additions does this need?'),
  generate: (r) => r.pick(CO_CASES),
  scene: (i) => scene2([-0.6, -3.0, 11.6, 2.8], ...coScene(i), txt([5.5, -1.0], i.op === 'mult' ? 'multiplications = ?' : 'additions = ?', 'accent', 20), txt([5.5, -1.8], '− counts as +', 'fixed', 14)),
  widget: () => ({ k: 'count', max: 30, start: 0 }),
  truth: (i) => CO_T[i.mode][i.op],
  reveal: (i) => [truthText([5.5, -2.6], `${CO_T[i.mode][i.op]} ${i.op === 'mult' ? '×' : '+'}`, 20)],
  hints: (i) => {
    const h = CO_H[i.mode][i.op];
    return [
      [box([5.5, 1.3], 10.6, 2.0)],
      [note([5.5, -2.0], h[0], 14)],
      [note([5.5, -2.45], h[1], 14)],
      [note([5.5, -2.9], h[2], 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => i.op === 'add' && p === CO_T[i.mode].mult, hint: () => [note([9.6, -1.0], 'adds: one fewer per sum', 14)] },
    { test: (p, i) => i.mode === 'matvec' && p === 3, hint: () => [note([9.6, -1.0], 'that is one row', 14)] },
    { test: (p, i) => i.mode === 'quatvec' && p === CO_T.matvec[i.op], hint: () => [note([9.6, -1.0], 'that is R·x', 14)] },
  ],
});

// 2. Which bar chart shows the true costs: quaternions cheaper to compose, dearer to apply?
type ChK = 'ok' | 'swapC' | 'swapA' | 'both';
interface ChI { op: CoO; order: ChK[] }
const chBars = (op: CoO, k: ChK): [number, number, number, number] => {
  const c: [number, number] = [CO_T.matmat[op], CO_T.quatquat[op]], a: [number, number] = [CO_T.matvec[op], CO_T.quatvec[op]];
  const C = k === 'swapC' || k === 'both' ? [c[1], c[0]] : c, A = k === 'swapA' || k === 'both' ? [a[1], a[0]] : a;
  return [C[0]!, C[1]!, A[0]!, A[1]!];
};
const chCard = (op: CoO, k: ChK): Scene2 => {
  const h = chBars(op, k), s = 2.6 / 27;
  return scene2([-0.4, -0.9, 5.4, 3.0], seg([0, 0], [5.0, 0], 'fixed', 1.5),
    ...h.map((v, j): El2 => ({ k: 'bar', x: [0.7, 1.5, 3.3, 4.1][j]!, h: v * s, w: 0.6, role: j % 2 ? 'accent' : 'given' })),
    txt([1.1, -0.45], 'compose', 'fixed', 13), txt([3.7, -0.45], 'apply', 'fixed', 13));
};
const cheaperWhere = defineProbe<ChI, number>({
  id: 'rigid.quaternion-compose/cheaper-where', concept: 'rigid.quaternion-compose', pattern: 'pick-picture', prompt: 'Which bars show the true costs?', difficulty: 3,
  generate: (r) => ({ op: r.pick(['mult', 'add'] as const), order: r.shuffle(['ok', 'swapC', 'swapA', 'both'] as ChK[]) }),
  scene: (i) => scene2([-4.6, -2.2, 4.6, 2.2],
    { k: 'bar', x: -3.6, h: 0.5, w: 0.5, y0: 1.2, role: 'given' }, txt([-2.1, 1.45], 'matrix R', 'given', 15),
    { k: 'bar', x: -3.6, h: 0.5, w: 0.5, y0: 0.4, role: 'accent' }, txt([-2.1, 0.65], 'quaternion Q', 'accent', 15),
    txt([2.0, 1.45], 'compose: two turns', 'fixed', 14), txt([2.0, 0.65], 'apply: turn x', 'fixed', 14),
    txt([0, -0.7], i.op === 'mult' ? 'bar: multiplications' : 'bar: additions', 'given', 16)),
  widget: (i) => ({ k: 'choice', options: i.order.map((k) => chCard(i.op, k)) }),
  truth: (i) => i.order.indexOf('ok'),
  reveal: (i) => { const h = chBars(i.op, 'ok'); return [truthText([0, -1.6], `${h[0]} vs ${h[1]} · ${h[2]} vs ${h[3]}`, 15)]; },
  hints: (i) => [
    [box([-2.6, 1.05], 3.6, 1.5)],
    [note([0, -1.2], `compose: ${CO_T.matmat[i.op]} vs ${CO_T.quatquat[i.op]}`, 14)],
    [note([0, -1.6], `R·x: ${CO_T.matvec[i.op]}`, 14)],
    [note([0, -2.0], 'Q x Q*: far more', 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.order[p] === 'swapA', hint: () => [note([2.6, -0.2], 'applying Q costs more', 14)] },
    { test: (p, i) => i.order[p] === 'swapC', hint: () => [note([2.6, -0.2], 'composing Q costs less', 14)] },
  ],
});

// ═════════════════════════ rigid.unit-quaternion ═════════════════════════
// In the (1, k) slice quaternions multiply like turns: lengths multiply, angles add — unit stays unit.
interface UqI { a: number; b: number; r1: number; r2: number }
const UK = 1.5;
const uqQ = ({ a, r1 }: UqI) => P(a * DEG, UK * r1);
const uqP = ({ b, r2 }: UqI) => P(b * DEG, UK * r2);
const uqT = (i: UqI): V2 => clV(P((i.a + i.b) * DEG, UK * i.r1 * i.r2));
const productStaysUnit = defineProbe<UqI, V2>({
  id: 'rigid.unit-quaternion/product-stays-unit', concept: 'rigid.unit-quaternion', pattern: 'place-point', prompt: 'Where does the product QP land?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const unit = r() < 0.7, i = { a: r.pick([30, 60, 90, 120, 150, -30, -60]), b: r.pick([30, 60, 90, -30, -60, -90, 120]), r1: unit ? 1 : r.pick([0.5, 1.5]), r2: unit ? 1 : r.pick([0.5, 1, 1.5]) };
      if (Math.abs(((i.a + i.b) % 360)) > 1e-9 && !near2(uqT(i), uqQ(i), 0.5) && !near2(uqT(i), uqP(i), 0.5)) return i;
    }
  },
  scene: (i) => scene2([-4.2, -4.2, 4.2, 4.2], { k: 'grid', step: 1, role: 'fixed' }, circ([0, 0], UK, 'fixed', true, false, 1.5),
    txt([3.6, -0.4], 'q₀', 'fixed', 15), txt([0.5, 3.8], 'k', 'fixed', 15),
    arr([0, 0], uqQ(i), 'given', 2.5), pt(uqQ(i), 'given', 8, 'Q'), arr([0, 0], uqP(i), 'accent', 2.5), pt(uqP(i), 'accent', 8, 'P'),
    txt([-2.8, 3.7], `|Q| = ${n(i.r1)}, ${i.a}°`, 'given', 15), txt([-2.8, 3.1], `|P| = ${n(i.r2)}, ${i.b}°`, 'accent', 15), txt([-2.8, -3.7], 'dashed: |q| = 1', 'fixed', 13)),
  widget: () => ({ k: 'point', start: [3.2, -3.2], snap: 0.1 }),
  truth: uqT,
  tolerance: 0.2,
  reveal: (i) => [circ([0, 0], UK * i.r1 * i.r2, 'truth', true, false, 2), truthArrow([0, 0], uqT(i)), truthPoint(uqT(i), 'QP'), truthText([2.4, 3.7], `|QP| = ${n(i.r1 * i.r2)}`, 15)],
  hints: (i) => [
    [ring([0, 0], UK)],
    [note([2.4, 3.7], 'lengths multiply', 14)],
    [note([2.4, 3.1], 'angles add', 14)],
    [mark([UK, 0], 'identity'), note([2.4, 2.5], `${i.a}° + ${i.b}°`, 14)],
  ],
  misconceptions: [
    { test: (p, i) => i.r1 * i.r2 !== i.r1 + i.r2 && near2(p, P((i.a + i.b) * DEG, UK * (i.r1 + i.r2)), 0.25), hint: () => [note([0, -3.1], 'multiply, not add', 14)] },
    { test: (p, i) => near2(p, P((i.a - i.b) * DEG, UK * i.r1 * i.r2), 0.25) || near2(p, P((i.b - i.a) * DEG, UK * i.r1 * i.r2), 0.25), hint: () => [note([0, -3.1], 'angles add', 14)] },
    { test: (p, i) => i.r1 * i.r2 !== 1 && near2(p, P((i.a + i.b) * DEG, UK), 0.25), hint: () => [note([0, -3.1], 'lengths multiply', 14)] },
  ],
});

// ═════════════════════════ rigid.cayley ═════════════════════════
// a = s·(axis): R_a turns by θ = 2 tan⁻¹ s, so an entry of R_a runs like cos θ or ± sin θ.
type CeF = 'cos' | 'sin' | 'msin';
const CE: { ax: string; ij: string; f: CeF }[] = [
  { ax: 'x', ij: '22', f: 'cos' }, { ax: 'x', ij: '32', f: 'sin' }, { ax: 'x', ij: '23', f: 'msin' },
  { ax: 'y', ij: '11', f: 'cos' }, { ax: 'y', ij: '13', f: 'sin' }, { ax: 'y', ij: '31', f: 'msin' },
  { ax: 'z', ij: '11', f: 'cos' }, { ax: 'z', ij: '21', f: 'sin' }, { ax: 'z', ij: '12', f: 'msin' },
];
interface CeI { k: number }
const ceFn = (f: CeF) => (s: number) => { const th = 2 * Math.atan(s); return f === 'cos' ? Math.cos(th) : f === 'sin' ? Math.sin(th) : -Math.sin(th); };
const CE_S = 25;
const ceTruth = (f: CeF) => xsOf(0, 4, CE_S).map((s) => cl(ceFn(f)(s)));
const aOf = (ax: string) => (ax === 'x' ? '(s, 0, 0)' : ax === 'y' ? '(0, s, 0)' : '(0, 0, s)');
const entrySketch = defineProbe<CeI, number[]>({
  id: 'rigid.cayley/entry-sketch', concept: 'rigid.cayley', pattern: 'sketch-curve', prompt: 'Sketch this entry of R_a as s grows.', difficulty: 3,
  generate: (r) => ({ k: r.int(0, CE.length - 1) }),
  scene: ({ k }) => scene2([-0.7, -1.7, 4.6, 1.9],
    arr([0, 0], [4.3, 0], 'fixed', 1.5), arr([0, -1.4], [0, 1.5], 'fixed', 1.5), txt([4.3, -0.2], 's', 'fixed', 14),
    ...[1, 2, 3, 4].map((x) => txt([x, -0.2], String(x), 'fixed', 12)), txt([-0.3, 1], '1', 'fixed', 12), txt([-0.35, -1], '−1', 'fixed', 12),
    seg([0, 1], [4.1, 1], 'fixed', 1, true), seg([0, -1], [4.1, -1], 'fixed', 1, true),
    txt([2.6, 1.6], `a = ${aOf(CE[k]!.ax)}`, 'given', 16), txt([0.9, 1.6], `R_{${CE[k]!.ij}}`, 'accent', 17)),
  widget: () => ({ k: 'sketch', from: 0, to: 4, samples: CE_S, yMin: -1.3, yMax: 1.3 }),
  truth: ({ k }) => ceTruth(CE[k]!.f),
  reveal: ({ k }) => [curveEl(ceFn(CE[k]!.f), 0, 4, 'truth', 3), truthPoint([1, ceFn(CE[k]!.f)(1)], 'θ = 90°'), truthText([2.6, -1.45], CE[k]!.f === 'cos' ? '(1 − s²)/(1 + s²)' : CE[k]!.f === 'sin' ? '2s/(1 + s²)' : '−2s/(1 + s²)', 15)],
  hints: ({ k }) => {
    const f = ceFn(CE[k]!.f);
    return [
      [ring([0, f(0)], 0.18), note([0.9, f(0) === 1 ? 0.6 : 0.4], 's = 0: R = I', 13)],
      [note([2.6, 1.15], 's = tan(θ/2)', 14)],
      [mark([1, f(1)], 'θ = 90°')],
      [seg([2.5, f(1e6)], [4.1, f(1e6)], 'hint', 2.5, true), note([3.2, f(1e6) === 1 ? 0.75 : f(1e6) === -1 ? -0.75 : 0.25], 'θ → 180°', 13)],
    ];
  },
  misconceptions: [
    { test: (p, { k }) => CE[k]!.f !== 'cos' && rms(p, ceTruth('cos')) < 0.31, hint: () => [note([2.6, -1.0], 'off-diagonal: sin θ', 14)] },
    { test: (p, { k }) => CE[k]!.f === 'cos' && (rms(p, ceTruth('sin')) < 0.31 || rms(p, ceTruth('msin')) < 0.31), hint: () => [note([2.6, -1.0], 'diagonal: cos θ', 14)] },
    { test: (p, { k }) => CE[k]!.f !== 'cos' && rms(p, ceTruth(CE[k]!.f === 'sin' ? 'msin' : 'sin')) < 0.31, hint: () => [note([2.6, -1.0], 'check the sign', 14)] },
  ],
});

// ═════════════════════════ jacobian.tool-acceleration ═════════════════════════
// 1. Both joints spin at steady rates: the tip still accelerates, −θ̇₁²e − (θ̇₁+θ̇₂)²d.
interface TaI { t1: number; t2: number; w1: number; w2: number }
const TA_L1 = 1.5, TA_L2 = 1.0, TA_V = [-3.8, -3.8, 3.8, 3.8] as const;
const taE = ({ t1 }: TaI) => P(t1 * DEG, TA_L1);
const taD = ({ t1, t2 }: TaI) => P((t1 + t2) * DEG, TA_L2);
const taTip = (i: TaI) => add(taE(i), taD(i));
const taAcc = (i: TaI, a1 = i.w1 ** 2, a2 = (i.w1 + i.w2) ** 2): V2 => add(scale(taE(i), -a1), scale(taD(i), -a2));
const taT = (i: TaI) => clV(add(taTip(i), taAcc(i)));
const tipAccel = defineProbe<TaI, V2>({
  id: 'jacobian.tool-acceleration/tip-accel', concept: 'jacobian.tool-acceleration', pattern: 'place-vector', prompt: 'Draw the tip’s acceleration.', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const i = { t1: r.pick([0, 30, 60, 90, 120, 150, 180, 210, 240, 270, 300, 330]), t2: r.pick([-120, -90, -60, 60, 90, 120]), w1: r.pick([-1, -0.5, 0.5, 1]), w2: r.pick([-1, -0.5, 0, 0.5, 1]) };
      const w12 = i.w1 + i.w2, t = taT(i), tip = taTip(i);
      if (Math.abs(w12) < 0.4 || !inView(t, TA_V, 0.3) || norm2(taAcc(i)) < 0.8) continue;
      const alts = [tip, add(tip, taAcc(i, 0)), add(tip, taAcc(i, i.w1 ** 2, i.w2 ** 2)), sub(tip, taAcc(i))];
      if (alts.every((a) => !near2(a, t, 0.5))) return i;
    }
  },
  scene: (i) => {
    const e = taE(i), tip = taTip(i);
    return scene2(TA_V, { k: 'grid', step: 1, role: 'fixed' },
      { k: 'arm', pts: [[0, 0], e, tip], role: 'given', width: 6 }, pt(tip, 'given', 7),
      ...spin2([0, 0], i.w1, 0.45, 'accent'), ...(i.w2 !== 0 ? spin2(e, i.w2, 0.35, 'accent') : []),
      txt([-2.4, 3.4], `θ̇₁ = ${n(i.w1)}, θ̇₂ = ${n(i.w2)}`, 'accent', 15), txt([2.4, 3.4], 'steady rates', 'fixed', 14),
      txt([-2.6, -3.4], `l₁ = ${TA_L1}, l₂ = ${TA_L2}`, 'fixed', 14));
  },
  widget: (i) => ({ k: 'vector', from: taTip(i), snap: 0.1 }),
  truth: taT,
  tolerance: 0.3,
  reveal: (i) => {
    const tip = taTip(i), m = add(tip, scale(taE(i), -(i.w1 ** 2)));
    return [truthArrow(tip, m, '−θ̇₁²e'), truthArrow(m, taT(i), '−(θ̇₁+θ̇₂)²d'), truthArrow(tip, taT(i))];
  },
  hints: (i) => {
    const tip = taTip(i), m = add(tip, scale(taE(i), -(i.w1 ** 2)));
    return [
      [ring(tip, 0.4)],
      [note([2.4, 2.8], 'turns pull inward', 14)],
      [arr(tip, m, 'hint', 2.5, 'elbow circling')],
      [seg(m, add(m, scale(taD(i), -1.6)), 'hint', 2, true), note([2.4, -3.4], `(θ̇₁+θ̇₂)²·l₂ = ${n((i.w1 + i.w2) ** 2 * TA_L2)}`, 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => near2(p, taTip(i), 0.3), hint: () => [note([0, -2.8], 'steady rates still accelerate', 14)] },
    { test: (p, i) => near2(p, add(taTip(i), taAcc(i, 0)), 0.3), hint: () => [note([0, -2.8], 'the elbow circles too', 14)] },
    { test: (p, i) => i.w1 !== 0 && near2(p, add(taTip(i), taAcc(i, i.w1 ** 2, i.w2 ** 2)), 0.3), hint: () => [note([0, -2.8], 'link 2 turns at θ̇₁+θ̇₂', 14)] },
    { test: (p, i) => near2(p, sub(taTip(i), taAcc(i)), 0.3), hint: () => [note([0, -2.8], 'inward, not outward', 14)] },
  ],
});

// 2. The tool slides along a straight line at steady speed (ẍ = 0): the elbow rate still changes, θ̈ = −J⁻¹J̇θ̇.
interface LjI { y0: number; xs: number; xe: number; dir: 1 | -1; up: boolean }
const LJ_L = 1.6, LJ_T = 4, LJ_S = 33, LJ_X0 = 4.2, LJ_H = 1.9;
const ljPos = (i: LjI, t: number): V2 => { const a = i.dir > 0 ? i.xs : i.xe, b = i.dir > 0 ? i.xe : i.xs; return [a + ((b - a) * t) / LJ_T, i.y0]; };
const ljQ = (i: LjI, t: number): [number, number] => { const p = ljPos(i, t), q = twoLinkIK(LJ_L, LJ_L, p[0], p[1], i.up); return q ?? [0, 0]; };
const ljRaw = (i: LjI) => xsOf(0, LJ_T, LJ_S).map((t) => { const h = 1e-4; return (ljQ(i, Math.min(LJ_T, t + h))[1] - ljQ(i, Math.max(0, t - h))[1]) / ((Math.min(LJ_T, t + h) - Math.max(0, t - h))); });
const ljK = (i: LjI) => LJ_H / Math.max(...ljRaw(i).map(Math.abs));
const ljTruth = (i: LjI) => ljRaw(i).map((v) => cl(v * ljK(i)));
const ljTstar = (i: LjI) => { const a = i.dir > 0 ? i.xs : i.xe, b = i.dir > 0 ? i.xe : i.xs; return (LJ_T * (0 - a)) / (b - a); };
const lineJointRates = defineProbe<LjI, number[]>({
  id: 'jacobian.tool-acceleration/line-joint-rates', concept: 'jacobian.tool-acceleration', pattern: 'sketch-curve', prompt: 'Sketch the elbow rate θ̇₂ over time.', difficulty: 4,
  generate: (r) => ({ y0: r.pick([0.7, 0.9, 1.1]), xs: r.pick([-2.4, -1.8]), xe: r.pick([1.6, 2.2]), dir: r.pick([1, -1] as const), up: r() < 0.5 }),
  scene: (i) => {
    const p0 = ljPos(i, 0), q = ljQ(i, 0), e = P(q[0], LJ_L), p1 = ljPos(i, LJ_T);
    return scene2([-3.4, -2.4, 8.8, 3.6],
      seg([i.xs - 0.2, i.y0], [i.xe + 0.2, i.y0], 'fixed', 1.5, true), arr(p0, add(p0, [i.dir * 0.9, 0]), 'accent', 3), pt(p1, 'fixed', 5),
      { k: 'arm', pts: [[0, 0], e, p0], role: 'given', width: 5 }, txt([0, 3.1], 'steady speed', 'accent', 15),
      arr([LJ_X0, 0], [LJ_X0 + LJ_T + 0.4, 0], 'fixed', 1.5), arr([LJ_X0, -2.2], [LJ_X0, 2.4], 'fixed', 1.5),
      txt([LJ_X0 + LJ_T + 0.3, -0.35], 't', 'fixed', 14), txt([LJ_X0 + 0.55, 2.4], 'θ̇₂', 'fixed', 15), txt([LJ_X0 + 2.8, 3.1], 'θ̇₁ θ̇₂: joint rates', 'fixed', 13),
      seg([LJ_X0, LJ_H], [LJ_X0 + LJ_T, LJ_H], 'fixed', 1, true), seg([LJ_X0, -LJ_H], [LJ_X0 + LJ_T, -LJ_H], 'fixed', 1, true), txt([LJ_X0 + LJ_T + 0.1, LJ_H + 0.25], 'fastest', 'fixed', 12),
      pt([LJ_X0, ljTruth(i)[0]!], 'accent', 7), txt([LJ_X0 - 0.5, ljTruth(i)[0]! + 0.3], 'start', 'accent', 13));
  },
  widget: () => ({ k: 'sketch', from: LJ_X0, to: LJ_X0 + LJ_T, samples: LJ_S, yMin: -2.2, yMax: 2.2 }),
  truth: ljTruth,
  reveal: (i) => {
    const ys = ljTruth(i), xs = xsOf(LJ_X0, LJ_X0 + LJ_T, LJ_S);
    return [poly(xs.map((x, k) => [x, ys[k]!]), 'truth', 3), ...[0.5, 1].map((f) => { const p = ljPos(i, f * LJ_T), q = ljQ(i, f * LJ_T); return { k: 'arm', pts: [[0, 0], P(q[0], LJ_L), p], role: 'truth', width: 3, opacity: 0.5 } as El2; }),
      truthText([LJ_X0 + 2, -2.0], 'ẍ = 0, θ̈ ≠ 0', 15)];
  },
  hints: (i) => {
    const ts = ljTstar(i), ys = ljTruth(i);
    return [
      [ring([0, i.y0], 0.35)],
      [note([0.4, -1.0], 'closest: most folded', 14)],
      [mark([LJ_X0 + ts, 0], 'fold stops')],
      [mark([LJ_X0 + LJ_T, ys[LJ_S - 1]!], 'end')],
    ];
  },
  misconceptions: [
    { test: (p, i) => { const ys = ljTruth(i), m = ys.reduce((a, b) => a + b, 0) / ys.length; return rms(p, ys.map(() => m)) < 0.53 || rms(p, ys.map(() => 0)) < 0.53; }, hint: () => [note([LJ_X0 + 2, -1.6], 'straight tool, changing joint rates', 14)] },
    { test: (p, i) => rms(p, ljTruth(i).map((y) => -y)) < 0.53, hint: () => [note([LJ_X0 + 2, -1.6], 'which way does it fold?', 14)] },
  ],
});

// ═════════════════════════ nonholonomic: two fields ═════════════════════════
type F2 = (p: V2) => V2;
const flowEnd = (F: F2, p0: V2, T: number, N = 80): V2 => {
  let x = [p0[0], p0[1]]; const h = T / N;
  for (let k = 0; k < N; k++) x = rk4((_t, y) => { const d = F([y[0]!, y[1]!]); return [d[0], d[1]]; }, 0, x, h);
  return clV(x);
};
const flowPath = (F: F2, p0: V2, T: number, N = 30): V2[] => {
  const out: V2[] = [p0]; let x = [p0[0], p0[1]]; const h = T / N;
  for (let k = 0; k < N; k++) { x = rk4((_t, y) => { const d = F([y[0]!, y[1]!]); return [d[0], d[1]]; }, 0, x, h); out.push([x[0]!, x[1]!]); }
  return out;
};
function quiver(F: F2, role: Role, L = 0.38, maxMag = 1.5, step = 1, off = 0.5, box4: readonly number[] = [-4, -4, 4, 4]): El2[] {
  const out: El2[] = [];
  for (let x = box4[0]! + off; x <= box4[2]! + 1e-9; x += step) for (let y = box4[1]! + off; y <= box4[3]! + 1e-9; y += step) {
    const d = F([x, y]), m = norm2(d);
    if (!(m > 1e-9)) { out.push(pt([x, y], role, 2.5)); continue; }
    const s = (L * Math.min(1, m / maxMag)) / m;
    out.push(arr([x, y], [x + d[0] * s, y + d[1] * s], role, 1.6));
  }
  return out;
}
const fieldEl = (f: F2, role: Role = 'fixed'): El2 => ({ k: 'field', f, role, step: 1, scale: 0.35, opacity: 0.6, region: [-4.5, -4.5, 4.5, 4.5] } as El2);

// ═════════════════════════ nonholonomic.bracket-loop-net-motion ═════════════════════════
// Leg 1 moves q₀ to q₁ = q₀ + εg₁; g₂ there differs by ε(∂g₂/∂q)g₁.
const GS_G1: { t: string; v: V2 }[] = [{ t: 'g₁ = (1, 0)', v: [1, 0] }, { t: 'g₁ = (0, 1)', v: [0, 1] }, { t: 'g₁ = (1, 1)', v: [1, 1] }];
const GS_G2: { t: string; A: [[number, number], [number, number]] }[] = [
  { t: 'g₂ = (0, x)', A: [[0, 0], [1, 0]] }, { t: 'g₂ = (0, 2x)', A: [[0, 0], [2, 0]] }, { t: 'g₂ = (−y, x)', A: [[0, -1], [1, 0]] },
  { t: 'g₂ = (y, 0)', A: [[0, 1], [0, 0]] }, { t: 'g₂ = (x, y)', A: [[1, 0], [0, 1]] }, { t: 'g₂ = (0, −x/2)', A: [[0, 0], [-0.5, 0]] },
];
interface GsI { a: number; b: number; q0: V2; eps: number }
const mv2 = (A: [[number, number], [number, number]], v: P2): V2 => [A[0][0] * v[0]! + A[0][1] * v[1]!, A[1][0] * v[0]! + A[1][1] * v[1]!];
const gsG2 = (i: GsI): F2 => (p) => mv2(GS_G2[i.b]!.A, p);
const gsQ1 = (i: GsI): V2 => clV(add(i.q0, scale(GS_G1[i.a]!.v, i.eps)));
const gsD = (i: GsI): V2 => clV(sub(gsG2(i)(gsQ1(i)), gsG2(i)(i.q0)));
const gsT = (i: GsI): V2 => clV(add(gsQ1(i), gsD(i)));
const GS_V = [-8.6, -4.5, 4.5, 4.5] as const;
const g2Shift = defineProbe<GsI, V2>({
  id: 'nonholonomic.bracket-loop-net-motion/g2-shift', concept: 'nonholonomic.bracket-loop-net-motion', pattern: 'place-vector', prompt: 'How did g₂ change along leg 1?', difficulty: 4,
  generate: (r) => {
    for (;;) {
      const i: GsI = { a: r.int(0, 2), b: r.int(0, 5), q0: [r.int(-2, 1), r.int(-2, 1)], eps: r.pick([1, 1.5]) };
      const d = gsD(i), q1 = gsQ1(i), g0 = gsG2(i)(i.q0), g1 = gsG2(i)(q1);
      if (norm2(d) < 0.5 || norm2(d) > 3 || norm2(g0) > 3.2 || norm2(g1) > 3.2) continue;
      if (!inView(q1, [-4.2, -4.2, 4.2, 4.2]) || !inView(gsT(i), [-4.4, -4.4, 4.4, 4.4], 0) || near2(add(q1, g1), gsT(i), 0.5)) continue;
      return i;
    }
  },
  scene: (i) => scene2(GS_V, { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    fieldEl(() => GS_G1[i.a]!.v), ...quiver(gsG2(i), 'accent'),
    arr(i.q0, gsQ1(i), 'given', 3), pt(i.q0, 'given', 8, 'q₀'), pt(gsQ1(i), 'given', 8, 'q₁'),
    txt([-6.6, 3.4], GS_G1[i.a]!.t, 'given', 17), txt([-6.6, 2.6], GS_G2[i.b]!.t, 'accent', 17), txt([-6.6, 1.7], `ε = ${n(i.eps)}`, 'given', 16),
    txt([-6.6, 0.8], 'leg 1: εg₁', 'given', 14)),
  widget: (i) => ({ k: 'vector', from: gsQ1(i), snap: 0.25 }),
  truth: gsT,
  tolerance: 0.2,
  reveal: (i) => {
    const q1 = gsQ1(i), g0 = gsG2(i)(i.q0), g1 = gsG2(i)(q1);
    return [arr(q1, add(q1, g0), 'fixed', 2, 'g₂(q₀)'), arr(q1, add(q1, g1), 'accent', 2, 'g₂(q₁)'), truthArrow(add(q1, g0), add(q1, g1)), truthArrow(q1, gsT(i), 'ε(∂g₂/∂q)g₁')];
  },
  hints: (i) => {
    const q1 = gsQ1(i), g0 = gsG2(i)(i.q0), g1 = gsG2(i)(q1), A = GS_G2[i.b]!.A;
    return [
      [ring(i.q0, 0.4), ring(q1, 0.4)],
      [arr(i.q0, add(i.q0, g0), 'hint', 2.5, 'g₂(q₀)'), arr(q1, add(q1, g1), 'hint', 2.5, 'g₂(q₁)')],
      [arr(q1, add(q1, g0), 'hint', 2, 'copy'), note([-6.6, -0.4], 'new minus old', 14)],
      [note([-6.6, -1.2], `∂g₂/∂q = [${A[0].map((x) => n(x)).join(' ')}; ${A[1].map((x) => n(x)).join(' ')}]`, 13), note([-6.6, -1.9], 'times εg₁', 14)],
    ];
  },
  misconceptions: [
    { test: (p, i) => near2(p, gsQ1(i), 0.25), hint: () => [note([-6.6, -2.8], 'g₂ differs at q₁', 14)] },
    { test: (p, i) => near2(p, add(gsQ1(i), gsG2(i)(gsQ1(i))), 0.25), hint: () => [note([-6.6, -2.8], 'the change, not the arrow', 14)] },
    { test: (p, i) => near2(p, sub(gsQ1(i), gsD(i)), 0.25), hint: () => [note([-6.6, -2.8], 'new minus old', 14)] },
  ],
});

// ═════════════════════════ nonholonomic.flows-dont-commute ═════════════════════════
// φ^{g_a}_{t_a} ∘ φ^{g_b}_{t_b}(q₀): the rightmost flow acts first.
const OSYS: { t1: string; t2: string; g1: F2; g2: F2 }[] = [
  { t1: 'g₁ = (1, 0)', t2: 'g₂ = (0, x)', g1: () => [1, 0], g2: ([x]) => [0, x] },
  { t1: 'g₁ = (1, 0)', t2: 'g₂ = (0, −x)', g1: () => [1, 0], g2: ([x]) => [0, -x] },
  { t1: 'g₁ = (y, 0)', t2: 'g₂ = (0, 1)', g1: ([, y]) => [y, 0], g2: () => [0, 1] },
  { t1: 'g₁ = (−1, 0)', t2: 'g₂ = (0, x)', g1: () => [-1, 0], g2: ([x]) => [0, x] },
];
const SUBN = (k: number) => (k === 1 ? '₁' : '₂');
interface RcI { sys: number; q0: V2; first: 1 | 2; ta: number; tb: number }
const rcG = (i: RcI, k: number): F2 => (k === 1 ? OSYS[i.sys]!.g1 : OSYS[i.sys]!.g2);
const rcA = (i: RcI) => (i.first === 1 ? 2 : 1);   // the left (outer) flow acts second
const rcMid = (i: RcI) => flowEnd(rcG(i, i.first), i.q0, i.tb);
const rcT = (i: RcI) => flowEnd(rcG(i, rcA(i)), rcMid(i), i.ta);
const rcWrong = (i: RcI) => flowEnd(rcG(i, i.first), flowEnd(rcG(i, rcA(i)), i.q0, i.ta), i.tb);
const readComposition = defineProbe<RcI, V2>({
  id: 'nonholonomic.flows-dont-commute/read-composition', concept: 'nonholonomic.flows-dont-commute', pattern: 'place-point', prompt: 'Where does this composition send q₀?', difficulty: 3,
  generate: (r) => {
    for (;;) {
      const i: RcI = { sys: r.int(0, OSYS.length - 1), q0: [r.int(-2, 1), r.int(-2, 1)], first: r.pick([1, 2] as const), ta: r.pick([1, 1.5, 2]), tb: r.pick([1, 1.5, 2]) };
      const t = rcT(i), w = rcWrong(i), m = rcMid(i);
      if (inView(t, [-4.4, -4.4, 4.4, 4.4], 0) && inView(m, [-4.4, -4.4, 4.4, 4.4], 0) && !near2(t, w, 0.6) && !near2(t, i.q0, 0.8) && !near2(t, m, 0.6)) return i;
    }
  },
  scene: (i) => scene2([-8.6, -4.5, 4.5, 4.5], { k: 'grid', step: 1, role: 'fixed', labels: 2 },
    fieldEl(OSYS[i.sys]!.g1), ...quiver(OSYS[i.sys]!.g2, 'accent'), pt(i.q0, 'given', 9, 'q₀'),
    txt([-6.6, 3.4], OSYS[i.sys]!.t1, 'given', 17), txt([-6.6, 2.6], OSYS[i.sys]!.t2, 'accent', 17),
    txt([-6.6, 1.3], `φ^{g${SUBN(rcA(i))}}_{${n(i.ta)}} ∘ φ^{g${SUBN(i.first)}}_{${n(i.tb)}}(q₀)`, 'given', 19)),
  widget: () => ({ k: 'point', start: [-3.5, 3.5], snap: 0.25 }),
  truth: rcT,
  tolerance: 0.25,
  reveal: (i) => {
    const m = rcMid(i), wm = flowEnd(rcG(i, rcA(i)), i.q0, i.ta);
    return [poly(flowPath(rcG(i, rcA(i)), i.q0, i.ta), 'fixed', 2, false, false, true), poly(flowPath(rcG(i, i.first), wm, i.tb), 'fixed', 2, false, false, true),
      poly(flowPath(rcG(i, i.first), i.q0, i.tb), 'truth', 3), poly(flowPath(rcG(i, rcA(i)), m, i.ta), 'truth', 3), truthPoint(rcT(i)), truthText([-6.6, -1.6], 'right one first', 15)];
  },
  hints: (i) => {
    const m = rcMid(i), half = flowPath(rcG(i, rcA(i)), m, i.ta / 2);
    return [
      [box([-5.8, 1.3], 1.5, 0.75)],
      [poly(flowPath(rcG(i, i.first), i.q0, i.tb), 'hint', 3), note([-6.6, 0.3], `g${SUBN(i.first)} for ${n(i.tb)} first`, 14)],
      [ring(m, 0.4)],
      [poly(half, 'hint', 3)],
    ];
  },
  misconceptions: [
    { test: (p, i) => near2(p, rcWrong(i), 0.3), hint: () => [note([-6.6, -2.6], 'rightmost acts first', 14)] },
    { test: (p, i) => near2(p, rcMid(i), 0.3), hint: () => [note([-6.6, -2.6], 'then the left flow', 14)] },
  ],
});

export const probes = [
  motorTorque, backlash, directDrive, whatDrivesIt, thirdTip, bodySide, fromMatrix, vbOverTurn,
  swapBase, setSwapped, hatTwice, hatEigenSet, countOps, cheaperWhere, productStaysUnit, entrySketch,
  tipAccel, lineJointRates, g2Shift, readComposition,
];
