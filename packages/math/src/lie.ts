// Rotations and rigid motions in the plane and in space.
// Conventions follow the book: twists are ξ = (v, ω) — linear part first — and
// exp/log are the closed-form Rodrigues/Chasles formulas.
import { cross, dot, norm, scale, add, sub, type Vec } from './vec.ts';
import { mul, mulV, transpose, identity, addM, scaleM, trace, type M, type Mat } from './mat.ts';

// ───────────── planar ─────────────
export const rot2 = (t: number): M => [[Math.cos(t), -Math.sin(t)], [Math.sin(t), Math.cos(t)]];
/** SE(2) element as a 3×3 homogeneous matrix from (θ, x, y). */
export const se2 = (t: number, x: number, y: number): M => [[Math.cos(t), -Math.sin(t), x], [Math.sin(t), Math.cos(t), y], [0, 0, 1]];
export const se2Params = (g: Mat): { t: number; x: number; y: number } => ({ t: Math.atan2(g[1]![0]!, g[0]![0]!), x: g[0]![2]!, y: g[1]![2]! });
export const se2Inv = (g: Mat): M => { const { t, x, y } = se2Params(g); const c = Math.cos(t), s = Math.sin(t); return se2(-t, -(c * x + s * y), s * x - c * y); };
export const apply2 = (g: Mat, p: Vec): [number, number] => [g[0]![0]! * p[0]! + g[0]![1]! * p[1]! + g[0]![2]!, g[1]![0]! * p[0]! + g[1]![1]! * p[1]! + g[1]![2]!];

// ───────────── SO(3) ─────────────
export const hat = (w: Vec): M => [[0, -w[2]!, w[1]!], [w[2]!, 0, -w[0]!], [-w[1]!, w[0]!, 0]];
export const vee = (W: Mat): [number, number, number] => [W[2]![1]!, W[0]![2]!, W[1]![0]!];
export const rotX = (a: number): M => [[1, 0, 0], [0, Math.cos(a), -Math.sin(a)], [0, Math.sin(a), Math.cos(a)]];
export const rotY = (a: number): M => [[Math.cos(a), 0, Math.sin(a)], [0, 1, 0], [-Math.sin(a), 0, Math.cos(a)]];
export const rotZ = (a: number): M => [[Math.cos(a), -Math.sin(a), 0], [Math.sin(a), Math.cos(a), 0], [0, 0, 1]];

/** Rodrigues: e^{ŵθ} for unit ω and angle θ (or any rotation vector r = ωθ when θ is omitted). */
export function expSO3(w: Vec, theta?: number): M {
  let axis = w, th = theta;
  if (th === undefined) { th = norm(w); if (th < 1e-12) return identity(3); axis = scale(w, 1 / th); }
  const W = hat(axis), W2 = mul(W, W);
  return addM(addM(identity(3), scaleM(W, Math.sin(th))), scaleM(W2, 1 - Math.cos(th)));
}

/** Rotation angle in [0, π] from the trace. */
export const rotationAngle = (R: Mat): number => Math.acos(Math.max(-1, Math.min(1, (trace(R) - 1) / 2)));

/** Log map: axis ω (unit) and angle θ ∈ [0, π] with R = e^{ŵθ}. θ = 0 gives ω = 0. */
export function logSO3(R: Mat): { w: [number, number, number]; theta: number } {
  const th = rotationAngle(R);
  if (th < 1e-9) return { w: [0, 0, 0], theta: 0 };
  if (Math.PI - th < 1e-6) {
    let i = 0;
    if (R[1]![1]! > R[i]![i]!) i = 1;
    if (R[2]![2]! > R[i]![i]!) i = 2;
    const w = [0, 0, 0];
    w[i] = Math.sqrt(Math.max(0, (R[i]![i]! + 1) / 2));
    for (let j = 0; j < 3; j++) if (j !== i) w[j] = R[i]![j]! / (2 * w[i]!);
    const n = norm(w);
    return { w: [w[0]! / n, w[1]! / n, w[2]! / n], theta: th };
  }
  const s = 2 * Math.sin(th);
  return { w: [(R[2]![1]! - R[1]![2]!) / s, (R[0]![2]! - R[2]![0]!) / s, (R[1]![0]! - R[0]![1]!) / s], theta: th };
}

/** ZYZ Euler angles (α, β, γ): R = Rz(α) Ry(β) Rz(γ). Singular when β = 0 or π. */
export const eulerZYZ = (a: number, b: number, g: number): M => mul(mul(rotZ(a), rotY(b)), rotZ(g));
export function eulerZYZFromR(R: Mat): [number, number, number] {
  const b = Math.atan2(Math.hypot(R[0]![2]!, R[1]![2]!), R[2]![2]!);
  if (Math.abs(Math.sin(b)) < 1e-9) return [0, b, Math.atan2(R[1]![0]!, R[0]![0]!) * (Math.cos(b) > 0 ? 1 : -1)];
  return [Math.atan2(R[1]![2]!, R[0]![2]!), b, Math.atan2(R[2]![1]!, -R[2]![0]!)];
}
/** ZYX (yaw–pitch–roll): R = Rz(yaw) Ry(pitch) Rx(roll). Singular at pitch = ±π/2. */
export const eulerZYX = (yaw: number, pitch: number, roll: number): M => mul(mul(rotZ(yaw), rotY(pitch)), rotX(roll));

// ───────────── quaternions Q = (q0, q⃗) ─────────────
export type Quat = readonly [number, number, number, number];
export const qmul = (a: Quat, b: Quat): Quat => [
  a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
  a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
  a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
  a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
];
export const qconj = (q: Quat): Quat => [q[0], -q[1], -q[2], -q[3]];
export const qFromAxisAngle = (w: Vec, th: number): Quat => { const n = norm(w) || 1, s = Math.sin(th / 2) / n; return [Math.cos(th / 2), w[0]! * s, w[1]! * s, w[2]! * s]; };
export function qToR(q: Quat): M {
  const n = Math.hypot(...q), [w, x, y, z] = q.map((v) => v / n) as unknown as Quat;
  return [
    [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
    [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
    [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
  ];
}
export const qRotate = (q: Quat, p: Vec): [number, number, number] => { const r = qmul(qmul(q, [0, p[0]!, p[1]!, p[2]!]), qconj(q)); return [r[1], r[2], r[3]]; };

// ───────────── SE(3) as 4×4 homogeneous matrices ─────────────
export const homog = (R: Mat, p: Vec): M => [[...R[0]!, p[0]!], [...R[1]!, p[1]!], [...R[2]!, p[2]!], [0, 0, 0, 1]];
export const rotOf = (g: Mat): M => g.slice(0, 3).map((r) => r.slice(0, 3));
export const transOf = (g: Mat): [number, number, number] => [g[0]![3]!, g[1]![3]!, g[2]![3]!];
export function invSE3(g: Mat): M { const Rt = transpose(rotOf(g)); return homog(Rt, scale(mulV(Rt, transOf(g)), -1)); }
export const applySE3 = (g: Mat, p: Vec): [number, number, number] => add(mulV(rotOf(g), p), transOf(g)) as [number, number, number];
/** A vector (difference of points) is moved by the rotation only. */
export const applySE3Vec = (g: Mat, v: Vec): [number, number, number] => mulV(rotOf(g), v) as [number, number, number];

/** Twist ξ = (v, ω) as a 6-vector; ξ̂ as a 4×4. */
export type Twist = readonly [number, number, number, number, number, number];
export const twistHat = (xi: Twist): M => { const W = hat([xi[3], xi[4], xi[5]]); return [[...W[0]!, xi[0]], [...W[1]!, xi[1]], [...W[2]!, xi[2]], [0, 0, 0, 0]]; };
/** Twist of a revolute joint with unit axis ω through point q: ξ = (−ω × q, ω). */
export const revoluteTwist = (w: Vec, q: Vec): Twist => { const v = scale(cross(w, q), -1); return [v[0]!, v[1]!, v[2]!, w[0]!, w[1]!, w[2]!]; };
/** Twist of a prismatic joint along unit v: ξ = (v, 0). */
export const prismaticTwist = (v: Vec): Twist => [v[0]!, v[1]!, v[2]!, 0, 0, 0];
/** Screw twist: axis ω through q with pitch h: ξ = (−ω × q + hω, ω). */
export const screwTwist = (w: Vec, q: Vec, h: number): Twist => { const v = add(scale(cross(w, q), -1), scale(w, h)); return [v[0]!, v[1]!, v[2]!, w[0]!, w[1]!, w[2]!]; };

/** e^{ξ̂θ} (book Eq 2.36): pure translation when ω = 0. */
export function expTwist(xi: Twist, theta: number): M {
  const v: Vec = [xi[0], xi[1], xi[2]], w: Vec = [xi[3], xi[4], xi[5]];
  const wn = norm(w);
  if (wn < 1e-12) return homog(identity(3), scale(v, theta));
  // normalize so ‖ω‖ = 1 (scale θ accordingly)
  const wu = scale(w, 1 / wn), vu = scale(v, 1 / wn), th = theta * wn;
  const R = expSO3(wu, th);
  // p = (I − R)(ω × v) + ω ωᵀ v θ   (book Eq 2.36, ‖ω‖ = 1)
  const p = add(mulV(sub3(identity(3), R), cross(wu, vu)), scale(wu, dot(wu, vu) * th));
  return homog(R, p);
}
const sub3 = (A: Mat, B: Mat): M => A.map((r, i) => r.map((x, j) => x - B[i]![j]!));

/** Log map of SE(3): unit twist ξ (‖ω‖ = 1, or ‖v‖ = 1 for pure translation) and θ with g = e^{ξ̂θ}. */
export function logSE3(g: Mat): { xi: Twist; theta: number } {
  const R = rotOf(g), p = transOf(g);
  const { w, theta } = logSO3(R);
  if (theta < 1e-9) {
    const n = norm(p);
    return n < 1e-12 ? { xi: [0, 0, 0, 0, 0, 0], theta: 0 } : { xi: [p[0] / n, p[1] / n, p[2] / n, 0, 0, 0], theta: n };
  }
  // Solve p = (I − R)(ω × v) + ωωᵀ v θ for v.
  const A = addM(mul(sub3(identity(3), R), hat(w)), scaleM([[w[0] * w[0], w[0] * w[1], w[0] * w[2]], [w[1] * w[0], w[1] * w[1], w[1] * w[2]], [w[2] * w[0], w[2] * w[1], w[2] * w[2]]], theta));
  const v = solve3(A, p);
  return { xi: [v[0], v[1], v[2], w[0], w[1], w[2]], theta };
}
function solve3(A: Mat, b: Vec): [number, number, number] {
  const d = (m: Mat) => m[0]![0]! * (m[1]![1]! * m[2]![2]! - m[1]![2]! * m[2]![1]!) - m[0]![1]! * (m[1]![0]! * m[2]![2]! - m[1]![2]! * m[2]![0]!) + m[0]![2]! * (m[1]![0]! * m[2]![1]! - m[1]![1]! * m[2]![0]!);
  const D = d(A);
  const rep = (j: number) => A.map((r, i) => r.map((x, k) => (k === j ? b[i]! : x)));
  return [d(rep(0)) / D, d(rep(1)) / D, d(rep(2)) / D];
}

/** Screw parameters of a twist: pitch h, axis point q (closest to origin), magnitude M. */
export function screwOf(xi: Twist): { h: number; q: [number, number, number]; w: [number, number, number]; M: number } {
  const v: Vec = [xi[0], xi[1], xi[2]], w: Vec = [xi[3], xi[4], xi[5]];
  const wn = norm(w);
  if (wn < 1e-12) return { h: Infinity, q: [0, 0, 0], w: [0, 0, 0], M: norm(v) };
  const h = dot(w, v) / (wn * wn);
  const q = scale(cross(w, v), 1 / (wn * wn)) as [number, number, number];
  return { h, q, w: scale(w, 1 / wn) as [number, number, number], M: wn };
}

/** 6×6 adjoint Ad_g mapping twists (v, ω) between frames: [[R, p̂R], [0, R]]. */
export function adjoint(g: Mat): M {
  const R = rotOf(g), PR = mul(hat(transOf(g)), R), A: M = Array.from({ length: 6 }, () => new Array(6).fill(0));
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) { A[i]![j] = R[i]![j]!; A[i + 3]![j + 3] = R[i]![j]!; A[i]![j + 3] = PR[i]![j]!; }
  return A;
}
/** Wrench transformation (book Eq 2.66): F_c = Ad_{g_bc}ᵀ F_b. */
export const wrenchTransform = (g_bc: Mat, Fb: Vec): number[] => mulV(transpose(adjoint(g_bc)), Fb);
/** Reciprocal product of a twist and a wrench: ξ ⊙ F = ξᵀF (power). */
export const reciprocal = (xi: Twist, F: Vec): number => dot(xi, F);
