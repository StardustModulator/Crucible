// Manipulator kinematics: product of exponentials, Jacobians, planar chains, Paden–Kahan.
import { add, sub, dot, norm, cross, scale, type Vec } from './vec.ts';
import { mul, identity, transpose, mulV, det, type M, type Mat } from './mat.ts';
import { expTwist, adjoint, invSE3, rotOf, transOf, type Twist } from './lie.ts';

/** g_st(θ) = e^{ξ̂₁θ₁} ⋯ e^{ξ̂ₙθₙ} g_st(0). */
export function poe(twists: readonly Twist[], g0: Mat, theta: readonly number[]): M {
  let g = identity(4);
  twists.forEach((xi, i) => { g = mul(g, expTwist(xi, theta[i]!)); });
  return mul(g, g0);
}
/** Frames after each joint (for drawing a chain): T_i = e^{ξ̂₁θ₁}⋯e^{ξ̂ᵢθᵢ}. */
export function poePartials(twists: readonly Twist[], theta: readonly number[]): M[] {
  const out: M[] = []; let g = identity(4);
  twists.forEach((xi, i) => { g = mul(g, expTwist(xi, theta[i]!)); out.push(g); });
  return out;
}
/** Spatial Jacobian (6×n): column i = Ad_{e^{ξ̂₁θ₁}⋯e^{ξ̂_{i−1}θ_{i−1}}} ξᵢ. */
export function spatialJacobian(twists: readonly Twist[], theta: readonly number[]): M {
  const cols: number[][] = []; let g = identity(4);
  twists.forEach((xi, i) => { cols.push(i === 0 ? [...xi] : mulV(adjoint(g), xi)); g = mul(g, expTwist(xi, theta[i]!)); });
  return transpose(cols);
}
/** Body Jacobian: J^b = Ad_{g_st⁻¹} J^s. */
export const bodyJacobian = (twists: readonly Twist[], g0: Mat, theta: readonly number[]): M =>
  mul(adjoint(invSE3(poe(twists, g0, theta))), spatialJacobian(twists, theta));

// ───────────── planar revolute chains ─────────────
/** Joint positions [base, j1, …, tip] and the tip heading for link lengths L and angles q. */
export function planarFK(L: readonly number[], q: readonly number[], base: Vec = [0, 0]) {
  const pts: [number, number][] = [[base[0]!, base[1]!]];
  let a = 0, x = base[0]!, y = base[1]!;
  L.forEach((l, i) => { a += q[i]!; x += l * Math.cos(a); y += l * Math.sin(a); pts.push([x, y]); });
  return { points: pts, tip: pts[pts.length - 1]!, heading: a };
}
/** 2×n tip Jacobian: column i = the joint-to-tip arrow turned 90°. */
export function planarJacobian(L: readonly number[], q: readonly number[]): M {
  const { points, tip } = planarFK(L, q);
  const J: M = [[], []];
  for (let i = 0; i < L.length; i++) { const r = sub(tip, points[i]!); J[0]!.push(-r[1]!); J[1]!.push(r[0]!); }
  return J;
}
/** Two-link inverse kinematics; elbowUp picks the sign of θ₂. null when unreachable. */
export function twoLinkIK(l1: number, l2: number, x: number, y: number, elbowUp = true): [number, number] | null {
  const c2 = (x * x + y * y - l1 * l1 - l2 * l2) / (2 * l1 * l2);
  if (c2 < -1 - 1e-12 || c2 > 1 + 1e-12) return null;
  const s2 = (elbowUp ? 1 : -1) * Math.sqrt(Math.max(0, 1 - c2 * c2));
  const t2 = Math.atan2(s2, Math.min(1, Math.max(-1, c2)));
  return [Math.atan2(y, x) - Math.atan2(l2 * s2, l1 + l2 * c2), t2];
}
/** Yoshikawa manipulability √det(J Jᵀ). */
export const manipulability = (J: Mat): number => Math.sqrt(Math.max(det(mul(J, transpose(J))), 0));

// ───────────── Paden–Kahan subproblems (unit axis ω through r) ─────────────
const projPerp = (u: Vec, w: Vec) => sub(u, scale(w, dot(w, u)));
/** Subproblem 1: θ with e^{ξ̂θ} p = q (rotation about one axis). null if the points don't share a circle. */
export function subproblem1(w: Vec, r: Vec, p: Vec, q: Vec, tol = 1e-6): number | null {
  const u = sub(p, r), v = sub(q, r), up = projPerp(u, w), vp = projPerp(v, w);
  if (Math.abs(dot(w, u) - dot(w, v)) > tol || Math.abs(norm(up) - norm(vp)) > tol) return null;
  return Math.atan2(dot(w, cross(up, vp)), dot(up, vp));
}
/** Subproblem 3: θ with ‖q − e^{ξ̂θ} p‖ = δ (0, 1 or 2 solutions). */
export function subproblem3(w: Vec, r: Vec, p: Vec, q: Vec, delta: number): number[] {
  const u = sub(p, r), v = sub(q, r), up = projPerp(u, w), vp = projPerp(v, w);
  const dp2 = delta * delta - dot(w, sub(p, q)) ** 2;
  if (dp2 < 0) return [];
  const t0 = Math.atan2(dot(w, cross(up, vp)), dot(up, vp));
  const nu = norm(up), nv = norm(vp);
  if (nu < 1e-12 || nv < 1e-12) return [];
  const c = (nu * nu + nv * nv - dp2) / (2 * nu * nv);
  if (c < -1 - 1e-12 || c > 1 + 1e-12) return [];
  const a = Math.acos(Math.max(-1, Math.min(1, c)));
  return a < 1e-9 ? [t0] : [t0 - a, t0 + a];
}
/** Subproblem 2: (θ₁, θ₂) with e^{ξ̂₁θ₁} e^{ξ̂₂θ₂} p = q, axes ω₁, ω₂ intersecting at r. */
export function subproblem2(w1: Vec, w2: Vec, r: Vec, p: Vec, q: Vec): [number, number][] {
  const u = sub(p, r), v = sub(q, r), w12 = dot(w1, w2), den = w12 * w12 - 1;
  if (Math.abs(den) < 1e-12) return [];
  const a = (w12 * dot(w2, u) - dot(w1, v)) / den, b = (w12 * dot(w1, v) - dot(w2, u)) / den;
  const c = cross(w1, w2), cc = dot(c, c);
  const g2 = (dot(u, u) - a * a - b * b - 2 * a * b * w12) / cc;
  if (g2 < -1e-9) return [];
  const sols: [number, number][] = [];
  for (const g of g2 < 1e-12 ? [0] : [Math.sqrt(g2), -Math.sqrt(g2)]) {
    const z = add(add(scale(w1, a), scale(w2, b)), scale(c, g));
    const zr = add(z, r);
    const t2 = subproblem1(w2, r, p, zr, 1e-5), t1 = subproblem1(w1, r, zr, q, 1e-5);
    if (t1 !== null && t2 !== null) sols.push([t1, t2]);
  }
  return sols;
}
export { rotOf, transOf };
