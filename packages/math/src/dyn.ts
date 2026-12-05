// Small-system dynamics + numerical integration.
import { add, scale, type Vec } from './vec.ts';
import { inv, mulV, type M } from './mat.ts';

export function rk4(f: (t: number, x: number[]) => number[], t: number, x: number[], h: number): number[] {
  const k1 = f(t, x), k2 = f(t + h / 2, add(x, scale(k1, h / 2))), k3 = f(t + h / 2, add(x, scale(k2, h / 2))), k4 = f(t + h, add(x, scale(k3, h)));
  return x.map((xi, i) => xi + (h / 6) * (k1[i]! + 2 * k2[i]! + 2 * k3[i]! + k4[i]!));
}
export const eulerStep = (f: (t: number, x: number[]) => number[], t: number, x: number[], h: number): number[] => add(x, scale(f(t, x), h));
/** Integrate and return samples [t, x] every h. */
export function simulate(f: (t: number, x: number[]) => number[], x0: number[], T: number, h = 0.01): { t: number; x: number[] }[] {
  const out = [{ t: 0, x: x0 }]; let x = x0;
  for (let t = 0; t < T - 1e-12; t += h) { x = rk4(f, t, x, h); out.push({ t: t + h, x }); }
  return out;
}

/** Two-link planar arm (book §4.2.3): angles from the x-axis, gravity along −y. */
export interface TwoLink { m1: number; m2: number; l1: number; l2: number; r1: number; r2: number; I1: number; I2: number; g: number }
export const twoLinkDefault: TwoLink = { m1: 1, m2: 1, l1: 1, l2: 1, r1: 0.5, r2: 0.5, I1: 1 / 12, I2: 1 / 12, g: 9.81 };
export function twoLinkM(p: TwoLink, q: Vec): M {
  const c2 = Math.cos(q[1]!);
  const a = p.I1 + p.I2 + p.m1 * p.r1 ** 2 + p.m2 * (p.l1 ** 2 + p.r2 ** 2);
  const b = p.m2 * p.l1 * p.r2, d = p.I2 + p.m2 * p.r2 ** 2;
  return [[a + 2 * b * c2, d + b * c2], [d + b * c2, d]];
}
export function twoLinkC(p: TwoLink, q: Vec, qd: Vec): M {
  const h = -p.m2 * p.l1 * p.r2 * Math.sin(q[1]!);
  return [[h * qd[1]!, h * (qd[0]! + qd[1]!)], [-h * qd[0]!, 0]];
}
export function twoLinkN(p: TwoLink, q: Vec): number[] {
  const g2 = p.m2 * p.r2 * p.g * Math.cos(q[0]! + q[1]!);
  return [(p.m1 * p.r1 + p.m2 * p.l1) * p.g * Math.cos(q[0]!) + g2, g2];
}
export function twoLinkAccel(p: TwoLink, q: Vec, qd: Vec, tau: Vec): number[] {
  const C = twoLinkC(p, q, qd), N = twoLinkN(p, q);
  const rhs = tau.map((t, i) => t - (C[i]![0]! * qd[0]! + C[i]![1]! * qd[1]!) - N[i]!);
  return mulV(inv(twoLinkM(p, q))!, rhs);
}
export function twoLinkEnergy(p: TwoLink, q: Vec, qd: Vec): { T: number; V: number } {
  const Mq = twoLinkM(p, q);
  const T = 0.5 * (qd[0]! * (Mq[0]![0]! * qd[0]! + Mq[0]![1]! * qd[1]!) + qd[1]! * (Mq[1]![0]! * qd[0]! + Mq[1]![1]! * qd[1]!));
  const V = p.m1 * p.g * p.r1 * Math.sin(q[0]!) + p.m2 * p.g * (p.l1 * Math.sin(q[0]!) + p.r2 * Math.sin(q[0]! + q[1]!));
  return { T, V };
}
/** Simple pendulum θ'' = −(g/l) sin θ − b θ'. */
export const pendulum = (g = 9.81, l = 1, b = 0) => (_t: number, [th, om]: number[]) => [om!, -(g / l) * Math.sin(th!) - b * om!];
