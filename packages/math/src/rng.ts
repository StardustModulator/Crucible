/** Seeded random numbers: every probe instance is reproducible from its seed. */
export interface Rng {
  (): number;
  uniform(lo: number, hi: number): number;
  int(lo: number, hi: number): number; // inclusive
  normal(mu?: number, sigma?: number): number;
  pick<T>(xs: readonly T[]): T;
  sign(): 1 | -1;
  shuffle<T>(xs: T[]): T[];
}

export function rng(seed: number): Rng {
  let a = seed >>> 0 || 0x9e3779b9;
  const next = (() => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  }) as Rng;
  next.uniform = (lo, hi) => lo + (hi - lo) * next();
  next.int = (lo, hi) => lo + Math.floor(next() * (hi - lo + 1));
  next.normal = (mu = 0, sigma = 1) => {
    const u = Math.max(next(), 1e-12), v = next();
    return mu + sigma * Math.sqrt(-2 * Math.log(u)) * Math.cos(2 * Math.PI * v);
  };
  next.pick = (xs) => xs[Math.floor(next() * xs.length)]!;
  next.sign = () => (next() < 0.5 ? -1 : 1);
  next.shuffle = (xs) => {
    for (let i = xs.length - 1; i > 0; i--) { const j = Math.floor(next() * (i + 1)); [xs[i], xs[j]] = [xs[j]!, xs[i]!]; }
    return xs;
  };
  return next;
}

export const clamp = (x: number, lo: number, hi: number) => Math.max(lo, Math.min(hi, x));
export const lerp = (a: number, b: number, t: number) => a + (b - a) * t;
export const round = (x: number, step: number) => Math.round(x / step) * step;
export const deg = (r: number) => (r * 180) / Math.PI;
export const rad = (d: number) => (d * Math.PI) / 180;
/** Wrap an angle to (−π, π]. */
export const wrap = (t: number) => { const w = Math.atan2(Math.sin(t), Math.cos(t)); return w === -Math.PI ? Math.PI : w; };
export const angleDiff = (a: number, b: number) => Math.abs(wrap(a - b));
