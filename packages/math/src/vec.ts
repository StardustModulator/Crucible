/** Vectors are plain number arrays (length 2 or 3 or n). */
export type Vec = readonly number[];
export type V2 = readonly [number, number];
export type V3 = readonly [number, number, number];

export const add = (a: Vec, b: Vec): number[] => a.map((x, i) => x + b[i]!);
export const sub = (a: Vec, b: Vec): number[] => a.map((x, i) => x - b[i]!);
export const scale = (a: Vec, s: number): number[] => a.map((x) => x * s);
export const dot = (a: Vec, b: Vec): number => a.reduce((s, x, i) => s + x * b[i]!, 0);
export const norm = (a: Vec): number => Math.sqrt(dot(a, a));
export const dist = (a: Vec, b: Vec): number => norm(sub(a, b));
export const normalize = (a: Vec): number[] => { const n = norm(a); return n < 1e-12 ? a.map(() => 0) : scale(a, 1 / n); };
export const lerpV = (a: Vec, b: Vec, t: number): number[] => a.map((x, i) => x + (b[i]! - x) * t);
export const cross = (a: Vec, b: Vec): [number, number, number] => [
  a[1]! * b[2]! - a[2]! * b[1]!,
  a[2]! * b[0]! - a[0]! * b[2]!,
  a[0]! * b[1]! - a[1]! * b[0]!,
];
/** z-component of the 2D cross product (signed parallelogram area). */
export const cross2 = (a: Vec, b: Vec): number => a[0]! * b[1]! - a[1]! * b[0]!;
/** Signed angle from a to b in the plane. */
export const angle2 = (a: Vec, b: Vec): number => Math.atan2(cross2(a, b), dot(a, b));
/** Unsigned angle between vectors (any dimension). */
export const angleBetween = (a: Vec, b: Vec): number => Math.acos(Math.max(-1, Math.min(1, dot(a, b) / (norm(a) * norm(b) || 1))));
/** Projection of a onto the direction of b. */
export const project = (a: Vec, b: Vec): number[] => scale(b, dot(a, b) / (dot(b, b) || 1));
export const perp2 = (a: Vec): [number, number] => [-a[1]!, a[0]!];
export const polar = (r: number, t: number): [number, number] => [r * Math.cos(t), r * Math.sin(t)];
export const zeros = (n: number): number[] => new Array(n).fill(0);
