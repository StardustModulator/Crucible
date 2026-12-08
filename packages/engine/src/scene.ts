// Declarative scene vocabulary. Probes describe WHAT is on the stage; the app decides HOW
// it looks. Roles carry the fixed meaning of colour across the whole course:
//   given  — black: the objects you are told about ("before")
//   fixed  — silver: the fixed world (grids, ground, base frame)
//   ghost  — cardinal dashed: the "?" slot you predict into
//   pred   — cardinal: your prediction
//   truth  — blue: the revealed answer
//   hint   — amber: visual hints
//   accent — cardinal solid: emphasis on a given thing (sparingly)
import type { V2, V3, Mat } from '@crucible/math';

export type Role = 'given' | 'fixed' | 'ghost' | 'pred' | 'truth' | 'hint' | 'accent' | 'x' | 'y' | 'z';
export interface Base { role?: Role; label?: string; id?: string; dash?: boolean; opacity?: number }

/** A planar pose (angle, position) used for 2D frames and rigid bodies. */
export interface Pose2 { t: number; x: number; y: number }

export type El2 =
  | ({ k: 'grid'; step?: number; axes?: boolean; labels?: number } & Base)   // labels: number every n-th line on the axes
  | ({ k: 'numberline'; from: number; to: number; step?: number; y?: number; labels?: boolean } & Base)
  | ({ k: 'point'; at: V2; size?: number } & Base)
  | ({ k: 'dots'; pts: readonly V2[]; size?: number } & Base)
  | ({ k: 'segment'; a: V2; b: V2; width?: number } & Base)
  | ({ k: 'arrow'; from: V2; to: V2; width?: number } & Base)
  | ({ k: 'polyline'; pts: readonly V2[]; closed?: boolean; fill?: boolean; width?: number; holes?: readonly (readonly V2[])[] } & Base) // holes: cut-outs of a closed fill (annulus, outside of a level set)
  | ({ k: 'circle'; c: V2; r: number; fill?: boolean; width?: number } & Base)
  | ({ k: 'arc'; c: V2; r: number; a0: number; a1: number; wedge?: boolean; width?: number } & Base)
  | ({ k: 'frame'; pose: Pose2; len?: number } & Base)
  | ({ k: 'body'; pose: Pose2; shape: readonly V2[] } & Base)          // a rigid shape drawn in its own frame
  | ({ k: 'arm'; pts: readonly V2[]; width?: number; base?: boolean } & Base)          // planar robot arm: base … tip; base: false hides the ground mark (part of a chain)
  | ({ k: 'curve'; f: (x: number) => number; from: number; to: number; width?: number } & Base)
  | ({ k: 'param'; f: (s: number) => V2; from: number; to: number; width?: number } & Base)
  | ({ k: 'field'; f: (p: V2) => V2; step?: number; scale?: number; region?: readonly [number, number, number, number]; ticks?: boolean } & Base) // arrows; scale: world length per unit speed (shows speed); region: [x0, y0, x1, y1]; ticks: short headless slope marks (direction only)
  | ({ k: 'bar'; x: number; h: number; w?: number; y0?: number } & Base)
  | ({ k: 'interval'; a: number; b: number; y?: number; openA?: boolean; openB?: boolean } & Base)
  | ({ k: 'text'; at: V2; text: string; size?: number } & Base)        // ≤ 3 words or math symbols
  | ({ k: 'matrix'; at: V2; rows: readonly (readonly (number | string)[])[]; cell?: number } & Base);

export type El3 =
  | ({ k: 'floor'; size?: number; step?: number } & Base)
  | ({ k: 'point3'; at: V3; size?: number } & Base)
  | ({ k: 'segment3'; a: V3; b: V3; width?: number } & Base)
  | ({ k: 'arrow3'; from: V3; to: V3; width?: number } & Base)
  | ({ k: 'path3'; pts: readonly V3[]; closed?: boolean; width?: number } & Base) // width in px (default 2.5)
  | ({ k: 'frame3'; g: Mat; len?: number } & Base)                    // 4×4 homogeneous pose
  | ({ k: 'box3'; g: Mat; half: V3 } & Base)
  | ({ k: 'axis3'; point: V3; dir: V3; length?: number; width?: number; solid?: boolean; arrow?: boolean } & Base)      // an infinite-looking line (joint/screw axis); dashed unless solid; arrow: a cone at the + end (the turning sense matters); label sits just past the + end
  | ({ k: 'plane3'; point: V3; normal: V3; size?: number } & Base)
  | ({ k: 'sphere3'; c: V3; r: number } & Base)
  | ({ k: 'arm3'; joints: readonly V3[]; width?: number } & Base)
  | ({ k: 'text3'; at: V3; text: string; size?: number } & Base); // size in px (default 13)

export interface Scene2 { dim: 2; view: readonly [number, number, number, number]; els: readonly El2[] }
export interface Scene3 { dim: 3; view?: { distance?: number; target?: V3; yaw?: number; pitch?: number }; els: readonly El3[] } // yaw/pitch in radians
export type Scene = Scene2 | Scene3;
export type El = El2 | El3;
