// Gold-standard 3D probes (frame3 / point3 widgets). Other rigid-layer files copy these patterns.
import { defineProbe, scene3, nudge3, note3, ring3, DEG, v3, type El3, type V3 } from '../kit.ts';
import { rotX, rotY, rotZ, homog, mulV, mul, type Mat } from '@crucible/math';

const I4: Mat = homog(rotZ(0), [0, 0, 0]);
const axisRot = (ax: 'x' | 'y' | 'z', a: number) => (ax === 'x' ? rotX(a) : ax === 'y' ? rotY(a) : rotZ(a));
const AX: Record<'x' | 'y' | 'z', V3> = { x: [1, 0, 0], y: [0, 1, 0], z: [0, 0, 1] };

/** Turn a frame about one axis by a quarter/half turn; predict the new frame. */
const rotFrame = defineProbe<{ ax: 'x' | 'y' | 'z'; deg: number }, Mat>({
  id: 'rigid.rotation-matrix/turn-frame', concept: 'rigid.rotation-matrix', pattern: 'place-frame', prompt: 'Where do the axes end up?', difficulty: 2,
  generate: (r) => ({ ax: r.pick(['x', 'y', 'z'] as const), deg: r.pick([90, -90, 180]) }),
  scene: ({ ax, deg }) => scene3([
    { k: 'floor', size: 4, step: 0.5 },
    { k: 'frame3', g: I4, len: 1.2, role: 'fixed', label: 'A' },
    { k: 'axis3', point: [0, 0, 0], dir: AX[ax], length: 3.2, role: 'accent' },
    { k: 'text3', at: [AX[ax][0] * 1.7, AX[ax][1] * 1.7, AX[ax][2] * 1.7 + 0.15], text: `${deg > 0 ? '+' : ''}${deg}° about ${ax}`, role: 'accent' },
  ], { distance: 5.5, target: [0, 0, 0.3] }),
  widget: () => ({ k: 'frame3', start: I4 }),
  truth: ({ ax, deg }) => homog(axisRot(ax, deg * DEG), [0, 0, 0]),
  reveal: ({ ax, deg }) => [{ k: 'frame3', g: homog(axisRot(ax, deg * DEG), [0, 0, 0]), len: 1.2, role: 'truth', label: 'B' }],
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

/** A body frame sits at a pose; where is the body point (1, 0, 0) in the fixed frame? */
const bodyPoint = defineProbe<{ yaw: number; p: V3 }, V3>({
  id: 'rigid.body-frame/body-point', concept: 'rigid.body-frame', pattern: 'place-point', prompt: 'Where is the body point in space?', difficulty: 2,
  generate: (r) => ({ yaw: r.pick([45, 90, 135, 180, -90, -45]), p: [r.int(-1, 1), r.int(-1, 1), r.pick([0, 0.5, 1])] }),
  scene: ({ yaw, p }) => {
    const g = homog(rotZ(yaw * DEG), p);
    return scene3([
      { k: 'floor', size: 5, step: 0.5 },
      { k: 'frame3', g: I4, len: 0.8, role: 'fixed', label: 'S' },
      { k: 'frame3', g, len: 0.8, role: 'given', label: 'B' },
      { k: 'box3', g, half: [0.6, 0.35, 0.2], role: 'given', opacity: 0.18 },
      { k: 'text3', at: [p[0], p[1], p[2] + 1.0], text: 'body (1, 0, 0)' },
    ], { distance: 7, target: [p[0], p[1], 0.4] });
  },
  widget: ({ p }) => ({ k: 'point3', start: [p[0], p[1], p[2] + 1.2] }),
  truth: ({ yaw, p }) => [p[0] + Math.cos(yaw * DEG), p[1] + Math.sin(yaw * DEG), p[2]],
  tolerance: 0.25,
  reveal: ({ yaw, p }) => [{ k: 'point3', at: [p[0] + Math.cos(yaw * DEG), p[1] + Math.sin(yaw * DEG), p[2]], role: 'truth', size: 0.1, label: 'g·q' }],
  hints: ({ yaw, p }) => {
    const xb: V3 = [Math.cos(yaw * DEG), Math.sin(yaw * DEG), 0];
    return [
      [ring3(p, 0.3)],
      [nudge3(p, [p[0] + xb[0] * 0.6, p[1] + xb[1] * 0.6, p[2]], 'along B’s x')],
      [{ k: 'segment3', a: p, b: [p[0] + xb[0] * 1.5, p[1] + xb[1] * 1.5, p[2]], role: 'hint' }],
      [note3([p[0], p[1], p[2] - 0.4], 'one unit out')],
    ];
  },
  misconceptions: [{ test: (q, { p }) => Math.hypot(q[0] - p[0] - 1, q[1] - p[1], q[2] - p[2]) < 0.25, hint: () => [note3([0, 0, 1.6], 'use B’s x, not S’s')] }],
});

void mul;
export const probes = [rotFrame, bodyPoint];
export type { El3 };
