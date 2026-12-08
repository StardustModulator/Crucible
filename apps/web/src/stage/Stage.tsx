// One entry point for any scene: picks the 2D SVG stage or the 3D WebGL stage.
import { lazy, Suspense } from 'react';
import type { Scene, El, Widget, Prediction, El2, El3 } from '@crucible/engine';
import { Stage2D } from './Stage2D.tsx';
import { Loading3D } from './Loading3D.tsx';

type Chunk3D = typeof import('./Stage3D.tsx');
let chunk3D: Promise<Chunk3D> | null = null;
/**
 * Start loading the 3D stage (three.js) now, so the first 3D probe does not wait for it. Safe to call often.
 * A failed fetch (offline for a moment) is forgotten, so the next call, or the 3D stage itself, tries again.
 */
export const preload3D = (load: () => Promise<Chunk3D> = () => import('./Stage3D.tsx')) =>
  (chunk3D ??= load().catch((e: unknown) => { chunk3D = null; throw e; }));
const Stage3D = lazy(() => preload3D().then((m) => ({ default: m.Stage3D })));

export interface StageProps {
  scene: Scene; overlays?: readonly El[]; widget?: Widget | null; value?: Prediction | null;
  onChange?: (v: Prediction) => void; locked?: boolean; compact?: boolean;
  /** First encounter with this widget kind: play the ghost-hand demo over its handle. */
  coach?: boolean;
  /** 3D only: called once the canvas has drawn its first frame (2D is ready at once). */
  onReady?: () => void;
}

export function Stage({ scene, overlays = [], onReady, ...rest }: StageProps) {
  if (scene.dim === 2) return <Stage2D scene={scene} overlays={overlays as readonly El2[]} {...rest} />;
  return <Suspense fallback={<div className={`stage3d loading ${rest.compact ? 'compact' : ''}`}>{!rest.compact && <Loading3D />}</div>}>
    <Stage3D scene={scene} overlays={overlays as readonly El3[]} onReady={onReady} {...rest} />
  </Suspense>;
}
