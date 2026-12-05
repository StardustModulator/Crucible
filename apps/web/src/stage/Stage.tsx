// One entry point for any scene: picks the 2D SVG stage or the 3D WebGL stage.
import { lazy, Suspense } from 'react';
import type { Scene, El, Widget, Prediction, El2, El3 } from '@crucible/engine';
import { Stage2D } from './Stage2D.tsx';

const Stage3D = lazy(() => import('./Stage3D.tsx').then((m) => ({ default: m.Stage3D })));

export interface StageProps {
  scene: Scene; overlays?: readonly El[]; widget?: Widget | null; value?: Prediction | null;
  onChange?: (v: Prediction) => void; locked?: boolean; compact?: boolean;
}

export function Stage({ scene, overlays = [], ...rest }: StageProps) {
  if (scene.dim === 2) return <Stage2D scene={scene} overlays={overlays as readonly El2[]} {...rest} />;
  return <Suspense fallback={<div className="stage3d loading" />}><Stage3D scene={scene} overlays={overlays as readonly El3[]} {...rest} /></Suspense>;
}
