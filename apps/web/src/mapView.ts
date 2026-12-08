// Where the concept map looks: a readable zoom centred on one concept, or the whole overview.
import type { Attempt, ConceptState } from '@crucible/engine';
import type { Layout } from './layout.ts';

export interface View { x: number; y: number; k: number }

/** The zoom the map opens at: node labels (11.5 px) render at about 10 px. */
export const READ_K = 0.9;

/** The overview: the map's full width, its bottom (arithmetic) in view. */
export function fitView(layout: Pick<Layout, 'width' | 'height'>, w: number, h: number): View {
  const k = Math.min(0.8, w / layout.width);
  return { k, x: w / 2, y: h - layout.height * k - 20 };
}

/**
 * A view at zoom `k` with concept `id` in the middle (the overview if it is not on the map). Near the
 * bottom (arithmetic) the map's foot stays at the pane's foot instead of leaving half the pane empty.
 */
export function centreView(layout: Pick<Layout, 'width' | 'height' | 'nodes'>, id: string, w: number, h: number, k = READ_K): View {
  const n = layout.nodes.get(id);
  if (!n) return fitView(layout, w, h);
  return { k, x: w / 2 - n.x * k, y: Math.max(h / 2 - n.y * k, h - 20 - layout.height * k) };
}

/**
 * The concept the map opens on: the learner's next new concept (the earliest ready one with
 * probes, in book order), else the last one practised; null when there is neither.
 */
export function homeConcept(states: ReadonlyMap<string, ConceptState>, attempts: readonly Attempt[], orderOf: (id: string) => number, hasProbes: (id: string) => boolean): string | null {
  let best: string | null = null;
  for (const [id, s] of states) if (s.status === 'frontier' && hasProbes(id) && (best === null || orderOf(id) < orderOf(best))) best = id;
  return best ?? attempts.at(-1)?.concept ?? null;
}
