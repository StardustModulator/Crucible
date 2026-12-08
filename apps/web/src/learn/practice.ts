// Practice on one concept (#/practice/<concept>): a short focused run on its probes before the
// planner takes over, and, for a concept still locked, where to start instead.
import { passable, type ConceptState, type Task } from '@crucible/engine';

/** Tasks in one practice run: each probe twice, at least 2 and at most 8. */
export const focusLength = (nProbes: number) => Math.min(8, Math.max(2, 2 * nProbes));

/**
 * The next task of a practice run. A probe not yet solved and not yet served in this run comes
 * first (in listed order); after that the probes rotate, the one served longest ago first. The probe
 * just served never comes straight back while the concept has another. Each task gets a new seed.
 */
export function focusTask(concept: string, probes: readonly string[], solved: ReadonlySet<string>, served: readonly string[]): Task | null {
  if (!probes.length) return null;
  const last = served.at(-1);
  const pool = probes.length > 1 ? probes.filter((p) => p !== last) : [...probes];
  const unsolved = pool.find((p) => !solved.has(p) && !served.includes(p));
  const pick = unsolved ?? [...pool].sort((a, b) => served.lastIndexOf(a) - served.lastIndexOf(b))[0]!;
  return { probe: pick, concept, kind: 'new' };
}

/** The direct prerequisites not yet learned: what a locked concept waits for. */
export const blockers = (prereqs: readonly string[], states: ReadonlyMap<string, ConceptState>) =>
  prereqs.filter((p) => states.has(p) && !passable(states.get(p)!.status));

/**
 * Where to start on a locked concept: of the concepts beneath it that block it and are ready to
 * learn now, the one earliest in book order (the one the planner would serve first).
 */
export function firstOpen(id: string, prereqsOf: (id: string) => readonly string[], states: ReadonlyMap<string, ConceptState>, orderOf: (id: string) => number): string | null {
  const seen = new Set<string>(), stack = [id];
  let best: string | null = null;
  while (stack.length) {
    for (const p of blockers(prereqsOf(stack.pop()!), states)) {
      if (seen.has(p)) continue;
      seen.add(p);
      if (states.get(p)!.status === 'frontier') { if (best === null || orderOf(p) < orderOf(best)) best = p; }
      else stack.push(p);
    }
  }
  return best;
}
