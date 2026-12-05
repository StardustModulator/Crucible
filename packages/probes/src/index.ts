// Probe registry: every file in ./layers exports `probes: ProbeDef[]`.
import type { ProbeDef } from '@crucible/engine';

const mods = import.meta.glob<{ probes: ProbeDef[] }>('./layers/*.ts', { eager: true });

export const ALL: readonly ProbeDef[] = Object.keys(mods).sort().flatMap((k) => mods[k]!.probes ?? []); // a file still being written may export nothing yet
export const byId: ReadonlyMap<string, ProbeDef> = new Map(ALL.map((p) => [p.id, p]));
const byConcept = new Map<string, ProbeDef[]>();
for (const p of ALL) (byConcept.get(p.concept) ?? byConcept.set(p.concept, []).get(p.concept)!).push(p);
export const probesOf = (concept: string): readonly ProbeDef[] => byConcept.get(concept) ?? [];
export const probeIdsOf = (concept: string): readonly string[] => probesOf(concept).map((p) => p.id);
