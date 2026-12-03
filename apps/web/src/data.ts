// Browser-side view of @crucible/content: the concept graph and the book page map,
// bundled by Vite at build time (no runtime fetches).
import type { Concept, Page, Layer } from '@crucible/content/schema';
import { LAYERS, LAYER_TITLES } from '@crucible/content/schema';

const graphFiles = import.meta.glob<{ concepts: Concept[] }>('../../../packages/content/graph/*.json', { eager: true, import: 'default' });
const pageFiles = import.meta.glob<{ range: [number, number]; pages: Page[] }>('../../../packages/content/book/*.json', { eager: true, import: 'default' });

export const concepts: Concept[] = Object.keys(graphFiles).sort().flatMap((k) => graphFiles[k]!.concepts);
export const byId = new Map(concepts.map((c) => [c.id, c]));
export const pages: Page[] = Object.values(pageFiles).flatMap((f) => f.pages).sort((a, b) => a.pdf - b.pdf);
export const pageRanges = Object.values(pageFiles).map((f) => f.range);

/** Concepts that list `id` as a direct prerequisite. */
export const dependents = new Map<string, string[]>();
for (const c of concepts) for (const p of c.prereqs) (dependents.get(p) ?? dependents.set(p, []).get(p)!).push(c.id);

function closure(start: string, next: (id: string) => readonly string[]): Set<string> {
  const out = new Set<string>(), stack = [start];
  while (stack.length) for (const n of next(stack.pop()!)) if (!out.has(n)) { out.add(n); stack.push(n); }
  return out;
}
/** Everything beneath a concept, all the way down to addition. */
export const ancestors = (id: string) => closure(id, (x) => byId.get(x)?.prereqs ?? []);
/** Everything a concept eventually unlocks. */
export const descendants = (id: string) => closure(id, (x) => dependents.get(x) ?? []);

/** Longest prerequisite chain from a root (addition/subtraction). */
export const depth = new Map<string, number>();
const d = (id: string): number => {
  const known = depth.get(id);
  if (known !== undefined) return known;
  depth.set(id, 0);
  const v = Math.max(0, ...(byId.get(id)?.prereqs ?? []).filter((p) => byId.has(p)).map((p) => d(p) + 1));
  depth.set(id, v);
  return v;
};
concepts.forEach((c) => d(c.id));

/** The full ladder up to `id`: the longest prerequisite chain from addition/subtraction. */
export function pathFromRoot(id: string): string[] {
  const path = [id];
  for (let x = id; ;) {
    const pre = (byId.get(x)?.prereqs ?? []).filter((p) => byId.has(p));
    if (!pre.length) break;
    x = pre.reduce((a, b) => ((depth.get(b) ?? 0) > (depth.get(a) ?? 0) ? b : a));
    path.push(x);
  }
  return path.reverse();
}

export const usedLayers: Layer[] = LAYERS.filter((l) => concepts.some((c) => c.layer === l));
export { LAYERS, LAYER_TITLES };
