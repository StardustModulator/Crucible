// Starting a chapter anywhere: what a jump takes as known, and the order new material then comes in.
import { bookOrder } from '@crucible/engine';
import { byId, ancestors, descendants } from '../data.ts';
import { chapterClosure, type ChapterKey } from '../chapters.ts';

/**
 * What starting at `pin` (one concept, a station, or the concepts of a page) takes as known:
 * everything beneath it, and nothing else. The pinned concepts themselves are still to learn.
 */
export function jumpAssumes(pin: readonly string[]): Set<string> {
  const p = new Set(pin), out = new Set<string>();
  for (const id of pin) for (const a of ancestors(id)) if (!p.has(a)) out.add(a);
  return out;
}

/**
 * The order a chapter's new material is served in, after starting at `pin` with `assumed` known.
 * The chapter's concepts not assumed, in book order computed over just them (so a foundation arrives
 * right before the first concept that needs it), with three tiers: the pinned concepts first, then
 * what is built on them in this chapter (with whatever else that needs), then the rest of the chapter.
 * The planner only serves concepts whose prerequisites are passable, so this need not be topological.
 */
export function scopeOrder(chapter: ChapterKey, pin: readonly string[], assumed: ReadonlySet<string>): string[] {
  const closure = chapterClosure(chapter);
  const subset = [...closure].filter((id) => !assumed.has(id) || pin.includes(id));
  const inSub = new Set(subset);
  const order = bookOrder(subset.map((id) => byId.get(id)!).map((c) => ({ ...c, prereqs: c.prereqs.filter((p) => inSub.has(p)) })));
  const by = (a: string, b: string) => (order.get(a) ?? 1e9) - (order.get(b) ?? 1e9);
  const pinned = pin.filter((id) => inSub.has(id)).sort(by);
  const ahead = new Set<string>();
  for (const id of pinned) for (const d of descendants(id)) if (inSub.has(d)) ahead.add(d);
  for (const id of [...ahead]) for (const a of ancestors(id)) if (inSub.has(a)) ahead.add(a);
  for (const id of pinned) ahead.delete(id);
  const rest = subset.filter((id) => !ahead.has(id) && !pinned.includes(id));
  return [...pinned, ...[...ahead].sort(by), ...rest.sort(by)];
}
