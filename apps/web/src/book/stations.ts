// A chapter's route: everything from 1 + 1 up to the chapter, grouped into ~20 stations a learner
// can read at a glance. Foundations come first (one per subject: arithmetic, algebra, …), then the
// earlier chapters this one builds on, then the chapter's own sections. Stations are a grouping for
// the eye, not a strict order: a few links point to a later station, and they are shown as such.
import { LAYERS, LAYER_TITLES, type Layer } from '@crucible/content/schema';
import { byId, depth } from '../data.ts';
import { chapterByKey, chapterClosure, chapterLabel, chapterRank, homeChapter, sectionKey, bySection, OWN, type ChapterKey } from '../chapters.ts';

/** The subjects below the book: each is one foundation station. */
export const FOUNDATION_LAYERS: readonly Layer[] = LAYERS.slice(0, LAYERS.indexOf('groups') + 1);
const isFoundation = (l: Layer) => FOUNDATION_LAYERS.includes(l);

export type StationKind = 'foundation' | 'earlier' | 'section';
export interface Station {
  /** 'F:linalg', 'C:2' (built in chapter 2), 'S:3.4' (this chapter's §3.4). */
  id: string;
  kind: StationKind;
  title: string;
  /** A short tag under the title: "Foundations", "From Ch 2", "§3.4". */
  tag: string;
  /** Its concepts, deepest prerequisites first. */
  concepts: string[];
  /** Later stations holding a prerequisite of one of these concepts (shown as "also needs"). */
  needs: string[];
}
export interface ChapterRoute {
  chapter: ChapterKey;
  own: ReadonlySet<string>;
  closure: ReadonlySet<string>;
  stations: Station[];
  stationOf: ReadonlyMap<string, string>;
  /** Prerequisite links that point from a station to a later one. */
  backLinks: number;
}

/** The station a concept of this chapter's closure belongs to. */
export function stationKey(id: string, chapter: ChapterKey, own: ReadonlySet<string>): string {
  const c = byId.get(id)!;
  if (isFoundation(c.layer)) return `F:${c.layer}`;
  if (own.has(id)) {
    const secs = c.book.filter((b) => String(b.ch) === chapter).map((b) => sectionKey(b.sec)).sort(bySection);
    return `S:${secs[0]}`;
  }
  const home = homeChapter(c);
  return home ? `C:${home}` : 'F:physics';   // a book-layer concept with no reference (units): with mechanics
}

function describe(key: string, chapter: ChapterKey): Pick<Station, 'kind' | 'title' | 'tag'> {
  const [k, v = ''] = key.split(':') as [string, string];
  if (k === 'F') return { kind: 'foundation', title: LAYER_TITLES[v as Layer], tag: 'Foundations' };
  if (k === 'C') return { kind: 'earlier', title: chapterByKey.get(v as ChapterKey)?.title ?? v, tag: `From ${chapterLabel(v)}` };
  return { kind: 'section', title: chapterByKey.get(chapter)?.sections[v] ?? `§${v}`, tag: v.includes('.') ? `§${v}` : 'Opening' };
}
function rankOf(key: string): [number, number, string] {
  const [k, v = ''] = key.split(':') as [string, string];
  if (k === 'F') return [0, FOUNDATION_LAYERS.indexOf(v as Layer), ''];
  if (k === 'C') return [1, chapterRank(v), ''];
  return [2, 0, v];
}
const byRank = (a: string, b: string) => {
  const [x0, x1, x2] = rankOf(a), [y0, y1, y2] = rankOf(b);
  return x0 - y0 || x1 - y1 || (x0 === 2 ? bySection(x2, y2) : 0);
};

const routes = new Map<ChapterKey, ChapterRoute>();
/** The route of one chapter (built once). */
export function chapterRoute(chapter: ChapterKey): ChapterRoute {
  const hit = routes.get(chapter);
  if (hit) return hit;
  const own = new Set(OWN.get(chapter) ?? []), closure = chapterClosure(chapter);
  const stationOf = new Map<string, string>(), members = new Map<string, string[]>();
  for (const id of closure) {
    const s = stationKey(id, chapter, own);
    stationOf.set(id, s);
    (members.get(s) ?? members.set(s, []).get(s)!).push(id);
  }
  const keys = [...members.keys()].sort(byRank), pos = new Map(keys.map((k, i) => [k, i]));
  const needs = new Map<string, Set<string>>();
  let backLinks = 0;
  for (const id of closure) for (const p of byId.get(id)!.prereqs) {
    const a = stationOf.get(id)!, b = stationOf.get(p);
    if (b && pos.get(b)! > pos.get(a)!) { backLinks++; (needs.get(a) ?? needs.set(a, new Set()).get(a)!).add(b); }
  }
  const title = (id: string) => byId.get(id)!.title;
  const stations = keys.map((k): Station => ({
    id: k, ...describe(k, chapter),
    concepts: members.get(k)!.sort((a, b) => (depth.get(a) ?? 0) - (depth.get(b) ?? 0) || title(a).localeCompare(title(b))),
    needs: [...(needs.get(k) ?? [])].sort(byRank),
  }));
  const r: ChapterRoute = { chapter, own, closure, stations, stationOf, backLinks };
  routes.set(chapter, r);
  return r;
}
