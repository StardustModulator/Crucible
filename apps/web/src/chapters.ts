// The book's chapters, one definition for the whole app. A chapter *owns* the concepts that cite
// it (their book references); its *closure* is those plus everything beneath them, down to 1 + 1.
import type { ChapterMeta, Concept } from '@crucible/content/schema';
import meta from '../../../packages/content/meta/chapters.json';
import { concepts, byId, ancestors } from './data.ts';

export type ChapterKey = ChapterMeta['key'];
/** Chapters 1–9 and both appendices, in book order. */
export const CHAPTERS: readonly ChapterMeta[] = (meta as unknown as { chapters: ChapterMeta[] }).chapters;   // validated against the schema in test/chapters.test.ts
export const chapterByKey = new Map(CHAPTERS.map((c) => [c.key, c]));
const RANK = new Map(CHAPTERS.map((c, i) => [c.key as string, i]));
export const chapterRank = (k: string) => RANK.get(k) ?? 99;
/** "Ch 3", "App. A". */
export const chapterLabel = (k: string) => (k === 'A' || k === 'B' ? `App. ${k}` : `Ch ${k}`);
export const isChapterKey = (k: string | undefined): k is ChapterKey => !!k && RANK.has(k);

/** The section a book reference belongs to: "2.3.1 Eq 2.24" → "2.3"; "2 intro–2.1" → "2" (the opening pages). */
export function sectionKey(sec: string): string {
  const m = /^([AB]|\d+)\.(\d+)/.exec(sec);
  return m ? `${m[1]}.${m[2]}` : sec.split(/\s/)[0]!.split('–')[0]!;
}
const secRank = (s: string) => { const [, n] = s.split('.'); return n === undefined ? -1 : Number(n); };
export const bySection = (a: string, b: string) => secRank(a) - secRank(b) || a.localeCompare(b);

/** The chapter a concept is first cited in (book order), or null for a pure foundation. */
export function homeChapter(c: Pick<Concept, 'book'>): ChapterKey | null {
  let best: ChapterKey | null = null;
  for (const b of c.book) { const k = String(b.ch) as ChapterKey; if (best === null || chapterRank(k) < chapterRank(best)) best = k; }
  return best;
}

/** Concept ids each chapter owns (cites), in graph order. */
export function ownSets(cs: readonly Pick<Concept, 'id' | 'book'>[]): Map<ChapterKey, string[]> {
  const out = new Map<ChapterKey, string[]>(CHAPTERS.map((c) => [c.key, []]));
  for (const c of cs) for (const k of new Set(c.book.map((b) => String(b.ch)))) out.get(k as ChapterKey)?.push(c.id);
  return out;
}
export const OWN = ownSets(concepts);

/** A set of concepts and everything beneath them. */
export function closureOf(ids: Iterable<string>): Set<string> {
  const out = new Set<string>();
  for (const id of ids) { if (out.has(id)) continue; out.add(id); for (const a of ancestors(id)) out.add(a); }
  return out;
}
const closures = new Map<ChapterKey, Set<string>>();
/** Everything a chapter needs, from 1 + 1 up to its own concepts. */
export function chapterClosure(k: ChapterKey): Set<string> {
  let s = closures.get(k);
  if (!s) closures.set(k, (s = closureOf(OWN.get(k) ?? [])));
  return s;
}

/**
 * The chapter to learn a concept in: `prefer` when its route already holds the concept, else the
 * chapter that first cites it, else (a foundation) the earliest chapter that needs it.
 */
export function chapterFor(id: string, prefer?: string | null): ChapterKey | null {
  if (isChapterKey(prefer ?? undefined) && chapterClosure(prefer as ChapterKey).has(id)) return prefer as ChapterKey;
  const c = byId.get(id);
  if (!c) return null;
  return homeChapter(c) ?? CHAPTERS.find((ch) => chapterClosure(ch.key).has(id))?.key ?? null;
}
