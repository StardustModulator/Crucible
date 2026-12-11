// "I'm on page N": the printed page of the book → the concepts it introduces or uses.
import type { Page } from '@crucible/content/schema';
import { pages, byId, depth } from '../data.ts';
import { isChapterKey, type ChapterKey } from '../chapters.ts';

export interface PageHit {
  page: Page;
  /** The chapter the page is in (null for front and back matter). */
  chapter: ChapterKey | null;
  /** Its concepts: those the book cites on this very page first, then the ones it relies on; shallow first. */
  concepts: string[];
  /** The concepts that cite this page (what it introduces). */
  cites: string[];
}

const byBook = new Map(pages.filter((p) => p.book !== null).map((p) => [p.book!, p]));
export const PAGE_MAX = Math.max(...byBook.keys());

export function pageHit(n: number): PageHit | null {
  const page = byBook.get(n);
  if (!page) return null;
  const ch = String(page.ch);
  const cites = page.concepts.filter((id) => byId.get(id)?.book.some((b) => b.pages.includes(n)));
  const d = (id: string) => depth.get(id) ?? 0;
  const rest = page.concepts.filter((id) => !cites.includes(id)).sort((a, b) => d(a) - d(b));
  return { page, chapter: isChapterKey(ch) ? ch : null, concepts: [...[...cites].sort((a, b) => d(a) - d(b)), ...rest], cites };
}
