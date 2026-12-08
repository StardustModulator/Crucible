// The book's chapters as concept sets, for Home's "Through the book" rows.
import type { Concept, Page } from '@crucible/content/schema';

export const CHAPTERS: { key: string; title: string }[] = [
  { key: 'F', title: 'Foundations' },
  { key: '1', title: '1 · Introduction' }, { key: '2', title: '2 · Rigid motion' }, { key: '3', title: '3 · Kinematics' },
  { key: '4', title: '4 · Dynamics & control' }, { key: '5', title: '5 · Hand kinematics' }, { key: '6', title: '6 · Hand dynamics' },
  { key: '7', title: '7 · Nonholonomic systems' }, { key: '8', title: '8 · Nonholonomic planning' }, { key: '9', title: '9 · Future' },
  { key: 'A', title: 'A · Lie groups' }, { key: 'B', title: 'B · Screw theory' },
];

/**
 * Concept ids per chapter key: every concept a page of that chapter uses or introduces (the page
 * map), plus every concept whose book references name it. 'F' (foundations) holds the concepts
 * with no book reference. Front matter (chapter 0) belongs to no row.
 */
export function chapterSets(pages: readonly Pick<Page, 'ch' | 'concepts'>[], concepts: readonly Pick<Concept, 'id' | 'book'>[]): Map<string, string[]> {
  const sets = new Map<string, Set<string>>(CHAPTERS.map((c) => [c.key, new Set<string>()]));
  const add = (ch: string | number, id: string) => sets.get(String(ch))?.add(id);
  for (const p of pages) for (const id of p.concepts) add(p.ch, id);
  for (const c of concepts) {
    if (!c.book.length) add('F', c.id);
    for (const b of c.book) add(b.ch, c.id);
  }
  return new Map([...sets].map(([k, s]) => [k, [...s]]));
}
