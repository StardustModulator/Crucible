// Home's "Through the book": a row for every chapter 1–9 and both appendices, each built from the page map.
import { describe, it, expect } from 'vitest';
import { CHAPTERS, chapterSets } from '../src/chapters.ts';
import { concepts, pages } from '../src/data.ts';

describe('chapter rows', () => {
  const sets = chapterSets(pages, concepts);

  it('every chapter and both appendices have a non-empty row', () => {
    for (const k of ['F', '1', '2', '3', '4', '5', '6', '7', '8', '9', 'A', 'B']) {
      expect(CHAPTERS.some((c) => c.key === k)).toBe(true);
      expect(sets.get(k)!.length, `chapter ${k}`).toBeGreaterThan(0);
    }
  });

  it('a chapter holds every concept its pages use, and every concept that cites it', () => {
    for (const p of pages) if (p.ch !== 0) for (const id of p.concepts) expect(sets.get(String(p.ch))).toContain(id);
    for (const c of concepts) for (const b of c.book) expect(sets.get(String(b.ch))).toContain(c.id);
  });

  it('foundations are the concepts with no book reference; no duplicates in a row', () => {
    expect(new Set(sets.get('F'))).toEqual(new Set(concepts.filter((c) => !c.book.length).map((c) => c.id)));
    for (const ids of sets.values()) expect(new Set(ids).size).toBe(ids.length);
  });

  it('works on a toy page map', () => {
    const s = chapterSets([{ ch: 0, concepts: ['x'] }, { ch: 1, concepts: ['a', 'b'] }, { ch: 'B', concepts: ['a'] }], [{ id: 'f', book: [] }, { id: 'a', book: [] }]);
    expect(s.get('1')).toEqual(['a', 'b']);
    expect(s.get('B')).toEqual(['a']);
    expect(s.get('F')).toEqual(['f', 'a']);
    expect([...s.values()].flat()).not.toContain('x');   // front matter is no chapter
  });
});
