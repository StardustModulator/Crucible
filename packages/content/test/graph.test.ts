import { describe, it, expect } from 'vitest';
import { load, check } from '../src/graph.ts';

describe('concept graph', () => {
  const g = load();
  it('satisfies every invariant (acyclic, reaches addition, unique, no upward edges)', () => {
    expect(check(g).errors).toEqual([]);
  });
  it('every chapter page file covers its whole page range', () => {
    expect(check(g).errors).toEqual([]);
  });
  it('maps every page of the whole book (PDF 1–474), each content page to at least one concept', () => {
    expect(check(g, { pdfRange: [1, 474] }).errors).toEqual([]);
    const seen = new Set(g.pages.map((p) => p.pdf));
    const missing = Array.from({ length: 474 }, (_, k) => k + 1).filter((n) => !seen.has(n));
    expect(missing).toEqual([]);
    const empty = g.pages.filter((p) => p.kind === 'content' && p.concepts.length === 0).map((p) => p.pdf);
    expect(empty).toEqual([]);
  });
});
