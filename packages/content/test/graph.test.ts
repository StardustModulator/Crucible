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
  it('maps every page of Chapters 2–4 (book 19–210, PDF 37–228)', () => {
    expect(check(g, { pdfRange: [37, 228] }).errors).toEqual([]);
  });
});
