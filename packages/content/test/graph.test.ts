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
});
