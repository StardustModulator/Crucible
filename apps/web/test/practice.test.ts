// Practice on one concept: a focused run over its probes (unsolved first, then rotation), and for a
// locked concept, the prerequisites it waits for and where to start instead.
import { describe, it, expect } from 'vitest';
import { conceptStates, type Attempt, type ConceptState } from '@crucible/engine';
import { focusLength, focusTask, blockers, firstOpen } from '../src/learn/practice.ts';

describe('practice run', () => {
  it('lasts each probe twice, between 2 and 8 tasks', () => {
    expect(focusLength(1)).toBe(2);
    expect(focusLength(2)).toBe(4);
    expect(focusLength(3)).toBe(6);
    expect(focusLength(7)).toBe(8);
  });

  it('serves unsolved probes first, then rotates, never the probe just served', () => {
    const probes = ['c/a', 'c/b', 'c/c'], solved = new Set(['c/a']);
    const served: string[] = [];
    for (let i = 0; i < focusLength(probes.length); i++) served.push(focusTask('c', probes, solved, served)!.probe);
    expect(served.slice(0, 2)).toEqual(['c/b', 'c/c']);          // the unsolved ones, in order
    expect(served[2]).toBe('c/a');                                // then the solved one never served
    for (let i = 1; i < served.length; i++) expect(served[i]).not.toBe(served[i - 1]);
    for (const p of probes) expect(served.filter((x) => x === p).length).toBe(2);  // an even rotation
  });

  it('every task is a task of that concept; a single probe repeats', () => {
    expect(focusTask('c', ['c/a'], new Set(), ['c/a'])).toEqual({ probe: 'c/a', concept: 'c', kind: 'new' });
    expect(focusTask('c', [], new Set(), [])).toBeNull();
  });

  it('after a failed unsolved probe, the next unsolved one comes before it again', () => {
    // c/a served (and failed: still unsolved) → c/b next, then c/a again (unsolved, served longest ago)
    expect(focusTask('c', ['c/a', 'c/b'], new Set(), ['c/a'])!.probe).toBe('c/b');
    expect(focusTask('c', ['c/a', 'c/b'], new Set(), ['c/a', 'c/b'])!.probe).toBe('c/a');
  });
});

describe('a locked concept', () => {
  // add → mul → pow; add → sub; pow needs mul and sub
  const curriculum = [
    { id: 'add', prereqs: [], order: 0 }, { id: 'sub', prereqs: ['add'], order: 2 },
    { id: 'mul', prereqs: ['add'], order: 1 }, { id: 'pow', prereqs: ['mul', 'sub'], order: 3 },
  ];
  const probesOf = (c: string) => [`${c}/x`];
  const order = (id: string) => curriculum.find((c) => c.id === id)!.order;
  const prereqsOf = (id: string) => curriculum.find((c) => c.id === id)!.prereqs;
  const solve = (c: string, i: number): Attempt => ({ probe: `${c}/x`, concept: c, seed: 1, at: 1e12 + i, tries: 1, hintsSeen: 0, revealed: false, correct: true, ms: 1000, review: false });

  it('a new learner: pow waits for mul and sub, and starts at addition', () => {
    const st = conceptStates(curriculum, probesOf, []);
    expect(st.get('pow')!.status).toBe('locked');
    expect(blockers(prereqsOf('pow'), st)).toEqual(['mul', 'sub']);
    expect(firstOpen('pow', prereqsOf, st, order)).toBe('add');
  });

  it('after addition: both blockers are ready, the earlier in book order comes first', () => {
    const st = conceptStates(curriculum, probesOf, [solve('add', 0)]);
    expect(firstOpen('pow', prereqsOf, st, order)).toBe('mul');
    const st2 = conceptStates(curriculum, probesOf, [solve('add', 0), solve('mul', 1)]);
    expect(blockers(prereqsOf('pow'), st2)).toEqual(['sub']);
    expect(firstOpen('pow', prereqsOf, st2, order)).toBe('sub');
  });

  it('an open concept has no blockers and nowhere else to start', () => {
    const st: Map<string, ConceptState> = conceptStates(curriculum, probesOf, []);
    expect(blockers(prereqsOf('add'), st)).toEqual([]);
    expect(firstOpen('add', prereqsOf, st, order)).toBeNull();
  });
});
