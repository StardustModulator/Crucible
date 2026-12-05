import { describe, it, expect } from 'vitest';
import { defineProbe, judge, AttemptRunner, conceptStates, nextTask, bookOrder, newCard, review, unaided, type Attempt } from '../src/index.ts';

// A tiny probe: predict a + b on a number line.
const addProbe = defineProbe<{ a: number; b: number }, number>({
  id: 'arith.add/hop', concept: 'arith.add', pattern: 'set-value', difficulty: 1,
  generate: (r) => ({ a: r.int(1, 5), b: r.int(1, 5) }),
  scene: (i) => ({ dim: 2, view: [0, -1, 11, 1], els: [{ k: 'numberline', from: 0, to: 10 }, { k: 'point', at: [i.a, 0], role: 'given' }] }),
  widget: () => ({ k: 'value', min: 0, max: 10, step: 1, display: 'numberline' }),
  truth: (i) => i.a + i.b,
  reveal: (i) => [{ k: 'point', at: [i.a + i.b, 0], role: 'truth' }],
  hints: (i) => [[{ k: 'point', at: [i.a, 0], role: 'hint' }], [{ k: 'arrow', from: [i.a, 0.3], to: [i.a + 1, 0.3], role: 'hint' }], [{ k: 'interval', a: i.a, b: 10, role: 'hint' }], [{ k: 'arrow', from: [i.a, 0.3], to: [i.a + i.b, 0.3], role: 'hint' }]],
  misconceptions: [{ test: (p, i) => p === i.a - i.b, hint: (i) => [{ k: 'arrow', from: [i.a, 0.5], to: [i.a + 1, 0.5], role: 'hint' }] }],
});

const att = (probe: string, concept: string, at: number, ok = true, extra: Partial<Attempt> = {}): Attempt =>
  ({ probe, concept, seed: 1, at, tries: 1, hintsSeen: 0, revealed: false, correct: ok, ms: 5000, review: false, ...extra });

describe('judging and the attempt runner', () => {
  it('judges values within half a step', () => {
    const i = { a: 2, b: 3 };
    expect(judge(addProbe, i, 5).ok).toBe(true);
    expect(judge(addProbe, i, 6).ok).toBe(false);
  });
  it('climbs the hint ladder, targets misconceptions, offers a detour, and logs reveals', () => {
    const run = new AttemptRunner(addProbe, 7, ['arith.number-line'], 0);
    const { a, b } = run.instance;
    const w1 = run.commit(a - b);                  // the subtraction mistake → targeted hint
    expect(w1.kind).toBe('wrong');
    const w2 = run.commit(99), w3 = run.commit(98), w4 = run.commit(97), w5 = run.commit(96);
    expect([w2, w3, w4, w5].every((v) => v.kind === 'wrong')).toBe(true);
    if (w5.kind === 'wrong') { expect(w5.level).toBe(5); expect(w5.detour).toBe('arith.number-line'); }
    expect(run.reveal().length).toBeGreaterThan(0);
    const at = run.toAttempt(60_000);
    expect(at.revealed).toBe(true);
    expect(unaided(at)).toBe(false);
  });
  it('a first-try success is unaided', () => {
    const run = new AttemptRunner(addProbe, 3);
    expect(run.commit(run.instance.a + run.instance.b).kind).toBe('correct');
    expect(unaided(run.toAttempt())).toBe(true);
  });
});

describe('learner model', () => {
  const concepts = [{ id: 'a', prereqs: [], order: 0 }, { id: 'b', prereqs: ['a'], order: 1 }];
  const probesOf = (c: string) => [`${c}/1`, `${c}/2`];
  const day = 86_400_000;
  it('unlocks on learned and masters only after a second day', () => {
    let s = conceptStates(concepts, probesOf, []);
    expect(s.get('a')!.status).toBe('frontier');
    expect(s.get('b')!.status).toBe('locked');
    const t = [att('a/1', 'a', 0), att('a/2', 'a', 1000)];
    s = conceptStates(concepts, probesOf, t);
    expect(s.get('a')!.status).toBe('learned');
    expect(s.get('b')!.status).toBe('frontier');
    s = conceptStates(concepts, probesOf, [...t, att('a/1', 'a', day), att('a/2', 'a', day + 5)]);
    expect(s.get('a')!.status).toBe('mastered');
  });
  it('hinted or revealed successes do not count; 3 reveals flag a concept', () => {
    const t = [att('a/1', 'a', 0, true, { hintsSeen: 2 }), att('a/2', 'a', 0, false, { revealed: true }), att('a/2', 'a', 1, false, { revealed: true }), att('a/2', 'a', 2, false, { revealed: true })];
    const s = conceptStates(concepts, probesOf, t);
    expect(s.get('a')!.status).toBe('frontier');
    expect(s.get('a')!.flagged).toBe(true);
  });
  it('plans new work in order and brings due reviews back', () => {
    expect(nextTask({ concepts, probesOf, attempts: [], cards: new Map(), now: 0 })).toEqual({ probe: 'a/1', concept: 'a', kind: 'new' });
    const t = [att('a/1', 'a', 0), att('a/2', 'a', 1)];
    const cards = new Map(t.map((x) => [x.probe, review(newCard(x.at), x)]));
    expect(nextTask({ concepts, probesOf, attempts: t, cards, now: 2 })!.concept).toBe('b');
    const later = nextTask({ concepts, probesOf, attempts: t, cards, now: 30 * day, recentNew: 3 });
    expect(later!.kind).toBe('review');
  });
  it('book order puts every prerequisite before its dependents and follows first use', () => {
    const cs = [
      { id: 'x.found', prereqs: [], book: [] },
      { id: 'x.late', prereqs: ['x.found'], book: [{ pages: [50] }] },
      { id: 'x.early', prereqs: ['x.found'], book: [{ pages: [20] }] },
    ];
    const o = bookOrder(cs);
    expect(o.get('x.found')!).toBeLessThan(o.get('x.early')!);
    expect(o.get('x.early')!).toBeLessThan(o.get('x.late')!);
  });
});
