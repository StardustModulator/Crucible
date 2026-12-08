import { describe, it, expect } from 'vitest';
import { defineProbe, judge, judgeSketch, peakX, AttemptRunner, conceptStates, nextTask, bookOrder, newCard, review, unaided, credited, type Attempt, type Widget } from '../src/index.ts';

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

describe('sketch judging', () => {
  // a lopsided hump on [0, 6] (like σ_min as an elbow opens): zero at both ends, peak at x = 4.2
  const w: Extract<Widget, { k: 'sketch' }> = { k: 'sketch', from: 0, to: 6, samples: 25, yMin: 0, yMax: 2.2 };
  const xs = Array.from({ length: 25 }, (_, k) => (6 * k) / 24);
  const truth = xs.map((x) => 0.8 * Math.sin(Math.PI * (x / 6) ** 1.9) / 0.93);
  const top = Math.max(...truth);
  const symmetric = xs.map((x) => top * Math.sin((Math.PI * x) / 6));     // right height, peak at 3
  it('finds where a curve peaks, a flat top at its middle', () => {
    expect(peakX(w, truth)).toBeGreaterThan(3.9);
    expect(peakX(w, symmetric)).toBeCloseTo(3, 5);
    expect(peakX(w, xs.map((x) => (x >= 2 && x <= 4 ? 1 : 0)))).toBeCloseTo(3, 5);
  });
  it('the default RMS judge passes a symmetric hump of the right height; a peak check fails it', () => {
    expect(judgeSketch(w, symmetric, truth).ok).toBe(true);
    expect(judgeSketch(w, symmetric, truth, { peak: 0.5 }).ok).toBe(false);
    expect(judgeSketch(w, truth, truth, { peak: 0.5 })).toEqual({ ok: true, err: 0 });
    // a sketch a little off but peaking in the right place still passes
    expect(judgeSketch(w, truth.map((y) => y * 0.9 + 0.05), truth, { peak: 0.5 }).ok).toBe(true);
    // the RMS tolerance still applies with a peak check
    expect(judgeSketch(w, truth.map((y) => y + 0.5), truth, { peak: 0.5 }).ok).toBe(false);
  });
  it('is the default judge of a sketch probe', () => {
    const probe = defineProbe<{ k: number }, number[]>({
      id: 'x.y/sketch', concept: 'x.y', pattern: 'sketch-curve', difficulty: 1, generate: () => ({ k: 1 }),
      scene: () => ({ dim: 2, view: [0, 0, 6, 2.2], els: [] }), widget: () => w, truth: () => truth, reveal: () => [], hints: () => [[], [], [], []],
    });
    expect(judge(probe, { k: 1 }, symmetric)).toEqual(judgeSketch(w, symmetric, truth));
  });
});

describe('leaving a task partway', () => {
  it('keeps wrong tries and hints as an unsolved attempt, so a quick unaided solve after it does not count', () => {
    const run = new AttemptRunner(addProbe, 7, [], 0);
    expect(run.leave(1000)).toBeNull();                       // nothing tried: nothing to keep
    run.commit(99);
    const left = run.leave(30_000)!;
    expect(left).toMatchObject({ probe: 'arith.add/hop', tries: 1, hintsSeen: 1, correct: false, revealed: false, left: true, ms: 30_000 });
    expect(unaided(left)).toBe(false);
    const again = att('arith.add/hop', 'arith.add', 60_000);
    expect(credited([left, again])).toEqual([false, false]);
    expect(credited([again])).toEqual([true]);
    // a finished attempt is recorded by onFinish, never again on the way out
    run.commit(run.instance.a + run.instance.b);
    expect(run.leave(90_000)).toBeNull();
    const shown = new AttemptRunner(addProbe, 8, [], 0); shown.commit(99); shown.reveal();
    expect(shown.leave(1)).toBeNull();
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
