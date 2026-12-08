// The store's side of the planner: record() folds lapses into early checks of dependents and
// persists every card it moved; Home's due count (dueNow) is the list the session serves first.
import { describe, it, expect, vi, beforeAll } from 'vitest';
import type { Attempt } from '@crucible/engine';

const saved = vi.hoisted(() => ({ cards: new Map<string, unknown>() }));
vi.mock('../src/store/db.ts', () => {
  const table = { add: async () => 1, toArray: async () => [], orderBy: () => ({ toArray: async () => [] }), get: async () => undefined, put: async () => undefined };
  const cards = { ...table, bulkPut: async (xs: { probe: string; card: unknown }[]) => { for (const x of xs) saved.cards.set(x.probe, x.card); } };
  return {
    DEFAULT_SETTINGS: { revealAfterHints: 0, dailyRevealBudget: null, lockOnReviews: false, holdToReveal: true },
    db: { attempts: table, cards, meta: table, transaction: async (...args: unknown[]) => (args.at(-1) as () => Promise<void>)() },
  };
});

const { record, getLearner, dueNow, plan, probesOf, loadLearner } = await import('../src/store/learner.ts');
const { dependents } = await import('../src/data.ts');

const DAY = 86_400_000, MIN = 60_000, t0 = Date.UTC(2027, 0, 4, 9);
const att = (probe: string, concept: string, at: number, extra: Partial<Attempt> = {}): Attempt =>
  ({ probe, concept, seed: 1, at, tries: 1, hintsSeen: 0, revealed: false, correct: true, ms: 5000, review: false, ...extra });

// addition and multiplication (which builds on addition alone)
const base = { id: 'arith.add' }, dep = 'arith.multiply';

describe('store: record and due reviews', () => {
  beforeAll(async () => {
    await loadLearner();
    vi.useFakeTimers();
    // learn both concepts on two days (fast unaided answers: cards go straight into review)
    for (const day of [0, 1]) {
      let at = t0 + day * DAY;
      for (const c of [base.id, dep]) for (const p of probesOf(c)) { vi.setSystemTime(at += MIN); await record(att(p, c, at)); }
    }
  });
  it('uses the real graph', () => {
    expect(dependents.get(base.id)).toContain(dep);
    expect(probesOf(base.id).length).toBeGreaterThan(0);
    expect(probesOf(dep).length).toBeGreaterThan(0);
  });
  it('a lapse demotes the concept and pulls a card of each learned dependent forward — persisted too', async () => {
    expect(getLearner().states.get(base.id)!.status).toBe('mastered');
    expect(getLearner().states.get(dep)!.status).toBe('mastered');
    const now = t0 + 3 * DAY;
    vi.setSystemTime(now);
    expect(dueNow(getLearner())).toEqual([]);
    saved.cards.clear();
    const probe = probesOf(base.id)[0]!;
    await record(att(probe, base.id, now, { revealed: true, correct: false, tries: 2, hintsSeen: 4, review: true }));
    expect(getLearner().states.get(base.id)).toMatchObject({ status: 'learned', slipping: true });
    const due = dueNow(getLearner());
    expect(due.map((d) => d.concept)).toEqual([dep]);              // one early check of the dependent
    expect([...saved.cards.keys()].sort()).toEqual([probe, due[0]!.probe].sort());
    // the session opens with it, and so does Home's "next"
    expect(plan(getLearner(), 0)).toMatchObject({ kind: 'review', concept: dep });
    vi.useRealTimers();
  });
});
