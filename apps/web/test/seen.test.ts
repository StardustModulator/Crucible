// The seen-widgets record: kept in `meta` (so it rides along in every backup), restored on load,
// and seeded from the probes already attempted.
import { describe, it, expect, vi } from 'vitest';
import type { Attempt } from '@crucible/engine';

const meta = vi.hoisted(() => new Map<string, unknown>());
const attempts = vi.hoisted(() => ({ rows: [] as unknown[] }));
vi.mock('../src/store/db.ts', () => {
  const table = { add: async () => 1, toArray: async () => [], orderBy: () => ({ toArray: async () => attempts.rows }), get: async () => undefined, put: async () => undefined, bulkPut: async () => undefined };
  return {
    DEFAULT_SETTINGS: { revealAfterHints: 0, dailyRevealBudget: null, lockOnReviews: false, holdToReveal: true },
    db: {
      attempts: table, cards: table,
      meta: { ...table, get: async (key: string) => (meta.has(key) ? { key, value: meta.get(key) } : undefined), put: async (r: { key: string; value: unknown }) => { meta.set(r.key, r.value); }, toArray: async () => [...meta].map(([key, value]) => ({ key, value })) },
      transaction: async (...args: unknown[]) => (args.at(-1) as () => Promise<void>)(),
    },
  };
});

const { loadLearner, getLearner, markSeen, kindsTried, record, SEEN_KEY } = await import('../src/store/learner.ts');
const { db } = await import('../src/store/db.ts');

const att = (probe: string, seed = 1): Attempt =>
  ({ probe, concept: probe.split('/')[0]!, seed, at: 1, tries: 1, hintsSeen: 0, revealed: false, correct: true, ms: 5000, review: false });

describe('seen widget kinds', () => {
  it('start empty for a new learner', async () => {
    await loadLearner();
    expect([...getLearner().seen]).toEqual([]);
  });
  it('markSeen persists the kind in meta (part of every backup) and survives a reload', async () => {
    await markSeen('sketch');
    await markSeen('pick');
    await markSeen('pick');
    expect(meta.get(SEEN_KEY)).toEqual(['pick', 'sketch']);
    expect((await db.meta.toArray()).map((r: { key: string }) => r.key)).toContain(SEEN_KEY);
    await loadLearner();                                  // a reload (or a restored backup) reads it back
    expect([...getLearner().seen].sort()).toEqual(['pick', 'sketch']);
  });
  it('probes already attempted count as seen (progress from before the record)', async () => {
    expect([...kindsTried([att('arith.add/hop'), att('arith.add/piles'), att('arith.add/hop', 9)])].sort()).toEqual(['count', 'numberline']);
    expect([...kindsTried([att('no.such/probe')])]).toEqual([]);
    attempts.rows = [att('arith.add/piles')];
    await loadLearner();
    expect([...getLearner().seen].sort()).toEqual(['count', 'pick', 'sketch']);
  });
  it('a recorded attempt retires its kind at once (an order checked as shown, never touched)', async () => {
    attempts.rows = []; meta.clear();
    await loadLearner();
    expect(getLearner().seen.has('order')).toBe(false);
    await record(att('arith.compare/order'));
    expect(getLearner().seen.has('order')).toBe(true);
    expect(getLearner().attempts).toHaveLength(1);
  });
});
