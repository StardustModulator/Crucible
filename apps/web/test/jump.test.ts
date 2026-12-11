// Jumping in through the store: "start here" persists what it took as known and the chapter route,
// the planner then serves the start point, the counts never treat "known" as "learned", "Not yet"
// opens one idea again, and undo restores exactly the state before the jump — also after a reload.
import { describe, it, expect, vi } from 'vitest';

const meta = vi.hoisted(() => new Map<string, unknown>());
vi.mock('../src/store/db.ts', () => {
  const table = { add: async () => 1, toArray: async () => [], orderBy: () => ({ toArray: async () => [] }), get: async () => undefined, put: async () => undefined, bulkPut: async () => undefined };
  const m = { ...table, get: async (key: string) => (meta.has(key) ? { key, value: structuredClone(meta.get(key)) } : undefined), put: async (x: { key: string; value: unknown }) => { meta.set(x.key, structuredClone(x.value)); } };
  return {
    DEFAULT_SETTINGS: { revealAfterHints: 0, dailyRevealBudget: null, lockOnReviews: false, holdToReveal: true },
    db: { attempts: table, cards: table, meta: m, transaction: async (...args: unknown[]) => (args.at(-1) as () => Promise<void>)() },
  };
});

const { loadLearner, getLearner, startAt, undoJump, setKnown, plan, routeLeft, skipCount, ASSUMED_KEY, ROUTE_KEY } = await import('../src/store/learner.ts');
const { ancestors } = await import('../src/data.ts');

const X = 'rigid.rotation-matrix';

describe('jumping in (store)', () => {
  it('start here: everything beneath is known, the start is next, and it survives a reload', async () => {
    await loadLearner();
    expect(plan(getLearner(), 0)!.concept).toMatch(/^arith\./);          // a new learner starts at 1 + 1
    expect(skipCount(getLearner(), [X])).toBe(ancestors(X).size);
    await startAt('2', [X]);
    const L = getLearner();
    for (const a of ancestors(X)) expect(L.states.get(a)!.status).toBe('assumed');
    expect(L.states.get(X)!.status).toBe('frontier');
    expect(plan(L, 0)!.concept).toBe(X);
    expect(routeLeft(L)[0]).toBe(X);
    expect([...L.states.values()].filter((s) => s.status === 'learned' || s.status === 'mastered')).toHaveLength(0);   // known ≠ learned
    expect((meta.get(ASSUMED_KEY) as string[]).length).toBe(ancestors(X).size);
    expect(meta.get(ROUTE_KEY)).toEqual({ chapter: '2', pin: [X] });
    await loadLearner();                                                    // a reload reads it all back
    expect(getLearner().route).toEqual({ chapter: '2', pin: [X] });
    expect(plan(getLearner(), 0)!.concept).toBe(X);
  });

  it('"Not yet" opens one idea again; undo restores the state before the jump', async () => {
    const p = [...ancestors(X)].find((a) => getLearner().states.get(a)!.status === 'assumed')!;
    await setKnown(p, false);
    expect(getLearner().states.get(p)!.status).not.toBe('assumed');
    await undoJump();
    const L = getLearner();
    expect(L.route).toBeNull();
    expect(L.jumps).toHaveLength(0);
    expect([...L.assumed]).toEqual([]);
    expect(plan(L, 0)!.concept).toMatch(/^arith\./);
  });
});
