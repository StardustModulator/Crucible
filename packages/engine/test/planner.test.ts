// The planner and the learner model over time: reviews first, a backlog that stays bounded,
// cooldown after hints, lapses that demote and propagate, every probe reachable, warm-ups that aim low.
import { describe, it, expect } from 'vitest';
import { rng } from '@crucible/math';
import { State } from 'ts-fsrs';
import {
  defineProbe, AttemptRunner, conceptStates, nextTask, nextTaskAt, foldAttempt, dueReviews, credited, coolingDown, solvedProbes, COOLDOWN_MS,
  warmupOrder, newPerReview, dayOf, REVIEW_HOLD, COOLDOWN_TASKS, type Attempt, type ConceptInfo, type ReviewCard, type PlanInput,
} from '../src/index.ts';

const MIN = 60_000, DAY = 86_400_000;
const att = (probe: string, at: number, extra: Partial<Attempt> = {}): Attempt =>
  ({ probe, concept: probe.split('/')[0]!, seed: 1, at, tries: 1, hintsSeen: 0, revealed: false, correct: true, ms: 12_000, review: false, ...extra });
const hinted = { tries: 2, hintsSeen: 1 }, shown = { revealed: true, correct: false, tries: 3, hintsSeen: 4 };
/** Fold attempts in order, as the app does. */
const foldAll = (attempts: Attempt[], dependentsOf: (c: string) => readonly string[] = () => [], probesOf: (c: string) => readonly string[] = () => []) => {
  let cards = new Map<string, ReviewCard>();
  attempts.forEach((a, i) => { cards = foldAttempt(cards, attempts.slice(0, i), a, dependentsOf, probesOf); });
  return cards;
};

// a — b — c in a chain, plus d (also on a). Three probes each; c has four.
const concepts: ConceptInfo[] = [
  { id: 'a', prereqs: [], order: 0 }, { id: 'b', prereqs: ['a'], order: 1 }, { id: 'c', prereqs: ['b'], order: 2 }, { id: 'd', prereqs: ['a'], order: 3 },
];
const probesOf = (c: string) => (c === 'c' ? ['c/1', 'c/2', 'c/3', 'c/4'] : [`${c}/1`, `${c}/2`, `${c}/3`]);
const dependentsOf = (c: string) => concepts.filter((x) => x.prereqs.includes(c)).map((x) => x.id);
const learn = (c: string, at: number) => probesOf(c).slice(0, 3).map((p, i) => att(p, at + i * MIN));
const plan = (attempts: Attempt[], cards: ReadonlyMap<string, ReviewCard>, now: number, extra: Partial<PlanInput> = {}) =>
  nextTask({ concepts, probesOf, attempts, cards, now, ...extra });

describe('cooldown after help (#2)', () => {
  it(`an unaided solve right after a hinted try does not count until ${COOLDOWN_TASKS} other tasks have passed`, () => {
    const t0 = 0;
    const soon = [att('a/1', t0, hinted), att('a/1', t0 + MIN)];
    expect(credited(soon)).toEqual([false, false]);
    const spaced = [att('a/1', t0, hinted), att('a/2', t0 + MIN), att('a/3', t0 + 2 * MIN), att('b/1', t0 + 3 * MIN), att('a/1', t0 + 4 * MIN)];
    expect(credited(spaced).at(-1)).toBe(true);
    expect(solvedProbes(soon)).toEqual(new Set());
    expect(solvedProbes(spaced)).toEqual(new Set(['a/1', 'a/2', 'a/3', 'b/1']));
    const twoBetween = [att('a/1', t0, hinted), att('a/2', t0 + MIN), att('a/3', t0 + 2 * MIN), att('a/1', t0 + 3 * MIN)];
    expect(credited(twoBetween).at(-1)).toBe(false);
    // an hour later it counts whatever came between
    expect(credited([att('a/1', t0, hinted), att('a/1', t0 + 61 * MIN)]).at(-1)).toBe(true);
    expect(conceptStates(concepts, probesOf, [...soon, att('a/2', 2 * MIN), att('a/3', 3 * MIN)]).get('a')!.status).toBe('frontier');
    expect(coolingDown(soon.slice(0, 1), MIN)).toEqual(new Set(['a/1']));
  });
  it('never serves the probe just tried again straight away, even when it is the only one left', () => {
    // a/2 and a/3 solved; a/1 just needed hints: it is the only unsolved probe of the only frontier concept
    const attempts = [att('a/2', 0), att('a/3', MIN), att('a/1', 2 * MIN, hinted)];
    const t = plan(attempts, foldAll(attempts), 3 * MIN, { sessionNew: 3 })!;
    expect(t.probe).not.toBe('a/1');
    expect(t.concept).toBe('a');            // a solved sibling fills the gap
    // a due review is preferred over repeating
    const withB = [...learn('a', 0), att('b/2', DAY), att('b/3', DAY + MIN), att('b/1', DAY + 2 * MIN, hinted)];
    const cards = foldAll(withB);
    const r = plan(withB, cards, DAY + 3 * MIN, { sessionNew: 3, recentNew: 0 })!;
    expect(r).toMatchObject({ kind: 'review', concept: 'a' });
    // after the cooldown the hinted probe comes back, and solving it then counts
    const later = [...attempts, att('a/2', 3 * MIN), att('a/3', 4 * MIN), att('a/2', 5 * MIN)];
    expect(plan(later, foldAll(later), 6 * MIN, { sessionNew: 6 })!.probe).toBe('a/1');
    expect(conceptStates(concepts, probesOf, [...later, att('a/1', 6 * MIN)]).get('a')!.status).toBe('learned');
  });
  it("yesterday's last task still opens today's session when it is the review due", () => {
    // a mastered; the last task of the day before was a failed review of a/1, the only card due now
    const attempts = [...learn('a', 0), ...learn('a', DAY), att('a/1', 5 * DAY, { ...shown, review: true })];
    const cards = new Map([...foldAll(attempts)].filter(([p]) => p === 'a/1'));
    const states = conceptStates(concepts, probesOf, attempts);
    expect(dueReviews(cards, attempts, states, 7 * DAY).map((d) => d.probe)).toEqual(['a/1']);
    expect(plan(attempts, cards, 7 * DAY)).toEqual({ probe: 'a/1', concept: 'a', kind: 'review' });
    // within the same sitting it is still never served twice in a row
    expect(plan(attempts, cards, 5 * DAY + 2 * MIN)?.probe).not.toBe('a/1');
  });
});

describe('due reviews (#1, #16)', () => {
  it('counts only cards of learned or mastered concepts — the same list the planner serves', () => {
    const attempts = [...learn('a', 0), att('b/1', 5 * MIN, shown)];   // b/1 failed while b is still new
    const cards = foldAll(attempts);
    const states = conceptStates(concepts, probesOf, attempts);
    const now = 30 * DAY;
    expect([...cards.values()].filter((c) => new Date(c.due).getTime() <= now)).toHaveLength(4);
    expect(dueReviews(cards, attempts, states, now).map((d) => d.probe).sort()).toEqual(['a/1', 'a/2', 'a/3']);
  });
  it('a probe of a concept not yet mastered is checked the next day, whatever its card says', () => {
    // a learned on day 0; a/1 then passes only with hints on day 1, so FSRS pushes it days out
    const fast = { ms: 5000 };   // Easy: the cards go straight to review, days out
    const attempts = [att('a/1', 0, fast), att('a/2', MIN, fast), att('a/3', 2 * MIN, fast), att('a/2', DAY, fast), att('a/3', DAY + MIN, fast), att('a/1', DAY + 2 * MIN, hinted)];
    const cards = foldAll(attempts);
    const states = conceptStates(concepts, probesOf, attempts);
    expect(states.get('a')!.status).toBe('learned');
    expect(new Date(cards.get('a/1')!.due).getTime()).toBeGreaterThan(2 * DAY + MIN);
    expect(dueReviews(cards, attempts, states, DAY + 3 * MIN).map((d) => d.probe)).toEqual([]);       // not the same day
    expect(dueReviews(cards, attempts, states, 2 * DAY).map((d) => d.probe)).toEqual(['a/1']);        // the next day
  });
  it('the ledger grows with the log and matches a fresh read', () => {
    const log: Attempt[] = [att('a/1', 0, hinted), att('a/2', MIN)];
    expect(credited(log)).toEqual([false, true]);
    log.push(att('a/3', 2 * MIN), att('b/1', 3 * MIN), att('a/1', 4 * MIN));
    expect(credited(log)).toEqual([false, true, true, true, true]);
    expect(credited([...log])).toEqual(credited(log));
  });
  it('a session opens with the reviews that are due, then mixes them in more often as the backlog grows', () => {
    const attempts = [...learn('a', 0)];
    const cards = foldAll(attempts);
    expect(plan(attempts, cards, 30 * DAY)!.kind).toBe('review');                         // opening
    expect(plan(attempts, cards, 30 * DAY, { sessionNew: 1, recentNew: 1 })!.kind).toBe('new');
    expect(plan(attempts, cards, 30 * DAY, { sessionNew: 3, recentNew: 3 })!.kind).toBe('review');
    expect([0, 1, 4, 5, 9, 10, 19, REVIEW_HOLD, 200].map(newPerReview)).toEqual([3, 3, 3, 2, 2, 1, 1, 0, 0]);
  });
  it(`new material pauses while ${REVIEW_HOLD} or more reviews are due`, () => {
    // 21 concepts in a row, 7 learned a month ago (21 cards due), the rest new
    const cs: ConceptInfo[] = Array.from({ length: 21 }, (_, i) => ({ id: `k${i}`, prereqs: i ? [`k${i - 1}`] : [], order: i }));
    const pr = (c: string) => [`${c}/1`, `${c}/2`, `${c}/3`];
    const attempts = cs.slice(0, 7).flatMap((c, i) => pr(c.id).map((p, j) => att(p, (i * 3 + j) * MIN)));
    const cards = foldAll(attempts);
    const t = nextTask({ concepts: cs, probesOf: pr, attempts, cards, now: 30 * DAY, sessionNew: 5, recentNew: 0 })!;
    expect(t.kind).toBe('review');
    const few = new Map([...cards].slice(0, 4));
    expect(nextTask({ concepts: cs, probesOf: pr, attempts, cards: few, now: 30 * DAY, sessionNew: 5, recentNew: 0 })!.kind).toBe('new');
  });
});

describe('lapses (#3)', () => {
  const masteredA = [...learn('a', 0), ...learn('a', DAY)];
  it('a failed or shown review demotes a mastered concept to learned and marks it slipping, until solved again', () => {
    expect(conceptStates(concepts, probesOf, masteredA).get('a')).toMatchObject({ status: 'mastered', slipping: false });
    for (const how of [shown, { correct: false, tries: 3 }]) {
      const failed = [...masteredA, att('a/2', 20 * DAY, { ...how, review: true })];
      expect(conceptStates(concepts, probesOf, failed).get('a')).toMatchObject({ status: 'learned', slipping: true });
      expect(conceptStates(concepts, probesOf, failed).get('b')!.status).toBe('frontier');  // dependents stay open
      const back = [...failed, att('a/1', 21 * DAY), att('a/3', 21 * DAY + MIN), att('b/1', 21 * DAY + 2 * MIN), att('a/2', 21 * DAY + 3 * MIN, { review: true })];
      expect(conceptStates(concepts, probesOf, back).get('a')).toMatchObject({ status: 'mastered', slipping: false });
    }
    // a hinted review is not a lapse
    expect(conceptStates(concepts, probesOf, [...masteredA, att('a/2', 20 * DAY, { ...hinted, review: true })]).get('a')!.status).toBe('mastered');
  });
  it('schedules one card of each learned direct dependent for an early check', () => {
    const base = [...learn('a', 0), ...learn('b', 10 * MIN), ...learn('d', 20 * MIN), ...learn('a', DAY), ...learn('b', DAY + 10 * MIN), ...learn('d', DAY + 20 * MIN)];
    const cards = foldAll(base, dependentsOf, probesOf);
    const at = 3 * DAY;
    const before = dueReviews(cards, base, conceptStates(concepts, probesOf, base), at);
    expect(before).toEqual([]);
    const fail = att('a/1', at, { ...shown, review: true });
    const after = foldAttempt(cards, base, fail, dependentsOf, probesOf);
    const all = [...base, fail];
    const due = dueReviews(after, all, conceptStates(concepts, probesOf, all), at);
    expect(due.map((d) => d.probe)).toEqual(['b/1', 'd/1']);       // one card of b and one of d, right away
    expect(after.get('a/1')!.state).toBe(State.Relearning);         // the failed card itself relearns
    expect(dueReviews(after, all, conceptStates(concepts, probesOf, all), at + 10 * MIN).map((d) => d.concept).sort()).toEqual(['a', 'b', 'd']);
    // a dependent checked within the last day is left alone
    const checkedB = [...base, att('b/2', at - 60 * MIN, { review: true })];
    const c2 = foldAll(checkedB, dependentsOf, probesOf);
    const fail2 = att('a/1', at, { ...shown, review: true });
    const all2 = [...checkedB, fail2];
    expect(dueReviews(foldAttempt(c2, checkedB, fail2, dependentsOf, probesOf), all2, conceptStates(concepts, probesOf, all2), at).map((d) => d.probe)).toEqual(['d/1']);
    // a first failure on a never-solved probe is not a lapse: nothing else moves
    const fresh = foldAttempt(cards, base, att('c/1', at, shown), dependentsOf, probesOf);
    expect([...fresh].filter(([p, c]) => p !== 'c/1' && c !== cards.get(p))).toEqual([]);
  });
});

describe('when nothing can be served now', () => {
  // the end of the book: one concept, learned; the only review due is the probe just shown
  const one: ConceptInfo[] = [{ id: 'a', prereqs: [], order: 0 }];
  const at = (attempts: Attempt[], now: number) => ({ concepts: one, probesOf, attempts, cards: foldAll(attempts), now });
  it('says when the review resting after its last try comes back', () => {
    const attempts = [...learn('a', 0), att('a/2', DAY), att('a/3', DAY + MIN), att('a/1', DAY + 2 * MIN, { ...shown, review: true })];
    const now = DAY + 20 * MIN, inp = at(attempts, now);
    const states = conceptStates(one, probesOf, attempts);
    expect(dueReviews(inp.cards, attempts, states, now).map((d) => d.probe)).toEqual(['a/1']);   // Home counts it …
    expect(nextTask(inp)).toBeNull();                                                              // … but it rests first
    const w = nextTaskAt(inp)!;
    expect(w).toBe(DAY + 2 * MIN + COOLDOWN_MS);
    expect(nextTask({ ...inp, now: w })).toEqual({ probe: 'a/1', concept: 'a', kind: 'review' });
    expect(nextTask({ ...inp, now: w - 1 })).toBeNull();
  });
  it('is now when there is a task, and the first card coming due when nothing is due', () => {
    const attempts = [...learn('a', 0), ...learn('a', DAY)];
    expect(nextTaskAt(at([], 5))).toBe(5);                                        // a task now: now
    const now = DAY + 10 * MIN, inp = at(attempts, now);                          // mastered, nothing due yet
    expect(nextTask(inp)).toBeNull();
    const w = nextTaskAt(inp)!;
    expect(w).toBe(Math.min(...[...inp.cards.values()].map((c) => new Date(c.due).getTime())));
    expect(nextTask({ ...inp, now: w })?.kind).toBe('review');
    expect(nextTaskAt({ concepts: one, probesOf: () => [], attempts: [], cards: new Map(), now })).toBeNull();   // nothing ever comes back
  });
});

describe('every probe is reachable (#14)', () => {
  it('a due card of a learned concept brings a sibling never tried first', () => {
    const attempts = [...learn('a', 0), ...learn('b', 5 * MIN), ...learn('c', 10 * MIN)];
    const onlyC = (m: Map<string, ReviewCard>) => new Map([...m].filter(([p]) => p.startsWith('c/')));
    const t = plan(attempts, onlyC(foldAll(attempts)), 40 * DAY)!;
    expect(t).toEqual({ probe: 'c/4', concept: 'c', kind: 'review' });
    const after = [...attempts, att('c/4', 40 * DAY, { review: true })];
    const t2 = plan(after, onlyC(foldAll(after)), 40 * DAY + MIN)!;
    expect(t2.kind).toBe('review');
    expect(t2.probe).not.toBe('c/4');
  });
});

describe('warm-up target (#15)', () => {
  it('the detour goes to the weakest prerequisite, falling back to the first', () => {
    const cs: ConceptInfo[] = [{ id: 'p', prereqs: [], order: 0 }, { id: 'q', prereqs: [], order: 1 }, { id: 'r', prereqs: ['p', 'q'], order: 2 }];
    const pr = (c: string) => [`${c}/1`, `${c}/2`, `${c}/3`];
    const learnX = (c: string, at: number) => pr(c).map((p, i) => att(p, at + i * MIN));
    const states = conceptStates(cs, pr, [...learnX('p', 0), ...learnX('p', DAY), ...learnX('q', 0)]);
    expect(states.get('p')!.status).toBe('mastered');
    expect(warmupOrder(['p', 'q'], states)).toEqual(['q', 'p']);
    expect(warmupOrder(['p', 'q'], new Map())).toEqual(['p', 'q']);
    const slipping = conceptStates(cs, pr, [...learnX('p', 0), ...learnX('p', DAY), ...learnX('q', 0), ...learnX('q', DAY), att('q/1', 2 * DAY, shown)]);
    expect(warmupOrder(['p', 'q'], slipping)).toEqual(['q', 'p']);
    // the runner offers the first of the list it is given
    const probe = defineProbe<{ a: number }, number>({
      id: 'r/1', concept: 'r', pattern: 'set-value', difficulty: 1, generate: () => ({ a: 1 }),
      scene: () => ({ dim: 2, view: [0, -1, 11, 1], els: [] }), widget: () => ({ k: 'value', min: 0, max: 10, step: 1, display: 'numberline' }),
      truth: (i) => i.a, reveal: () => [], hints: () => [[], [], [], []],
    });
    const run = new AttemptRunner(probe, 1, warmupOrder(['p', 'q'], states), 0);
    let v; for (let k = 0; k < 5; k++) v = run.commit(9);
    expect(v).toMatchObject({ level: 5, detour: 'q' });
  });
});

// ───────────── 60 days of a realistic learner ─────────────
// A synthetic book: 600 concepts, each building on one or two recent ones (like chapters), mostly
// three probes (every 10th has four, every 17th two). The learner does 30 tasks a day, one session
// a day, and answers like a real student: new probes 60% unaided (some fast), 30% after hints,
// 10% shown; a probe they once solved they recall with the FSRS forgetting curve, and when they do
// not, they need hints (60%) or fail / show the answer (40%). Ratings and card updates are the app's
// own (rate, foldAttempt with decay propagation), and the planner alone picks every task.
describe('60 days × 30 tasks (#1)', () => {
  const N = 600, r = rng(11);
  const cs: ConceptInfo[] = Array.from({ length: N }, (_, i) => {
    const pre = new Set<string>();
    if (i > 0) pre.add(`s${r.int(Math.max(0, i - 8), i - 1)}`);
    if (i > 1 && r.uniform(0, 1) < 0.5) pre.add(`s${r.int(Math.max(0, i - 40), i - 1)}`);
    return { id: `s${i}`, prereqs: [...pre], order: i };
  });
  const nProbes = (i: number) => (i % 17 === 5 ? 2 : i % 10 === 3 ? 4 : 3);
  const pr = (c: string) => Array.from({ length: nProbes(Number(c.slice(1))) }, (_, k) => `${c}/${k + 1}`);
  const deps = new Map<string, string[]>();
  for (const c of cs) for (const p of c.prereqs) (deps.get(p) ?? deps.set(p, []).get(p)!).push(c.id);
  const depOf = (c: string) => deps.get(c) ?? [];
  // FSRS forgetting curve (power law with the FSRS-4.5 constants)
  const recall = (c: ReviewCard | undefined, now: number) => {
    if (!c || c.state === State.New || !c.last_review) return 0.9;
    const t = Math.max(0, (now - new Date(c.last_review).getTime()) / DAY);
    return (1 + (19 / 81) * (t / Math.max(0.1, c.stability))) ** -0.5;
  };

  it('keeps the next-morning backlog bounded while new learning keeps moving', () => {
    const DAYS = 60, PER_DAY = 30, t0 = Date.UTC(2027, 0, 4, 16);
    const attempts: Attempt[] = [];
    let cards = new Map<string, ReviewCard>();
    const knew = new Set<string>();
    const rows: { day: number; newT: number; rev: number; dueNext: number; learned: number; mastered: number }[] = [];
    let repeats = 0;
    for (let day = 0; day < DAYS; day++) {
      let now = t0 + day * DAY, recentNew = 0, sessionNew = 0, newT = 0, rev = 0;
      for (let k = 0; k < PER_DAY; k++) {
        const t = nextTask({ concepts: cs, probesOf: pr, attempts, cards, now, recentNew, sessionNew });
        if (!t) break;
        if (t.probe === attempts.at(-1)?.probe && dayOf(attempts.at(-1)!.at) === dayOf(now)) repeats++;   // twice in a row, same sitting
        const u = r.uniform(0, 1), fast = r.uniform(0, 1) < 0.25;
        const pOk = knew.has(t.probe) ? recall(cards.get(t.probe), now) : 0.6;
        const pHint = knew.has(t.probe) ? 0.6 : 0.75;
        const out: Partial<Attempt> = u < pOk ? { ms: fast ? 6000 : 14_000 }
          : u < pOk + (1 - pOk) * pHint ? { tries: r.int(2, 3), hintsSeen: r.int(1, 2), ms: 40_000 }
          : r.uniform(0, 1) < 0.5 ? { ...shown, ms: 60_000 } : { correct: false, tries: 3, hintsSeen: 3, ms: 60_000 };
        const a: Attempt = { ...att(t.probe, now, out), concept: t.concept, review: t.kind === 'review' };
        cards = foldAttempt(cards, attempts, a, depOf, pr);
        attempts.push(a);
        if (credited(attempts).at(-1)) knew.add(a.probe);
        if (t.kind === 'review') { rev++; recentNew = 0; } else { newT++; recentNew++; sessionNew++; }
        now += MIN + a.ms;
      }
      const states = conceptStates(cs, pr, attempts);
      const vals = [...states.values()];
      rows.push({
        day, newT, rev, dueNext: dueReviews(cards, attempts, states, t0 + (day + 1) * DAY).length,
        learned: vals.filter((s) => s.status === 'learned' || s.status === 'mastered').length, mastered: vals.filter((s) => s.status === 'mastered').length,
      });
    }
    if (process.env.SIMLOG) for (const row of rows) console.log(JSON.stringify(row));
    const end = rows.at(-1)!;
    // Bound: never more than one day's worth of tasks due the next morning, so a single session can always clear it.
    expect(Math.max(...rows.map((x) => x.dueNext))).toBeLessThanOrEqual(PER_DAY);
    // (With this seed the worst morning has 23 due; an audit simulation of the previous planner reached 869 by day 59.)
    // New learning keeps moving: every 10-day window learns at least 10 more concepts (15 or more with this seed).
    for (let d = 10; d < DAYS; d += 10) expect(rows[d + 9]!.learned - rows[d - 1]!.learned).toBeGreaterThanOrEqual(10);
    expect(end.learned).toBeGreaterThanOrEqual(100);
    // and what is learned sticks: most learned concepts are mastered (about 98% with this seed)
    expect(end.mastered / end.learned).toBeGreaterThan(0.8);
    expect(repeats).toBe(0);
  }, 120_000);
});

describe('starting further up: assumed concepts and a scoped planner', () => {
  it('an assumed concept unlocks what is built on it, is never served, and is not learned', () => {
    const st = conceptStates(concepts, probesOf, [], new Set(['a']));
    expect(st.get('a')!.status).toBe('assumed');
    expect(st.get('b')!.status).toBe('frontier');
    expect(st.get('d')!.status).toBe('frontier');
    expect(plan([], new Map(), 0, { assumed: new Set(['a']) })!.concept).toBe('b');
  });
  it('solving an assumed concept for real makes it learned', () => {
    expect(conceptStates(concepts, probesOf, learn('a', 0), new Set(['a'])).get('a')!.status).toBe('learned');
  });
  it('without assumed and scope nothing changes', () => {
    expect(conceptStates(concepts, probesOf, [])).toEqual(conceptStates(concepts, probesOf, [], new Set()));
    expect(plan([], new Map(), 0)!.concept).toBe('a');
  });
  it('new material comes only from the scope, in scope order (the start point first)', () => {
    const assumed = new Set(['a']);
    // d is ready and earlier in scope than b: served first, although b is earlier in book order
    expect(plan([], new Map(), 0, { assumed, scope: ['d', 'b', 'c'] })!.concept).toBe('d');
    // a concept outside the scope is never served as new, even when it is the only one ready
    expect(plan([], new Map(), 0, { assumed, scope: ['c'] })).toBeNull();
    // the scope skips what is not ready yet: c waits for b
    expect(plan([], new Map(), 0, { assumed, scope: ['c', 'b'] })!.concept).toBe('b');
  });
  it('reviews are never scoped', () => {
    const attempts = learn('a', 0), cards = foldAll(attempts);
    const t = plan(attempts, cards, 3 * DAY, { scope: ['d'] })!;
    expect(t).toMatchObject({ kind: 'review', concept: 'a' });
  });
});
