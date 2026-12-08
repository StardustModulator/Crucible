// The whole course, end to end: simulated learners start at addition and follow the planner,
// day after day, with nothing but the planner choosing what comes next. Every concept that has
// probes must end up mastered, and nothing may ever be served before its prerequisites.
import { describe, it, expect } from 'vitest';
import { load } from '../../content/src/graph.ts';
import { bookOrder, conceptStates, nextTask, foldAttempt, passable, type Attempt, type ConceptInfo, type ReviewCard } from '@crucible/engine';
import { rng } from '@crucible/math';
import { probeIdsOf } from '../src/index.ts';

const g = load();
const order = bookOrder(g.concepts);
const curriculum: ConceptInfo[] = g.concepts.map((c) => ({ id: c.id, prereqs: c.prereqs, order: order.get(c.id) ?? 1e9 }));
const byId = new Map(curriculum.map((c) => [c.id, c]));
const dependents = new Map<string, string[]>();
for (const c of curriculum) for (const p of c.prereqs) (dependents.get(p) ?? dependents.set(p, []).get(p)!).push(c.id);
const dependentsOf = (c: string) => dependents.get(c) ?? [];
const DAY = 86_400_000;

interface Learner { name: string; tasksPerDay: number; outcome: (r: ReturnType<typeof rng>) => Pick<Attempt, 'tries' | 'hintsSeen' | 'revealed' | 'correct' | 'ms'> }
const perfect: Learner = { name: 'a learner who is always right first try', tasksPerDay: 200, outcome: () => ({ tries: 1, hintsSeen: 0, revealed: false, correct: true, ms: 5000 }) };
const struggling: Learner = {
  name: 'a learner who is wrong 40% of the time and sometimes shows the answer', tasksPerDay: 200,
  outcome: (r) => {
    const u = r.uniform(0, 1);
    if (u < 0.6) return { tries: 1, hintsSeen: 0, revealed: false, correct: true, ms: 12000 };
    if (u < 0.9) return { tries: r.int(2, 4), hintsSeen: r.int(1, 4), revealed: false, correct: true, ms: 40000 };
    return { tries: 3, hintsSeen: 4, revealed: true, correct: false, ms: 60000 };
  },
};

function simulate(L: Learner, maxDays: number) {
  const r = rng(7);
  const attempts: Attempt[] = [];
  let cards = new Map<string, ReviewCard>();
  const violations: string[] = [];
  let now = Date.UTC(2027, 0, 4, 9), day = 0, recentNew = 0;
  for (; day < maxDays; day++) {
    let done = 0, sessionNew = 0;   // one session a day, as in the app
    recentNew = 0;
    for (; done < L.tasksPerDay; done++) {
      const t = nextTask({ concepts: curriculum, probesOf: probeIdsOf, attempts, cards, now, recentNew, sessionNew });
      if (!t) break;
      if (t.kind === 'new') {
        const states = conceptStates(curriculum, probeIdsOf, attempts);
        for (const p of byId.get(t.concept)!.prereqs) if (byId.has(p) && !passable(states.get(p)?.status)) violations.push(`${t.concept} served before ${p}`);
      }
      const a: Attempt = { probe: t.probe, concept: t.concept, seed: r.int(1, 1e6), at: now, review: t.kind === 'review', ...L.outcome(r) };
      cards = foldAttempt(cards, attempts, a, dependentsOf, probeIdsOf);   // the app's own rating and decay propagation
      attempts.push(a);
      recentNew = t.kind === 'review' ? 0 : recentNew + 1;
      if (t.kind !== 'review') sessionNew++;
      now += 60_000;
    }
    const states = conceptStates(curriculum, probeIdsOf, attempts);
    const open = curriculum.filter((c) => probeIdsOf(c.id).length > 0 && states.get(c.id)?.status !== 'mastered');
    if (open.length === 0) break;
    now = Date.UTC(2027, 0, 4, 9) + (day + 1) * DAY;
  }
  const states = conceptStates(curriculum, probeIdsOf, attempts);
  const withProbes = curriculum.filter((c) => probeIdsOf(c.id).length > 0);
  const notMastered = withProbes.filter((c) => states.get(c.id)?.status !== 'mastered').map((c) => `${c.id}: ${states.get(c.id)?.status}`);
  return { days: day + 1, attempts: attempts.length, violations, notMastered, withProbes: withProbes.length };
}

describe('the whole course, simulated', () => {
  for (const L of [perfect, struggling]) {
    it(`${L.name} masters every concept that has probes, in order`, () => {
      const res = simulate(L, 400);
      if (process.env.CURRICULUM) console.log(`${L.name}: ${res.withProbes} concepts mastered in ${res.days} days, ${res.attempts} attempts`);
      expect(res.violations.slice(0, 5)).toEqual([]);
      expect(res.notMastered.slice(0, 10)).toEqual([]);
    }, 600_000);
  }
});
