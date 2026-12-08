// The session recap: concepts newly learned (in book order), reviews, answers shown, tomorrow's reviews.
import { describe, it, expect } from 'vitest';
import { conceptStates, foldAttempt, type Attempt, type ReviewCard } from '@crucible/engine';
import { sessionRecap, sessionScreen, SESSION_GOAL } from '../src/learn/recap.ts';

const curriculum = [{ id: 'add', prereqs: [], order: 0 }, { id: 'mul', prereqs: ['add'], order: 1 }];
const probesOf = (c: string) => [`${c}/x`];
const order = (id: string) => (id === 'add' ? 0 : 1);
const t0 = Date.UTC(2027, 0, 4, 9);
const att = (c: string, at: number, extra: Partial<Attempt> = {}): Attempt =>
  ({ probe: `${c}/x`, concept: c, seed: 1, at, tries: 1, hintsSeen: 0, revealed: false, correct: true, ms: 9000, review: false, ...extra });
const learner = (attempts: Attempt[]) => {
  let cards: Map<string, ReviewCard> = new Map();
  attempts.forEach((a, i) => { cards = foldAttempt(cards, attempts.slice(0, i), a, () => [], probesOf); });
  return { attempts, cards, states: conceptStates(curriculum, probesOf, attempts) };
};

describe('session recap', () => {
  it('has a soft goal', () => expect(SESSION_GOAL).toBeGreaterThan(5));

  it('counts only this session and lists the concepts it learned', () => {
    const before = [att('add', t0 - 2 * 86_400_000)];
    const startStates = conceptStates(curriculum, probesOf, before);
    const all = [...before, att('add', t0, { review: true }), att('mul', t0 + 60_000, { revealed: true, correct: false }), att('mul', t0 + 3_700_000)];
    const r = sessionRecap(startStates, before.length, learner(all), t0 + 3_800_000, order);
    expect(r.learned).toEqual(['mul']);          // add was known before the session
    expect(r.tasks).toBe(3);
    expect(r.reviews).toBe(1);
    expect(r.shown).toBe(1);
    // mul is learned but not yet solved on a second day: it is due again tomorrow
    expect(r.dueTomorrow).toBeGreaterThanOrEqual(1);
  });

  it('a session that learned nothing new lists nothing', () => {
    const all = [att('add', t0)];
    const r = sessionRecap(conceptStates(curriculum, probesOf, all), 1, learner(all), t0, order);
    expect(r).toMatchObject({ learned: [], tasks: 0, reviews: 0, shown: 0 });
  });
});

describe('session screen', () => {
  it('a task on screen, no recap asked: the task', () => expect(sessionScreen(false, false, true, 7)).toBe('task'));

  it('the recap covers an open task and keeps it (Keep going returns to it, tries and hints intact)', () => {
    expect(sessionScreen(true, false, true, 3)).toBe('recap-over-task');   // End session mid-task, or the goal
  });

  it('nothing left after some work: the recap, as All caught up; with no work: the bare caught-up screen', () => {
    expect(sessionScreen(false, true, false, 4)).toBe('recap');
    expect(sessionScreen(true, true, false, 4)).toBe('recap');
    expect(sessionScreen(false, true, false, 0)).toBe('caught-up');
  });
});
