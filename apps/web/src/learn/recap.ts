// The end of a session: a soft goal, and a recap of what this session did.
import { dueReviews, type Attempt, type ConceptState, type ReviewCard } from '@crucible/engine';

/** Tasks in a session before the recap comes up (a soft goal: "Keep going" sets the next one). */
export const SESSION_GOAL = 20;
const DAY = 86_400_000;

export interface Recap {
  /** Concepts learned (or mastered) in this session that were not before, in book order. */
  learned: string[];
  tasks: number;
  reviews: number;
  /** Answers shown in this session. */
  shown: number;
  /** Reviews due this time tomorrow: what tomorrow's session opens with. */
  dueTomorrow: number;
}

/** How long until something, for a short label: "in 12 min", "in 3 h", "tomorrow", "in 4 days". */
export function waitText(ms: number): string {
  const min = Math.ceil(ms / 60_000);
  if (min <= 1) return 'in a minute';
  if (min < 60) return `in ${min} min`;
  const h = Math.round(ms / 3_600_000);
  if (h < 24) return `in ${h} h`;
  const d = Math.round(ms / DAY);
  return d <= 1 ? 'tomorrow' : `in ${d} days`;
}

/**
 * What to say when the planner has nothing to serve. `due` reviews are due (Home counts them) but each
 * is resting after a recent try; `wait` is when the next task comes (null: nothing comes back).
 */
export interface WaitNote { title: string; note: string; short: string; ready: boolean }
export function waitNote(due: number, wait: number | null, now: number): WaitNote {
  const ready = wait !== null && wait <= now, when = wait === null ? '' : waitText(wait - now), reviews = `${due} review${due > 1 ? 's' : ''} due`;
  if (ready) return { title: 'Ready again.', note: due ? reviews : 'A review is due', short: 'Ready again', ready };
  if (due > 0) return { title: wait === null ? 'Reviews resting.' : `Next review ${when}.`, note: `${reviews} · resting after your last try`, short: wait === null ? reviews : `Next review ${when} · ${reviews}`, ready };
  return { title: 'All caught up.', note: `Nothing new is unlocked and no reviews are due. ${wait === null ? 'Come back later.' : `Next review ${when}.`}`, short: wait === null ? 'All caught up' : `All caught up · next review ${when}`, ready };
}

const known = (s: ConceptState | undefined) => s?.status === 'learned' || s?.status === 'mastered';

/**
 * What a session did. `before` = the concept states when it started, `since` = how many attempts
 * were stored then; `now` is the learner as it is at the end.
 */
export function sessionRecap(
  before: ReadonlyMap<string, ConceptState>, since: number,
  now: { attempts: readonly Attempt[]; cards: ReadonlyMap<string, ReviewCard>; states: ReadonlyMap<string, ConceptState> },
  at: number, orderOf: (id: string) => number,
): Recap {
  const mine = now.attempts.slice(since);
  const learned = [...now.states].filter(([id, s]) => known(s) && !known(before.get(id))).map(([id]) => id).sort((a, b) => orderOf(a) - orderOf(b));
  return {
    learned, tasks: mine.length,
    reviews: mine.filter((a) => a.review).length,
    shown: mine.filter((a) => a.revealed).length,
    dueTomorrow: dueReviews(now.cards, now.attempts, now.states, at + DAY).length,
  };
}

/**
 * What a session shows: the open task, the recap (at the goal, on "End session", or once the planner
 * has nothing left after some work), both, or the bare "All caught up" (nothing left, nothing done).
 * The recap covers an open task instead of replacing it, so "Keep going" finds the task as it was,
 * its tries and hints included: a fresh start would let a hinted task count as solved unaided.
 */
export type SessionScreen = 'task' | 'recap-over-task' | 'recap' | 'caught-up';
export function sessionScreen(recap: boolean, empty: boolean, hasTask: boolean, done: number): SessionScreen {
  const open = hasTask && !empty;
  if (recap || (!open && done > 0)) return open ? 'recap-over-task' : 'recap';
  return open ? 'task' : 'caught-up';
}
