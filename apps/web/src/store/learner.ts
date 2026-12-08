// The learner's progress: attempts + review cards + self-limits, mirrored in memory and
// persisted to IndexedDB. Components read it with useLearner().
import { useSyncExternalStore } from 'react';
import { conceptStates, foldAttempt, dueReviews, bookOrder, dayOf, nextTask, nextTaskAt, type Attempt, type ConceptInfo, type ConceptState, type ReviewCard, type Task } from '@crucible/engine';
import { probeIdsOf, byId as probeById } from '@crucible/probes';
import { rng } from '@crucible/math';
import { coachKind, type CoachKind } from '../learn/coach.ts';
import { concepts, dependents } from '../data.ts';
import { db, DEFAULT_SETTINGS, type Settings } from './db.ts';

// ───────────── curriculum ─────────────
const order = bookOrder(concepts);
export const curriculum: ConceptInfo[] = concepts.map((c) => ({ id: c.id, prereqs: c.prereqs, order: order.get(c.id) ?? 1e9 }));
export const orderOf = (id: string) => order.get(id) ?? 1e9;
export const probesOf = probeIdsOf;

// ───────────── state ─────────────
export interface LearnerState {
  ready: boolean;
  attempts: readonly Attempt[];
  cards: ReadonlyMap<string, ReviewCard>;
  settings: Settings;
  states: ReadonlyMap<string, ConceptState>;
  /** Widget kinds the learner has already used (their first-encounter coach is not shown again). */
  seen: ReadonlySet<CoachKind>;
}
let state: LearnerState = { ready: false, attempts: [], cards: new Map(), settings: DEFAULT_SETTINGS, states: new Map(), seen: new Set() };
const subs = new Set<() => void>();
const emit = () => subs.forEach((f) => f());
const set = (patch: Partial<LearnerState>) => {
  state = { ...state, ...patch };
  if (patch.attempts) state = { ...state, states: conceptStates(curriculum, probesOf, state.attempts) };
  emit();
};

/** Load (or reload) everything from IndexedDB. Loads run one after another, so an outbox entry is filed once. */
export function loadLearner(): Promise<void> {
  return (loading = loading.then(load, load));
}
let loading: Promise<void> = Promise.resolve();
async function load() {
  const [attempts, cards, s, seen] = await Promise.all([db.attempts.orderBy('at').toArray(), db.cards.toArray(), db.meta.get('settings'), db.meta.get(SEEN_KEY)]);
  set({
    ready: true, attempts, cards: new Map(cards.map((c) => [c.probe, c.card])), settings: { ...DEFAULT_SETTINGS, ...((s?.value as Partial<Settings>) ?? {}) },
    seen: new Set([...(Array.isArray(seen?.value) ? (seen.value as CoachKind[]) : []), ...kindsTried(attempts)]),
  });
  // attempts saved as the last page closed, whose IndexedDB write may not have finished: file them now, once
  const same = (a: Attempt, b: Attempt) => a.probe === b.probe && a.seed === b.seed && a.at === b.at;
  for (const a of outbox()) if (!state.attempts.some((b) => same(a, b))) await record(a);
  setOutbox([]);
}

// ───────────── the outbox ─────────────
/** localStorage key of attempts recorded on the way out (see `recordLeaving`). */
export const OUTBOX_KEY = 'crucible:outbox';
const outbox = (): Attempt[] => { try { const v: unknown = JSON.parse(localStorage.getItem(OUTBOX_KEY) ?? '[]'); return Array.isArray(v) ? (v as Attempt[]) : []; } catch { return []; } };
/** Forget attempts waiting in the outbox (progress erased or replaced by a backup). */
export const clearOutbox = () => setOutbox([]);
const setOutbox = (xs: readonly Attempt[]) => { try { if (xs.length) localStorage.setItem(OUTBOX_KEY, JSON.stringify(xs)); else localStorage.removeItem(OUTBOX_KEY); } catch { /* no storage: nothing kept */ } };

/**
 * Record an attempt left unfinished. It may be the tab closing, when an IndexedDB write started now
 * is not finished before the page goes: so it is first kept in localStorage (synchronous), and
 * `loadLearner` files it on the next visit if it never reached IndexedDB.
 */
export async function recordLeaving(a: Attempt) {
  setOutbox([...outbox(), a]);
  await record(a);
  setOutbox(outbox().filter((b) => !(b.probe === a.probe && b.seed === a.seed && b.at === a.at)));
}

/** The meta key of the seen widget kinds (part of every backup, like all of `meta`). */
export const SEEN_KEY = 'seenWidgets';

/** Widget kinds behind the probes already attempted, so progress from before the seen record (or an older backup) is not coached again. */
export function kindsTried(attempts: readonly Attempt[]): Set<CoachKind> {
  const out = new Set<CoachKind>(), done = new Set<string>();
  for (const a of attempts) {
    if (done.has(a.probe)) continue;
    done.add(a.probe);
    const p = probeById.get(a.probe);
    try { if (p) out.add(coachKind(p.widget(p.generate(rng(a.seed))))); } catch { /* a probe rewritten since: just coach it again */ }
  }
  return out;
}

/** The learner has used a widget kind once: never coach it again (persisted). */
export async function markSeen(kind: CoachKind) {
  if (state.seen.has(kind)) return;
  const seen = new Set(state.seen).add(kind);
  set({ seen });
  await db.meta.put({ key: SEEN_KEY, value: [...seen].sort() });
}

export function useLearner(): LearnerState {
  return useSyncExternalStore((f) => { subs.add(f); return () => subs.delete(f); }, () => state, () => state);   // the same store when rendered to a string (tests)
}
export const getLearner = () => state;

/**
 * Save one finished attempt and fold it into the review cards. A lapse (a probe once solved, now
 * failed or shown) also pulls one card of each direct dependent forward, so it is checked early.
 */
export async function record(a: Attempt) {
  const prev = state.cards;
  const cards = foldAttempt(prev, state.attempts, a, (c) => dependents.get(c) ?? [], probesOf);
  const changed = [...cards].filter(([p, c]) => prev.get(p) !== c).map(([probe, card]) => ({ probe, card }));
  // an attempt also retires its widget kind's coach (an untouched order can be committed as shown);
  // a reload derives the same from the attempts, so this needs no write of its own
  const fresh = [...kindsTried([a])].filter((k) => !state.seen.has(k));
  set({ attempts: [...state.attempts, a], cards, ...(fresh.length ? { seen: new Set([...state.seen, ...fresh]) } : {}) });
  await db.transaction('rw', db.attempts, db.cards, async () => {
    await db.attempts.add({ ...a });
    await db.cards.bulkPut(changed);
  });
}

export async function saveSettings(s: Settings) {
  set({ settings: s });
  await db.meta.put({ key: 'settings', value: s });
}

// ───────────── derived ─────────────
export const today = () => dayOf(Date.now());
export const revealsToday = (s: LearnerState) => s.attempts.filter((a) => a.revealed && dayOf(a.at) === today()).length;

/** The next task. `sessionNew` = new tasks done this session: while 0, due reviews come first. */
export function plan(s: LearnerState, recentNew: number, sessionNew = 0): Task | null {
  return nextTask({ concepts: curriculum, probesOf, attempts: s.attempts, cards: s.cards, now: Date.now(), recentNew, sessionNew });
}

/**
 * When the planner has nothing now: the time it will have a task again (a due review that has rested
 * after the last try at it, or the next card coming due); null when nothing is in review.
 */
export function nextAt(s: LearnerState, now = Date.now()): number | null {
  return nextTaskAt({ concepts: curriculum, probesOf, attempts: s.attempts, cards: s.cards, now });
}

/** Reviews due now: the same list the planner serves. */
export const dueNow = (s: LearnerState) => dueReviews(s.cards, s.attempts, s.states, Date.now());

/** Reveals used on a probe since it was last solved without help. */
export function revealsBeforeSolve(attempts: readonly Attempt[]) {
  const open = new Map<string, number>(), log: { probe: string; concept: string; reveals: number; at: number }[] = [];
  for (const a of attempts) {
    if (a.revealed) open.set(a.probe, (open.get(a.probe) ?? 0) + 1);
    else if (a.correct) { const r = open.get(a.probe) ?? 0; if (r > 0) log.push({ probe: a.probe, concept: a.concept, reveals: r, at: a.at }); open.delete(a.probe); }
  }
  return { solvedAfterReveals: log, stillOpen: [...open.entries()].map(([probe, reveals]) => ({ probe, reveals })) };
}

/** Days with at least one attempt, counted back from today. */
export function streak(attempts: readonly Attempt[]) {
  const days = new Set(attempts.map((a) => dayOf(a.at)));
  let n = 0;
  for (let d = new Date(); days.has(dayOf(d.getTime())); d.setDate(d.getDate() - 1)) n++;
  return n;
}
