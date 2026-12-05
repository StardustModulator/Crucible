// The learner's progress: attempts + review cards + self-limits, mirrored in memory and
// persisted to IndexedDB. Components read it with useLearner().
import { useSyncExternalStore } from 'react';
import { conceptStates, newCard, review, bookOrder, dayOf, nextTask, type Attempt, type ConceptInfo, type ConceptState, type ReviewCard, type Task } from '@crucible/engine';
import { probeIdsOf } from '@crucible/probes';
import { concepts } from '../data.ts';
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
}
let state: LearnerState = { ready: false, attempts: [], cards: new Map(), settings: DEFAULT_SETTINGS, states: new Map() };
const subs = new Set<() => void>();
const emit = () => subs.forEach((f) => f());
const set = (patch: Partial<LearnerState>) => {
  state = { ...state, ...patch };
  if (patch.attempts) state = { ...state, states: conceptStates(curriculum, probesOf, state.attempts) };
  emit();
};

export async function loadLearner() {
  const [attempts, cards, s] = await Promise.all([db.attempts.orderBy('at').toArray(), db.cards.toArray(), db.meta.get('settings')]);
  set({ ready: true, attempts, cards: new Map(cards.map((c) => [c.probe, c.card])), settings: { ...DEFAULT_SETTINGS, ...((s?.value as Partial<Settings>) ?? {}) } });
}

export function useLearner(): LearnerState {
  return useSyncExternalStore((f) => { subs.add(f); return () => subs.delete(f); }, () => state);
}
export const getLearner = () => state;

/** Save one finished attempt and fold it into its probe's review card. */
export async function record(a: Attempt) {
  const prev = state.cards.get(a.probe) ?? newCard(a.at);
  const card = review(prev, a);
  const cards = new Map(state.cards); cards.set(a.probe, card);
  set({ attempts: [...state.attempts, a], cards });
  await db.transaction('rw', db.attempts, db.cards, async () => {
    await db.attempts.add({ ...a });
    await db.cards.put({ probe: a.probe, card });
  });
}

export async function saveSettings(s: Settings) {
  set({ settings: s });
  await db.meta.put({ key: 'settings', value: s });
}

// ───────────── derived ─────────────
export const today = () => dayOf(Date.now());
export const revealsToday = (s: LearnerState) => s.attempts.filter((a) => a.revealed && dayOf(a.at) === today()).length;

export function plan(s: LearnerState, recentNew: number): Task | null {
  return nextTask({ concepts: curriculum, probesOf, attempts: s.attempts, cards: s.cards, now: Date.now(), recentNew });
}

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
