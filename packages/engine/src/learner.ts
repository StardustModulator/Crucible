// The learner model: attempts → per-concept status, spaced review (FSRS), and what to do next.
// Pure functions over plain data, so the store (IndexedDB) and the tests share one truth.
import { fsrs, createEmptyCard, Rating, type Card, type Grade } from 'ts-fsrs';

export interface Attempt {
  probe: string; concept: string; seed: number;
  at: number;                 // ms since epoch
  tries: number;              // predictions committed in this attempt
  hintsSeen: number;          // highest hint level shown (0–4, more if misconception hints)
  revealed: boolean;          // "Show answer" used
  correct: boolean;           // ended with a correct prediction (by the learner, not by reveal)
  ms: number;                 // time spent
  review: boolean;            // was this a spaced review?
}
export const unaided = (a: Attempt) => a.correct && a.tries === 1 && a.hintsSeen === 0 && !a.revealed;
export const dayOf = (ms: number) => new Date(ms).toISOString().slice(0, 10);

/** 'soon' = no probes built yet: passable for unlocking, never served. */
export type Status = 'locked' | 'frontier' | 'learned' | 'mastered' | 'soon';
export const passable = (s: Status | undefined) => s === 'learned' || s === 'mastered' || s === 'soon';
export interface ConceptInfo { id: string; prereqs: readonly string[]; order: number }
export interface ConceptState { status: Status; reveals: number; probesSolved: number; probesNeeded: number; flagged: boolean }

/** How many distinct probes must be solved unaided to learn a concept. */
export const probesNeeded = (nProbes: number) => Math.min(3, nProbes);

export function conceptStates(concepts: readonly ConceptInfo[], probesOf: (c: string) => readonly string[], attempts: readonly Attempt[]): Map<string, ConceptState> {
  const days = new Map<string, Set<string>>(), reveals = new Map<string, number>();
  for (const a of attempts) {
    if (a.revealed) reveals.set(a.concept, (reveals.get(a.concept) ?? 0) + 1);
    if (unaided(a)) (days.get(a.probe) ?? days.set(a.probe, new Set()).get(a.probe)!).add(dayOf(a.at));
  }
  const out = new Map<string, ConceptState>();
  const byId = new Map(concepts.map((c) => [c.id, c]));
  const level = (id: string): Status => {
    const cached = out.get(id);
    if (cached) return cached.status;
    const c = byId.get(id)!;
    const probes = probesOf(id), need = probesNeeded(probes.length);
    const solved = probes.filter((p) => (days.get(p)?.size ?? 0) >= 1).length;
    const twice = probes.filter((p) => (days.get(p)?.size ?? 0) >= 2).length;
    const prereqsLearned = c.prereqs.every((p) => !byId.has(p) || passable(level(p)));
    let status: Status = 'locked';
    if (need === 0) status = prereqsLearned ? 'soon' : 'locked';
    else if (solved >= need) status = twice >= need ? 'mastered' : 'learned';
    else if (prereqsLearned) status = 'frontier';
    out.set(id, { status, reveals: reveals.get(id) ?? 0, probesSolved: solved, probesNeeded: need, flagged: (reveals.get(id) ?? 0) >= 3 });
    return status;
  };
  for (const c of concepts) level(c.id);
  return out;
}

// ───────────── spaced review ─────────────
const scheduler = fsrs();
export type ReviewCard = Card;
export const newCard = (now: number): Card => createEmptyCard(new Date(now));
export function rate(a: Attempt): Rating {
  if (a.revealed || !a.correct) return Rating.Again;
  if (a.hintsSeen > 0 || a.tries > 1) return Rating.Hard;
  return a.ms < 8000 ? Rating.Easy : Rating.Good;
}
/** Fold an attempt into its probe's card. */
export function review(card: Card, a: Attempt): Card {
  return scheduler.next(card, new Date(a.at), rate(a) as Grade).card;
}
export const isDue = (card: Card, now: number) => new Date(card.due).getTime() <= now;

// ───────────── what next ─────────────
export interface Task { probe: string; concept: string; kind: 'new' | 'review' | 'detour' }

export interface PlanInput {
  concepts: readonly ConceptInfo[];
  probesOf: (c: string) => readonly string[];
  attempts: readonly Attempt[];
  cards: ReadonlyMap<string, Card>;     // probe id → card
  now: number;
  recentNew?: number;                   // new tasks done since the last review (for interleaving)
}

/**
 * Next task: due reviews come first (every 3rd task at most, so new learning keeps moving),
 * then the earliest frontier concept in book order, on a probe not yet solved unaided.
 */
export function nextTask(inp: PlanInput): Task | null {
  const states = conceptStates(inp.concepts, inp.probesOf, inp.attempts);
  const solved = new Set<string>(), conceptOfProbe = new Map<string, string>();
  for (const a of inp.attempts) { conceptOfProbe.set(a.probe, a.concept); if (unaided(a)) solved.add(a.probe); }
  const due = [...inp.cards.entries()]
    .filter(([, c]) => isDue(c, inp.now))
    .map(([probe, c]) => ({ probe, due: new Date(c.due).getTime(), concept: conceptOfProbe.get(probe) }))
    .filter((d): d is { probe: string; due: number; concept: string } => !!d.concept && ['learned', 'mastered'].includes(states.get(d.concept)?.status ?? ''))
    .sort((a, b) => a.due - b.due);
  const frontier = inp.concepts.filter((c) => states.get(c.id)?.status === 'frontier' && inp.probesOf(c.id).length > 0)
    .sort((a, b) => a.order - b.order);
  const reviewFirst = due.length > 0 && (frontier.length === 0 || (inp.recentNew ?? 0) >= 3);
  if (reviewFirst) return { probe: due[0]!.probe, concept: due[0]!.concept, kind: 'review' };
  const c = frontier[0];
  if (c) {
    const probes = inp.probesOf(c.id);
    const lastFail = new Set(inp.attempts.filter((a) => a.concept === c.id && !unaided(a)).slice(-2).map((a) => a.probe));
    const open = probes.filter((p) => !solved.has(p));
    // prefer an unsolved probe that was not just failed (variety), else any unsolved one
    const pick = open.find((p) => !lastFail.has(p)) ?? open[0] ?? probes[0]!;
    return { probe: pick, concept: c.id, kind: 'new' };
  }
  if (due.length) return { probe: due[0]!.probe, concept: due[0]!.concept, kind: 'review' };
  return null;
}

/**
 * Curriculum order: follow the book. A concept's key is the earliest book page that needs it
 * (its own pages, or those of anything built on it), then its depth — so foundations arrive
 * just before the page that uses them, deepest-first prerequisites before their dependents.
 */
export function bookOrder(concepts: readonly { id: string; prereqs: readonly string[]; book: readonly { pages: readonly number[] }[] }[]): Map<string, number> {
  const byId = new Map(concepts.map((c) => [c.id, c]));
  const dependents = new Map<string, string[]>();
  for (const c of concepts) for (const p of c.prereqs) (dependents.get(p) ?? dependents.set(p, []).get(p)!).push(c.id);
  const own = (id: string) => Math.min(Infinity, ...(byId.get(id)?.book ?? []).flatMap((b) => b.pages));
  const first = new Map<string, number>();
  const firstPage = (id: string): number => {
    if (first.has(id)) return first.get(id)!;
    first.set(id, Infinity);
    const v = Math.min(own(id), ...(dependents.get(id) ?? []).map(firstPage));
    first.set(id, v);
    return v;
  };
  const depth = new Map<string, number>();
  const d = (id: string): number => {
    if (depth.has(id)) return depth.get(id)!;
    depth.set(id, 0);
    const v = Math.max(0, ...(byId.get(id)?.prereqs ?? []).filter((p) => byId.has(p)).map((p) => d(p) + 1));
    depth.set(id, v);
    return v;
  };
  const keyed = concepts.map((c) => ({ id: c.id, page: firstPage(c.id), depth: d(c.id) }));
  keyed.sort((a, b) => a.page - b.page || a.depth - b.depth || a.id.localeCompare(b.id));
  // A prerequisite must never come after its dependent: enforce topological order on top of the keys.
  const placed = new Set<string>(), order: string[] = [];
  const place = (id: string) => {
    if (placed.has(id)) return;
    placed.add(id);
    for (const p of byId.get(id)?.prereqs ?? []) if (byId.has(p)) place(p);
    order.push(id);
  };
  keyed.forEach((k) => place(k.id));
  return new Map(order.map((id, i) => [id, i]));
}
