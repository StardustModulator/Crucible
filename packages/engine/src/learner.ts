// The learner model: attempts → per-concept status, spaced review (FSRS), and what to do next.
// Pure functions over plain data, so the store (IndexedDB) and the tests share one truth.
import { fsrs, createEmptyCard, Rating, State, type Card, type Grade } from 'ts-fsrs';

export interface Attempt {
  probe: string; concept: string; seed: number;
  at: number;                 // ms since epoch
  tries: number;              // predictions committed in this attempt
  hintsSeen: number;          // highest hint level shown (0–4, more if misconception hints)
  revealed: boolean;          // "Show answer" used
  correct: boolean;           // ended with a correct prediction (by the learner, not by reveal)
  ms: number;                 // time spent
  review: boolean;            // was this a spaced review?
  left?: boolean;             // left unfinished after wrong tries (not solved; its tries and hints still count)
}
export const unaided = (a: Attempt) => a.correct && a.tries === 1 && a.hintsSeen === 0 && !a.revealed;
/** The learner's local calendar day (YYYY-MM-DD): "a second day" means after the learner's own midnight. */
export const dayOf = (ms: number) => {
  const d = new Date(ms);
  return `${d.getFullYear()}-${String(d.getMonth() + 1).padStart(2, '0')}-${String(d.getDate()).padStart(2, '0')}`;
};

// ───────────── what counts as a solve ─────────────
/** Tasks that must come between an aided try at a probe (hinted, wrong or shown) and an unaided solve of it that counts … */
export const COOLDOWN_TASKS = 3;
/** … unless this long has passed. */
export const COOLDOWN_MS = 3_600_000;

/** Everything the model reads from the attempt log, gathered in one pass. */
export interface Ledger {
  /** Per attempt: does it count as a solve? Unaided, and not straight after an aided try at the same probe. */
  readonly ok: boolean[];
  readonly days: Map<string, Set<string>>;        // probe → days with a counted solve
  readonly slipped: Set<string>;                  // probes that lapsed and have not been solved again since
  readonly reveals: Map<string, number>;          // concept → answers shown
  readonly conceptOf: Map<string, string>;        // probe → concept, for every probe ever tried
  readonly lastAt: Map<string, number>;           // probe → time of its latest attempt
  readonly failedLast: Map<string, string[]>;     // concept → its last two probes not solved unaided
  readonly aided: Map<string, { i: number; at: number }>;
  n: number; last: Attempt | undefined;
}
const ledgers = new WeakMap<readonly Attempt[], Ledger>();
/**
 * The ledger of an attempt log. Logs only ever grow, so the ledger of the same array is extended
 * in place instead of rebuilt (planning stays linear over a long simulated course).
 */
export function ledger(attempts: readonly Attempt[]): Ledger {
  let L = ledgers.get(attempts);
  if (!L || L.n > attempts.length || (L.n > 0 && attempts[L.n - 1] !== L.last)) {
    L = { ok: [], days: new Map(), slipped: new Set(), reveals: new Map(), conceptOf: new Map(), lastAt: new Map(), failedLast: new Map(), aided: new Map(), n: 0, last: undefined };
    ledgers.set(attempts, L);
  }
  for (let i = L.n; i < attempts.length; i++) {
    const a = attempts[i]!, knewIt = L.days.has(a.probe);
    let ok = false;
    if (!unaided(a)) {
      L.aided.set(a.probe, { i, at: a.at });
      L.failedLast.set(a.concept, [...(L.failedLast.get(a.concept) ?? []), a.probe].slice(-2));
    } else {
      const l = L.aided.get(a.probe);
      ok = !l || i - l.i > COOLDOWN_TASKS || a.at - l.at >= COOLDOWN_MS;
    }
    L.ok.push(ok);
    if (a.revealed) L.reveals.set(a.concept, (L.reveals.get(a.concept) ?? 0) + 1);
    if (ok) { (L.days.get(a.probe) ?? L.days.set(a.probe, new Set()).get(a.probe)!).add(dayOf(a.at)); L.slipped.delete(a.probe); }
    else if (lapse(a, knewIt)) L.slipped.add(a.probe);
    L.conceptOf.set(a.probe, a.concept);
    L.lastAt.set(a.probe, a.at);
  }
  L.n = attempts.length; L.last = attempts.at(-1);
  return L;
}

/**
 * Which attempts count as solves: unaided, and not straight after an aided try at the same probe.
 * Repeating what the hints just showed is not knowing it, so the solve must wait out a cooldown.
 */
export const credited = (attempts: readonly Attempt[]): readonly boolean[] => ledger(attempts).ok;

/** Probes with at least one counted solve. */
export const solvedProbes = (attempts: readonly Attempt[]): Set<string> => new Set(ledger(attempts).days.keys());

/** Probes whose unaided solve would not count if served next: they were tried with help too recently. */
export function coolingDown(attempts: readonly Attempt[], now: number): Set<string> {
  const out = new Set<string>(), n = attempts.length;
  for (let i = Math.max(0, n - COOLDOWN_TASKS); i < n; i++) {
    const a = attempts[i]!;
    if (!unaided(a) && now - a.at < COOLDOWN_MS) out.add(a.probe);
  }
  return out;
}

/** A lapse: a probe once solved (and credited) is now failed or shown. */
export const lapse = (a: Attempt, knewIt: boolean) => knewIt && rate(a) === Rating.Again;

/**
 * 'soon' = no probes built yet: passable for unlocking, never served.
 * 'assumed' = the learner said they already know it (they started further up): passable for
 * unlocking, never served as new material, never counted as learned. Solving it for real wins.
 */
export type Status = 'locked' | 'frontier' | 'learned' | 'mastered' | 'soon' | 'assumed';
export const passable = (s: Status | undefined) => s === 'learned' || s === 'mastered' || s === 'soon' || s === 'assumed';
export interface ConceptInfo { id: string; prereqs: readonly string[]; order: number }
export interface ConceptState {
  status: Status; reveals: number; probesSolved: number; probesNeeded: number; flagged: boolean;
  /** A probe of this learned concept lapsed and has not been solved again since: never shown as mastered meanwhile. */
  slipping: boolean;
}

/** How many distinct probes must be solved unaided to learn a concept. */
export const probesNeeded = (nProbes: number) => Math.min(3, nProbes);

/** `assumed`: concepts the learner declared known; real learned/mastered status always wins over it. */
export function conceptStates(concepts: readonly ConceptInfo[], probesOf: (c: string) => readonly string[], attempts: readonly Attempt[], assumed?: ReadonlySet<string>): Map<string, ConceptState> {
  const { days, reveals, slipped } = ledger(attempts);
  const out = new Map<string, ConceptState>();
  const byId = new Map(concepts.map((c) => [c.id, c]));
  const level = (id: string): Status => {
    const cached = out.get(id);
    if (cached) return cached.status;
    const c = byId.get(id)!;
    const probes = probesOf(id), need = probesNeeded(probes.length);
    const solved = probes.filter((p) => (days.get(p)?.size ?? 0) >= 1).length;
    const twice = probes.filter((p) => (days.get(p)?.size ?? 0) >= 2).length;
    const slipping = probes.some((p) => slipped.has(p));
    const prereqsLearned = c.prereqs.every((p) => !byId.has(p) || passable(level(p)));
    let status: Status = 'locked';
    if (need > 0 && solved >= need) status = twice >= need && !slipping ? 'mastered' : 'learned';
    else if (assumed?.has(id)) status = 'assumed';
    else if (need === 0) status = prereqsLearned ? 'soon' : 'locked';
    else if (prereqsLearned) status = 'frontier';
    out.set(id, { status, reveals: reveals.get(id) ?? 0, probesSolved: solved, probesNeeded: need, flagged: (reveals.get(id) ?? 0) >= 3, slipping: slipping && status === 'learned' });
    return status;
  };
  for (const c of concepts) level(c.id);
  return out;
}

/** Prerequisites ordered for a warm-up: the weakest first (slipping, then learned, then mastered), book order within each. */
export function warmupOrder(prereqs: readonly string[], states: ReadonlyMap<string, ConceptState>): string[] {
  const rank = (id: string) => {
    const s = states.get(id);
    if (!s) return 4;
    if (s.slipping || s.status === 'frontier' || s.status === 'locked') return 0;
    return s.status === 'learned' ? 1 : s.status === 'soon' ? 2 : 3;
  };
  return prereqs.map((id, i) => ({ id, i, r: rank(id) })).sort((a, b) => a.r - b.r || a.i - b.i).map((x) => x.id);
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

/**
 * Fold a finished attempt into the cards, as the app does after every task: the probe's own card is
 * rated, and on a lapse (`prior` held a counted solve of this probe) one card of every direct dependent
 * that is already in review (and was not checked in the last day) comes due now — decay propagation:
 * what was built on the slipping idea is checked early.
 */
export function foldAttempt(cards: ReadonlyMap<string, Card>, prior: readonly Attempt[], a: Attempt,
  dependentsOf: (c: string) => readonly string[], probesOf: (c: string) => readonly string[]): Map<string, Card> {
  const out = new Map(cards);
  out.set(a.probe, review(cards.get(a.probe) ?? newCard(a.at), a));
  if (!lapse(a, ledger(prior).days.has(a.probe))) return out;
  for (const d of dependentsOf(a.concept)) {
    const inReview = probesOf(d).map((p) => [p, out.get(p)] as const).filter((x): x is readonly [string, Card] => x[1]?.state === State.Review);
    // checked in the last day already: nothing to learn from checking again
    if (!inReview.length || inReview.some(([, c]) => c.last_review && a.at - new Date(c.last_review).getTime() < 86_400_000)) continue;
    const [p, c] = inReview.reduce((m, x) => (new Date(x[1].due) < new Date(m[1].due) ? x : m));
    if (new Date(c.due).getTime() > a.at) out.set(p, { ...c, due: new Date(a.at) });
  }
  return out;
}

export interface DueReview { probe: string; concept: string; due: number }
/**
 * The reviews due now, oldest first: cards past due whose concept is learned or mastered. A probe of a
 * concept not yet mastered that still lacks its second day (or slipped) is also due from the day after
 * its last try, whatever its card says: mastery is checked, not left to a long interval after a hinted pass.
 * The planner serves exactly these and Home counts them.
 */
export function dueReviews(cards: ReadonlyMap<string, Card>, attempts: readonly Attempt[], states: ReadonlyMap<string, ConceptState>, now: number): DueReview[] {
  const { conceptOf, days, slipped, lastAt } = ledger(attempts);
  const today = dayOf(now), out: DueReview[] = [];
  for (const [probe, c] of cards) {
    const concept = conceptOf.get(probe);
    const st = concept ? states.get(concept)?.status : undefined;
    if (!concept || (st !== 'learned' && st !== 'mastered')) continue;
    let due = new Date(c.due).getTime();
    const last = lastAt.get(probe) ?? now;
    if (st === 'learned' && ((days.get(probe)?.size ?? 0) < 2 || slipped.has(probe)) && dayOf(last) < today) due = Math.min(due, last);
    if (due <= now) out.push({ probe, concept, due });
  }
  return out.sort((a, b) => a.due - b.due);
}

// ───────────── what next ─────────────
export interface Task { probe: string; concept: string; kind: 'new' | 'review' | 'detour' }

export interface PlanInput {
  concepts: readonly ConceptInfo[];
  probesOf: (c: string) => readonly string[];
  attempts: readonly Attempt[];
  cards: ReadonlyMap<string, Card>;     // probe id → card
  now: number;
  recentNew?: number;                   // new tasks done since the last review (for interleaving)
  sessionNew?: number;                  // new tasks done in this session; while 0, due reviews come first
  assumed?: ReadonlySet<string>;        // concepts the learner declared known (see `conceptStates`)
  /**
   * Where new material may come from, in the order to serve it (e.g. one chapter, starting where the
   * learner jumped in). Absent: every concept, in book order. Reviews are never scoped.
   */
  scope?: readonly string[];
}

/** Due reviews at which new material pauses until the backlog is worked down. */
export const REVIEW_HOLD = 20;
/** New tasks allowed between two reviews, given how many reviews are due: fewer as the backlog grows, none at the hold. */
export const newPerReview = (due: number) => (due >= REVIEW_HOLD ? 0 : due >= 10 ? 1 : due >= 5 ? 2 : 3);

/**
 * Next task. A session opens with the reviews that are due. After that, reviews are interleaved
 * with new learning, more often as the backlog grows (`newPerReview`), and new material pauses
 * entirely at `REVIEW_HOLD`. New learning is the earliest frontier concept in book order, on a probe
 * not yet solved. The probe just tried is never served again straight away, and a probe still
 * cooling down after a hinted try is put off while anything else is available.
 */
export function nextTask(inp: PlanInput): Task | null {
  const { attempts, now, probesOf } = inp;
  const states = conceptStates(inp.concepts, probesOf, attempts, inp.assumed);
  const { days: solved, conceptOf: tried, failedLast } = ledger(attempts);
  // the probe just tried, in this sitting (yesterday's last task may open today's reviews)
  const prev = attempts.at(-1), last = prev && now - prev.at < COOLDOWN_MS ? prev.probe : undefined;
  const hot = coolingDown(attempts, now);
  const fresh = (p: string) => p !== last && !hot.has(p);
  const due = dueReviews(inp.cards, attempts, states, now);
  const ready = (id: string) => states.get(id)?.status === 'frontier' && probesOf(id).length > 0;
  const frontier: { id: string }[] = inp.scope ? inp.scope.filter(ready).map((id) => ({ id }))
    : inp.concepts.filter((c) => ready(c.id)).sort((a, b) => a.order - b.order);

  const reviewTask = (usable: (p: string) => boolean): Task | null => {
    for (const d of due) {
      // rotate through every probe of the concept: a sibling never tried goes before the due card itself
      const sibling = probesOf(d.concept).find((p) => !tried.has(p) && fresh(p));
      if (sibling) return { probe: sibling, concept: d.concept, kind: 'review' };
      if (usable(d.probe)) return { probe: d.probe, concept: d.concept, kind: 'review' };
    }
    return null;
  };
  const newTask = (id: string, usable: (p: string) => boolean): Task | null => {
    const lastFail = new Set(failedLast.get(id));
    const open = probesOf(id).filter((p) => !solved.has(p) && usable(p));
    // prefer an unsolved probe that was not just failed (variety), else any unsolved one
    const pick = open.find((p) => !lastFail.has(p)) ?? open[0];
    return pick ? { probe: pick, concept: id, kind: 'new' } : null;
  };

  const opening = (inp.sessionNew ?? 0) === 0;
  if (due.length > 0 && (frontier.length === 0 || opening || (inp.recentNew ?? 0) >= newPerReview(due.length))) {
    const t = reviewTask(fresh); if (t) return t;
  }
  const first = frontier[0];
  const t = (first && newTask(first.id, fresh)) ?? reviewTask(fresh);
  if (t) return t;
  for (const c of frontier.slice(1)) { const n = newTask(c.id, fresh); if (n) return n; }
  // Nothing fresh anywhere: practise a solved probe of the current concept, else anything but the probe just tried.
  if (first) {
    const probes = probesOf(first.id);
    const pick = probes.find((p) => solved.has(p) && fresh(p)) ?? probes.find((p) => !solved.has(p) && p !== last) ?? probes.find((p) => p !== last);
    if (pick) return { probe: pick, concept: first.id, kind: 'new' };
  }
  if (first) return { probe: probesOf(first.id).find((p) => !solved.has(p)) ?? probesOf(first.id)[0]!, concept: first.id, kind: 'new' };
  // Only reviews still cooling down are left: they wait (a solve now would not count, and the card would move on).
  return null;
}

/**
 * When `nextTask` has nothing now: the earliest time it will have something, with the log as it is.
 * That is a due review that has rested long enough after the last try at it, a card coming due, or
 * the next day (when a not-yet-mastered probe is checked again). It is `now` itself when there is a
 * task now, and null when nothing ever comes back (no card in review).
 * The candidates are tried in time order, at most `tries` of them, so this stays cheap.
 */
export function nextTaskAt(inp: PlanInput, tries = 64): number | null {
  const { attempts, now } = inp;
  if (nextTask(inp)) return now;
  const { conceptOf } = ledger(attempts);
  const states = conceptStates(inp.concepts, inp.probesOf, attempts, inp.assumed);
  const times = new Set<number>();
  // the cooldowns after help, and after the very last try, run out an hour after those tries
  const n = attempts.length;
  for (let i = Math.max(0, n - COOLDOWN_TASKS); i < n; i++) times.add(attempts[i]!.at + COOLDOWN_MS);
  const midnight = new Date(now); midnight.setHours(24, 0, 0, 0);
  times.add(midnight.getTime());
  for (const [probe, c] of inp.cards) {
    const st = states.get(conceptOf.get(probe) ?? '')?.status;
    if (st === 'learned' || st === 'mastered') times.add(new Date(c.due).getTime());
  }
  const ahead = [...times].filter((t) => t > now).sort((a, b) => a - b).slice(0, tries);
  return ahead.find((t) => nextTask({ ...inp, now: t }) !== null) ?? null;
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
