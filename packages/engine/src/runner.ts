// One attempt at one probe instance: commit → judge → hint ladder → (maybe) reveal.
import { rng } from '@crucible/math';
import type { El } from './scene.ts';
import { judge, type ProbeDef, type Prediction, type Judged } from './probe.ts';
import type { Attempt } from './learner.ts';

export type Verdict =
  | { kind: 'correct'; judged: Judged }
  | { kind: 'wrong'; judged: Judged; hint: El[]; level: number; detour?: string };

export class AttemptRunner<I = unknown> {
  readonly instance: I;
  tries = 0;
  level = 0;                       // hint ladder level reached (0 = none, 1–4 = H1–H4, 5 = detour offered)
  revealed = false;
  correct = false;
  private shownMisconceptions = new Set<number>();
  private extraHints: El[] = [];
  private readonly started: number;

  /** `prereqs`: the concept's prerequisites, weakest first (see `warmupOrder`); the H5 warm-up offers the first. */
  constructor(readonly probe: ProbeDef<I>, readonly seed: number, readonly prereqs: readonly string[] = [], now = Date.now()) {
    this.instance = probe.generate(rng(seed));
    this.started = now;
  }

  /** All hint elements currently visible: the cumulative ladder plus the note for the latest recognised mistake (older notes are dropped so they never pile up or describe an answer no longer on screen). */
  visibleHints(): El[] {
    const ladder = this.probe.hints(this.instance);
    return [...ladder.slice(0, Math.min(this.level, 4)).flat(), ...this.extraHints];
  }

  commit(p: Prediction): Verdict {
    if (this.correct || this.revealed) throw new Error('attempt already finished');
    this.tries++;
    const judged = judge(this.probe, this.instance, p);
    if (judged.ok) { this.correct = true; return { kind: 'correct', judged }; }
    // A recognised mistake gets its own targeted hint first.
    const mis = this.probe.misconceptions ?? [];
    const k = mis.findIndex((m, idx) => !this.shownMisconceptions.has(idx) && m.test(p as never, this.instance));
    if (k >= 0) {
      this.shownMisconceptions.add(k);
      this.extraHints = [...mis[k]!.hint(this.instance, p as never)];
      this.level = Math.max(this.level, 1);
      const detour = mis[k]!.detour;
      return { kind: 'wrong', judged, hint: this.visibleHints(), level: this.level, ...(detour ? { detour } : {}) };
    }
    this.extraHints = [];
    this.level = Math.min(this.level + 1, 5);
    const detour = this.level >= 5 ? this.prereqs[0] : undefined;
    return { kind: 'wrong', judged, hint: this.visibleHints(), level: this.level, ...(detour ? { detour } : {}) };
  }

  /** "Show answer": always allowed; never counts toward mastery. */
  reveal(): El[] {
    this.revealed = true;
    return this.probe.reveal(this.instance);
  }

  /**
   * The learner leaves before finishing (exits, ends the day, closes the tab). Wrong tries and the hints
   * they brought are kept as an attempt that is not solved, so a later unaided solve is not taken for a
   * first-try one; nothing is recorded when nothing was tried or the attempt is already complete.
   */
  leave(now = Date.now(), review = false): Attempt | null {
    if (this.correct || this.revealed || this.tries === 0) return null;
    return { ...this.toAttempt(now, review), left: true };
  }

  toAttempt(now = Date.now(), review = false): Attempt {
    return {
      probe: this.probe.id, concept: this.probe.concept, seed: this.seed, at: now,
      tries: this.tries, hintsSeen: this.level, revealed: this.revealed, correct: this.correct,
      ms: Math.max(0, now - this.started), review,
    };
  }
}
