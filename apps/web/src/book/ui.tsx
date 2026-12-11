// Small pieces shared by the Book, the chapter route and the session.
import type { ConceptState } from '@crucible/engine';

export interface Tally { n: number; assumed: number; learned: number; mastered: number }
/** Of `ids`: how many are taken as known, learned (mastered included) and mastered. */
export function tally(states: ReadonlyMap<string, ConceptState>, ids: Iterable<string>): Tally {
  const t: Tally = { n: 0, assumed: 0, learned: 0, mastered: 0 };
  for (const id of ids) {
    t.n++;
    const s = states.get(id)?.status;
    if (s === 'assumed') t.assumed++;
    else if (s === 'learned') t.learned++;
    else if (s === 'mastered') { t.learned++; t.mastered++; }
  }
  return t;
}
const pct = (k: number, n: number) => `${n ? (100 * k) / n : 0}%`;

/** Progress in three layers: known (hatched), learned (silver), mastered (cardinal). */
export function Bar({ t }: { t: Tally }) {
  return (
    <span className="bar" title={`${t.learned} learned · ${t.mastered} mastered · ${t.assumed} known already · of ${t.n}`}>
      <span className="a" style={{ width: pct(t.assumed + t.learned, t.n) }} />
      <span className="l" style={{ width: pct(t.learned, t.n) }} />
      <span className="m" style={{ width: pct(t.mastered, t.n) }} />
    </span>
  );
}

export const STATUS_LABEL: Record<string, string> = {
  locked: 'Locked', frontier: 'Ready to learn', learned: 'Learned', mastered: 'Mastered', soon: 'Coming soon', assumed: 'Known already',
};
