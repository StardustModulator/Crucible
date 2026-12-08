// The map opens readable, centred on the learner's next concept; the overview stays one click away.
import { describe, it, expect } from 'vitest';
import { conceptStates, type Attempt } from '@crucible/engine';
import { centreView, fitView, homeConcept, READ_K } from '../src/mapView.ts';
import { computeLayout } from '../src/layout.ts';
import { concepts } from '../src/data.ts';
import { curriculum, orderOf, probesOf } from '../src/store/learner.ts';

const W = 1060, H = 840;   // the map pane at 1440 × 900
const layout = computeLayout();
const has = (id: string) => probesOf(id).length > 0;

describe('map view', () => {
  it('labels render at about 10 px or more (11.5 px text)', () => expect(11.5 * READ_K).toBeGreaterThanOrEqual(10));

  it('centres a concept in the pane at the reading zoom', () => {
    const id = 'rigid.rigid-body', n = layout.nodes.get(id)!, v = centreView(layout, id, W, H);
    expect(v.k).toBe(READ_K);
    expect(v.x + n.x * v.k).toBeCloseTo(W / 2);
    expect(v.y + n.y * v.k).toBeCloseTo(H / 2);
  });

  it('near the bottom, the foot of the map stays at the foot of the pane, the concept still in view', () => {
    const id = 'arith.add', n = layout.nodes.get(id)!, v = centreView(layout, id, W, H);
    expect(v.x + n.x * v.k).toBeCloseTo(W / 2);
    expect(v.y + layout.height * v.k).toBeCloseTo(H - 20);
    const y = v.y + n.y * v.k;
    expect(y).toBeGreaterThan(H / 2);
    expect(y).toBeLessThan(H);
  });

  it('the overview fits the whole width; an unknown concept falls back to it', () => {
    const f = fitView(layout, W, H);
    expect(f.k * layout.width).toBeLessThanOrEqual(W + 1e-9);
    expect(centreView(layout, 'no.such', W, H)).toEqual(f);
  });

  it('a new learner opens on addition-level material; a later learner on the earliest ready concept', () => {
    const fresh = homeConcept(conceptStates(curriculum, probesOf, []), [], orderOf, has)!;
    expect(concepts.find((c) => c.id === fresh)!.prereqs.length).toBe(0);
    // solve every probe of that concept: the map moves on to the next ready concept in book order
    const attempts: Attempt[] = probesOf(fresh).map((p, i) => ({ probe: p, concept: fresh, seed: 1, at: 1e12 + i * 4e6, tries: 1, hintsSeen: 0, revealed: false, correct: true, ms: 1000, review: false }));
    const st = conceptStates(curriculum, probesOf, attempts);
    const next = homeConcept(st, attempts, orderOf, has)!;
    expect(next).not.toBe(fresh);
    expect(st.get(next)!.status).toBe('frontier');
    for (const [id, s] of st) if (s.status === 'frontier' && has(id)) expect(orderOf(id)).toBeGreaterThanOrEqual(orderOf(next));
  });

  it('with nothing ready, the last practised concept; with nothing at all, none', () => {
    const a = { probe: 'x/y', concept: 'arith.add', seed: 1, at: 1, tries: 1, hintsSeen: 0, revealed: false, correct: true, ms: 1, review: false };
    expect(homeConcept(new Map(), [a], orderOf, has)).toBe('arith.add');
    expect(homeConcept(new Map(), [], orderOf, has)).toBeNull();
  });
});
