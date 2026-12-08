// First-encounter coaching, untouched Check and the stage cues that go with them.
import { describe, it, expect } from 'vitest';
import { createElement as h } from 'react';
import { renderToStaticMarkup } from 'react-dom/server';
import { startValue, type Prediction, type Scene2, type Widget } from '@crucible/engine';
import { rng } from '@crucible/math';
import { ALL } from '@crucible/probes';
import { COACH, UNTOUCHED, coachKind, toCommit, untouchedNote, type CoachKind } from '../src/learn/coach.ts';
import { Stage2D } from '../src/stage/Stage2D.tsx';
import { DomWidget } from '../src/stage/Widgets.tsx';

const KINDS: CoachKind[] = ['point', 'vector', 'frame', 'angle', 'slider', 'numberline', 'interval', 'sketch', 'point3', 'frame3', 'count', 'order', 'choice', 'pick'];
/** Words as the text policy counts them: tokens with 2+ letters (glyphs such as ?, ·, ↑ ↓, −, + are free). */
const words = (s: string) => s.split(/\s+/).filter((t) => /\p{L}{2,}/u.test(t)).length;

const line: Scene2 = { dim: 2, view: [-1, -3, 21, 3], els: [{ k: 'numberline', from: 0, to: 20 }, { k: 'point', at: [7, 0], role: 'given', size: 8 }] };
const card: Scene2 = { dim: 2, view: [0, 0, 1, 1], els: [] };
const I3 = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
const W: Record<CoachKind, Widget> = {
  point: { k: 'point', start: [1, 1] },
  vector: { k: 'vector', from: [0, 0] },
  frame: { k: 'frame', start: { x: 0, y: 0, t: 0 } },
  angle: { k: 'angle', center: [0, 0] },
  slider: { k: 'value', min: 0, max: 10, step: 1, display: 'slider' },
  numberline: { k: 'value', min: 0, max: 20, step: 1, start: 7, display: 'numberline' },
  interval: { k: 'interval', min: 0, max: 20, step: 1 },
  sketch: { k: 'sketch', from: 0, to: 20, samples: 20, yMin: -2, yMax: 2 },
  point3: { k: 'point3', start: [0, 0, 0] },
  frame3: { k: 'frame3', start: I3 },
  count: { k: 'count', max: 9 },
  order: { k: 'order', tiles: ['a', 'b', 'c'] },
  choice: { k: 'choice', options: [card, card, card] },
  pick: { k: 'pick', options: [card, card, card] },
};

describe('coach: one cue per widget kind', () => {
  it('every kind has a cue of at most 3 words', () => {
    for (const k of KINDS) {
      expect(coachKind(W[k])).toBe(k);
      expect(COACH[k].text.length, k).toBeGreaterThan(0);
      expect(words(COACH[k].text), `${k}: "${COACH[k].text}"`).toBeLessThanOrEqual(3);
    }
    expect(Object.keys(COACH).sort()).toEqual([...KINDS].sort());
  });
  it('multi-select pick says so; the frame names its ring; frame3 names turning', () => {
    expect(COACH.pick.text).toMatch(/all/i);
    expect(COACH.frame.text).toMatch(/ring/);
    expect(COACH.frame3.text).toMatch(/turn/i);
  });
  it('cues for widgets below the stage sit at its bottom edge', () => {
    for (const k of KINDS) expect(COACH[k].below, k).toBe(['slider', 'count', 'order', 'choice', 'pick'].includes(k));
  });
  it('covers every widget kind a probe uses', () => {
    for (const p of ALL) expect(COACH[coachKind(p.widget(p.generate(rng(1))))], p.id).toBeDefined();
  });
});

describe('untouched Check', () => {
  it('says what to do with this widget (no "?" talk where there is no ?)', () => {
    for (const k of KINDS) {
      if (k === 'order') continue;
      const note = untouchedNote(W[k]);
      expect(note, k).toBe(UNTOUCHED[k as Exclude<CoachKind, 'order'>]);
      if (!['point', 'numberline'].includes(k)) expect(note, k).not.toMatch(/\?/);
    }
    expect(untouchedNote(W.sketch)).toMatch(/draw/i);
    expect(untouchedNote(W.slider)).toMatch(/slide/i);
    expect(untouchedNote(W.frame3)).toMatch(/turn/i);
  });
  it('an untouched widget commits nothing, except order, which commits the order on screen', () => {
    for (const k of KINDS) {
      const got = toCommit(W[k], null, line);
      if (k === 'order') expect(got).toEqual([0, 1, 2]);
      else expect(got, k).toBeNull();
    }
    expect(toCommit(W.order, null, line)).toEqual(startValue(W.order, line));
  });
  it('a pick toggled back to empty counts as untouched, not as a wrong answer', () => {
    expect(toCommit(W.pick, [], line)).toBeNull();
    expect(toCommit(W.pick, [0, 2], line)).toEqual([0, 2]);
    expect(toCommit(W.count, 0 as Prediction, line)).toBe(0);           // a real 0 is an answer
    expect(toCommit(W.sketch, [], line)).toEqual([]);                    // only pick treats [] as untouched
  });
  it('no pick probe ever has an empty truth (so [] is never right)', () => {
    for (const p of ALL) for (let s = 1; s <= 5; s++) {
      const i = p.generate(rng(s));
      if (p.widget(i).k === 'pick') expect((p.truth(i) as number[]).length, p.id).toBeGreaterThan(0);
    }
  });
});

describe('arithmetic: the ? never starts on a given point', () => {
  it('number-line probes start their ghost off every given dot', () => {
    for (const p of ALL.filter((q) => q.id.startsWith('arith.'))) for (let s = 1; s < 40; s++) {
      const i = p.generate(rng(s)), w = p.widget(i), sc = p.scene(i, 1);
      if (sc.dim !== 2 || !(w.k === 'value' && w.display === 'numberline')) continue;
      const x = startValue(w, sc) as number;
      for (const e of sc.els) if (e.k === 'point' && e.role !== 'fixed') expect(Math.hypot(e.at[0] - x, e.at[1]), `${p.id} seed ${s}`).toBeGreaterThan(0.5);
    }
  });
});

// ───────────── stage cues (static render) ─────────────
const stage = (widget: Widget, extra: Record<string, unknown> = {}) =>
  renderToStaticMarkup(h(Stage2D, { scene: line, widget, value: null, onChange: () => {}, ...extra }));
const dom = (widget: Widget, extra: Record<string, unknown> = {}) =>
  renderToStaticMarkup(h(DomWidget, { widget, value: null, onChange: () => {}, locked: false, ...extra }));

describe('stage: ghost hand and handle cues', () => {
  it('plays the ghost hand only while coaching', () => {
    for (const k of ['point', 'vector', 'frame', 'angle', 'numberline', 'interval', 'sketch'] as const) {
      expect(stage(W[k], { coach: true }), k).toContain('ghost2d');
      expect(stage(W[k]), k).not.toContain('ghost2d');
      const touched = k === 'sketch' ? Array(20).fill(1) : startValue(W[k], line);
      expect(stage(W[k], { coach: true, value: touched }), `${k} touched`).not.toContain('ghost2d');
    }
  });
  it('a given point under the untouched handle is drawn again on top', () => {
    const html = stage(W.numberline);
    expect(html).toContain('class="covered"');
    expect(stage(W.numberline, { value: 12 })).not.toContain('class="covered"');
  });
  it('a covered given point keeps its name, shown below (its usual spot is under the ?)', () => {
    const named: Scene2 = { ...line, els: [line.els[0]!, { k: 'point', at: [7, 0], role: 'given', size: 8, label: 'Q' }] };
    const html = renderToStaticMarkup(h(Stage2D, { scene: named, widget: W.numberline, value: null, onChange: () => {} }));
    const covered = html.slice(html.indexOf('class="covered"'));
    expect(covered).toMatch(/<text[^>]*>Q<\/text>/);
  });
  it('the frame shows its turn arc until it has been turned, and the ring says "Turn"', () => {
    expect(stage(W.frame)).toContain('turn-cue');
    expect(stage(W.frame)).toContain('<title>Turn</title>');
    expect(stage(W.frame, { value: { x: 2, y: 0, t: 0 } })).toContain('turn-cue');
    expect(stage(W.frame, { value: { x: 0, y: 0, t: 0.5 } })).not.toContain('turn-cue');
  });
  it('the interval marks both ends with a ?', () => {
    expect(stage(W.interval).match(/class="qmark"/g)).toHaveLength(2);
  });
});

describe('widgets below the stage', () => {
  it('show the ghost hand while coaching, never after a change', () => {
    for (const k of ['slider', 'count', 'order', 'choice', 'pick', 'frame3'] as const) {
      expect(dom(W[k], { coach: true }), k).toContain('ghost-cursor');
      expect(dom(W[k]), k).not.toContain('ghost-cursor');
    }
    expect(dom(W.pick, { coach: true }).match(/ghost-cursor/g)).toHaveLength(2);   // two taps: more than one card
    expect(dom(W.count, { coach: true, value: 3 })).not.toContain('ghost-cursor');
  });
  it('pick looks multi-select: check boxes and "One or more"; choice has neither', () => {
    const p = dom(W.pick), c = dom(W.choice);
    expect(p).toContain('One or more');
    expect(p.match(/w-box/g)).toHaveLength(3);
    expect(c).not.toContain('One or more');
    expect(c).not.toContain('w-box');
    expect(dom(W.pick, { value: [1] })).toContain('w-box on');
  });
  it('frame3 outlines its turn buttons until touched', () => {
    expect(dom(W.frame3)).toContain('w-turns untouched');
    expect(dom(W.frame3, { value: I3 })).not.toContain('untouched');
  });
});
