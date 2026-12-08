// Learner-journey details: titles keep their case, the router follows a URL rewritten in place, a
// locked concept says what it waits for, an empty session says when the next review comes, and the
// SVG ghost hand rests still when the learner asked for less motion.
import { describe, it, expect, vi, afterEach } from 'vitest';
import type { Attempt } from '@crucible/engine';
import { readFileSync } from 'node:fs';
import { createElement as h } from 'react';
import { renderToStaticMarkup } from 'react-dom/server';

const rows = vi.hoisted(() => [] as { probe: string; seed: number; at: number }[]);   // the stored attempts
vi.mock('../src/store/db.ts', () => {
  const table = { add: async () => 1, toArray: async () => [], orderBy: () => ({ toArray: async () => [] }), get: async () => undefined, put: async () => undefined, bulkPut: async () => undefined };
  const attempts = { ...table, add: async (a: (typeof rows)[number]) => { rows.push(a); return rows.length; }, orderBy: () => ({ toArray: async () => [...rows].sort((a, b) => a.at - b.at) }) };
  return {
    DEFAULT_SETTINGS: { revealAfterHints: 0, dailyRevealBudget: null, lockOnReviews: false, holdToReveal: true },
    db: { attempts, cards: table, meta: table, transaction: async (...args: unknown[]) => (args.at(-1) as () => Promise<void>)() },
  };
});

const { Title } = await import('../src/stage/rich.tsx');
const { parseRoute, replaceRoute, ROUTE_REPLACED } = await import('../src/route.ts');
const { waitText, waitNote } = await import('../src/learn/recap.ts');
const { Ghost2D } = await import('../src/stage/Ghost.tsx');
const { ConceptPanel } = await import('../src/ConceptPanel.tsx');
const { loadLearner, getLearner, recordLeaving, nextAt, OUTBOX_KEY } = await import('../src/store/learner.ts');
const { byId } = await import('../src/data.ts');

const css = (f: string) => readFileSync(new URL(`../src/${f}`, import.meta.url), 'utf8');

describe('titles keep their own case (J1)', () => {
  it('a title is wrapped so an uppercase label never changes it, with its math rendered', () => {
    expect(renderToStaticMarkup(h(Title, { text: 'Series for e^x' }))).toMatch(/^<span class="cased"><span><span>Series for e<\/span><\/span><sup><span>x<\/span><\/sup><\/span>$/);
    expect(css('styles.css')).toMatch(/\.cased\s*\{\s*text-transform:\s*none;/);
  });
});

describe('the route follows a URL rewritten in place (J3)', () => {
  afterEach(() => vi.unstubAllGlobals());
  it('parses the hash into parts', () => {
    expect(parseRoute('#/practice/algebra.inequalities/paint')).toEqual(['practice', 'algebra.inequalities', 'paint']);
    expect(parseRoute('')).toEqual([]);
    expect(parseRoute('#/map/a%20b')).toEqual(['map', 'a b']);
  });
  it('replaceRoute rewrites the URL without a history entry and tells the router', () => {
    const loc = { hash: '#/practice/arith.add' }, sent: string[] = [];
    vi.stubGlobal('location', loc);
    vi.stubGlobal('history', { state: null, replaceState: (_s: unknown, _t: string, url: string) => { loc.hash = url; } });
    vi.stubGlobal('dispatchEvent', (e: Event) => { sent.push(e.type); return true; });
    replaceRoute('#/learn');
    expect(loc.hash).toBe('#/learn');
    expect(sent).toEqual([ROUTE_REPLACED]);
    replaceRoute('#/learn');                       // already there: nothing to say
    expect(sent).toEqual([ROUTE_REPLACED]);
  });
});

describe('a locked concept on the map panel (J4)', () => {
  it('shows what it waits for and where to start, not a solved count', async () => {
    await loadLearner();                            // a new learner: only addition (and subtraction) are open
    const locked = 'arith.multiply';
    expect(byId.get(locked)!.prereqs).toContain('arith.add');
    const html = renderToStaticMarkup(h(ConceptPanel, { id: locked, onSelect: () => {} }));
    expect(html).toContain('Locked');
    expect(html).not.toMatch(/\d+\/\d+ solved/);
    expect(html).toContain('Opens after');
    expect(html).toContain(byId.get('arith.add')!.title);
    expect(html).toMatch(/href="#\/practice\/arith\.[a-z-]+">Start: /);
    expect(nextAt(getLearner(), 12_345)).toBe(12_345);   // a task now: "now" is the caller's clock, so wait <= now holds (J5)
    const open = renderToStaticMarkup(h(ConceptPanel, { id: 'arith.add', onSelect: () => {} }));
    expect(open).toMatch(/0\/\d+ solved/);
    expect(open).not.toContain('Opens after');
  });
});

describe('nothing to serve now (J5)', () => {
  const MIN = 60_000, now = 1_000_000_000;
  it('says how long until the next review', () => {
    expect(waitText(20_000)).toBe('in a minute');
    expect(waitText(42 * MIN - 5)).toBe('in 42 min');
    expect(waitText(3 * 60 * MIN)).toBe('in 3 h');
    expect(waitText(26 * 60 * MIN)).toBe('tomorrow');
    expect(waitText(4 * 24 * 60 * MIN)).toBe('in 4 days');
  });
  it('a review Home counts as due but resting after a try is named, with when it comes back', () => {
    expect(waitNote(1, now + 42 * MIN, now)).toEqual({ title: 'Next review in 42 min.', note: '1 review due · resting after your last try', short: 'Next review in 42 min · 1 review due', ready: false });
    expect(waitNote(0, now + 2 * 60 * MIN, now).short).toBe('All caught up · next review in 2 h');
    expect(waitNote(0, now + 3 * 24 * 60 * MIN, now)).toMatchObject({ title: 'All caught up.', note: expect.stringContaining('Next review in 3 days.'), ready: false });
    expect(waitNote(0, null, now).note).toContain('Come back later.');
    expect(waitNote(2, null, now).note).toBe('2 reviews due · resting after your last try');   // never "no reviews are due" while Home counts some
    expect(waitNote(1, now - 1, now)).toMatchObject({ title: 'Ready again.', ready: true });
  });
});

describe('the SVG ghost hand and reduced motion (J6)', () => {
  const props = { path: 'M136,144 L100,100 L154,70', approach: 0.4, at: [100, 100] as const };
  it('moves by default and rests on the handle, without animation, when motion is reduced', () => {
    expect(renderToStaticMarkup(h(Ghost2D, props))).toContain('<animateMotion');
    const still = renderToStaticMarkup(h(Ghost2D, { ...props, still: true }));
    expect(still).not.toMatch(/<animate/);
    expect(still).toContain('translate(100.0,100.0)');
  });
  it('the CSS side stops the handle pulse too', () => {
    const reduce = css('stage/stage.css').split('@media (prefers-reduced-motion: reduce)')[1] ?? '';
    expect(reduce).toMatch(/\.ghost-cursor \{ animation: none/);
    expect(reduce).toMatch(/\.handle\.pulse \.knob/);
  });
});

describe('a task left as the page closes (J2)', () => {
  afterEach(() => vi.unstubAllGlobals());
  it('waits in a localStorage outbox until IndexedDB has it, and is filed once on the next load', async () => {
    const mem = new Map<string, string>();
    vi.stubGlobal('localStorage', { getItem: (k: string) => mem.get(k) ?? null, setItem: (k: string, v: string) => void mem.set(k, String(v)), removeItem: (k: string) => void mem.delete(k) });
    const a: Attempt = { probe: 'arith.add/hop', concept: 'arith.add', seed: 9, at: 1000, tries: 2, hintsSeen: 1, revealed: false, correct: false, ms: 900, review: false, left: true };
    mem.set(OUTBOX_KEY, JSON.stringify([a]));                 // the tab closed before IndexedDB had it
    await loadLearner();
    expect(getLearner().attempts.filter((x) => x.seed === 9)).toEqual([a]);
    expect(rows.filter((x) => x.seed === 9)).toHaveLength(1);
    expect(mem.has(OUTBOX_KEY)).toBe(false);
    mem.set(OUTBOX_KEY, JSON.stringify([a]));                 // it did reach IndexedDB: never filed twice,
    await Promise.all([loadLearner(), loadLearner()]);        // even when the app loads twice at once
    expect(rows.filter((x) => x.seed === 9)).toHaveLength(1);
    expect(getLearner().attempts.filter((x) => x.seed === 9)).toHaveLength(1);
    // leaving: in the outbox and in memory at once (the planner sees it), out of the outbox once stored
    const b = { ...a, seed: 10, at: 2000 };
    const saving = recordLeaving(b);
    expect(JSON.parse(mem.get(OUTBOX_KEY)!)).toEqual([b]);
    expect(getLearner().attempts.at(-1)).toEqual(b);
    await saving;
    expect(mem.has(OUTBOX_KEY)).toBe(false);
    expect(rows.filter((x) => x.seed === 10)).toHaveLength(1);
  });
});
