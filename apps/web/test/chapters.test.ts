// The book as chapters, routes of stations, and starting anywhere: one definition of a chapter, every
// idea beneath it on exactly one station, a jump that takes as known only what is beneath, and a
// planner that then serves the start point first and never wanders outside the chapter.
import { describe, it, expect } from 'vitest';
import { ChaptersFile } from '@crucible/content/schema';
import { conceptStates, nextTask, bookOrder } from '@crucible/engine';
import meta from '../../../packages/content/meta/chapters.json';
import { CHAPTERS, OWN, chapterClosure, homeChapter, sectionKey, chapterFor, ownSets } from '../src/chapters.ts';
import { chapterRoute } from '../src/book/stations.ts';
import { jumpAssumes, scopeOrder } from '../src/book/scope.ts';
import { pageHit } from '../src/book/page.ts';
import { concepts, byId, ancestors, descendants } from '../src/data.ts';

const KEYS = ['1', '2', '3', '4', '5', '6', '7', '8', '9', 'A', 'B'] as const;

describe('chapters', () => {
  it('the chapter file is valid: every chapter and both appendices, in book order', () => {
    expect(() => ChaptersFile.parse(meta)).not.toThrow();
    expect(CHAPTERS.map((c) => c.key)).toEqual([...KEYS]);
  });
  it('a chapter owns exactly the concepts that cite it', () => {
    for (const k of KEYS) expect(new Set(OWN.get(k)), k).toEqual(new Set(concepts.filter((c) => c.book.some((b) => String(b.ch) === k)).map((c) => c.id)));
    expect(ownSets([{ id: 'x', book: [{ ch: 2, sec: '2.1', pages: [20] }, { ch: 2, sec: '2.2', pages: [30] }] }]).get('2')).toEqual(['x']);   // once
  });
  it('every section a concept cites has a name', () => {
    for (const c of concepts) for (const b of c.book) {
      const ch = CHAPTERS.find((x) => x.key === String(b.ch))!;
      expect(ch.sections[sectionKey(b.sec)], `${c.id} cites §${b.sec}`).toBeTruthy();
    }
  });
  it('section keys', () => {
    expect(sectionKey('2.3.1 Eq 2.24')).toBe('2.3');
    expect(sectionKey('2 intro–2.1')).toBe('2');
    expect(sectionKey('9–9.1')).toBe('9');
    expect(sectionKey('A.2.3 Ex A.11–A.12')).toBe('A.2');
    expect(sectionKey('B')).toBe('B');
  });
  it('a closure holds its chapter and everything beneath it, down to 1 + 1', () => {
    for (const k of KEYS) {
      const cl = chapterClosure(k);
      for (const id of cl) for (const p of byId.get(id)!.prereqs) expect(cl.has(p)).toBe(true);
      expect(cl.has('arith.add')).toBe(true);
    }
  });
  it('the chapter to learn a concept in', () => {
    const rot = concepts.find((c) => homeChapter(c) === '2')!;
    expect(chapterFor(rot.id)).toBe('2');
    expect(chapterFor('arith.add')).toBe('1');                  // a foundation: the first chapter that needs it
    expect(chapterFor('arith.add', '3')).toBe('3');             // … or the route already open, when it holds it
  });
});

describe('a chapter route of stations', () => {
  for (const k of KEYS) it(`chapter ${k}: every idea on exactly one station, few links pointing later`, () => {
    const r = chapterRoute(k);
    const all = r.stations.flatMap((s) => s.concepts);
    expect(new Set(all).size).toBe(all.length);
    expect(new Set(all)).toEqual(r.closure);
    expect(r.stations.length).toBeLessThanOrEqual(26);
    const edges = [...r.closure].reduce((n, id) => n + byId.get(id)!.prereqs.length, 0);
    expect(r.backLinks / edges).toBeLessThan(0.03);
    // foundations first, then earlier chapters, then the chapter's own sections
    const kinds = r.stations.map((s) => s.kind);
    expect(kinds.join(',')).toMatch(/^(foundation,)*foundation(,earlier)*(,section)*$/);
    for (const s of r.stations) for (const n of s.needs) expect(r.stations.findIndex((x) => x.id === n)).toBeGreaterThan(r.stations.indexOf(s));
  });
  it('chapter 3 builds on chapter 2: it has a station for it', () => {
    expect(chapterRoute('3').stations.some((s) => s.id === 'C:2')).toBe(true);
  });
});

describe('starting anywhere', () => {
  const X = 'rigid.rotation-matrix';
  const curriculum = (() => { const o = bookOrder(concepts); return concepts.map((c) => ({ id: c.id, prereqs: c.prereqs, order: o.get(c.id)! })); })();
  const probesOf = () => ['p/1', 'p/2'];

  it('a jump takes as known exactly what is beneath, never the start itself', () => {
    expect(jumpAssumes([X])).toEqual(ancestors(X));
    const s = chapterRoute('2').stations.find((x) => x.kind === 'section')!;
    const j = jumpAssumes(s.concepts);
    for (const id of s.concepts) expect(j.has(id)).toBe(false);
    for (const id of j) expect(s.concepts.some((c) => ancestors(c).has(id))).toBe(true);
  });

  it('after a jump the start point comes first, then what is built on it, and nothing outside the chapter', () => {
    expect(byId.has(X)).toBe(true);
    const assumed = jumpAssumes([X]);
    const scope = scopeOrder('2', [X], assumed);
    expect(scope[0]).toBe(X);
    for (const id of scope) expect(chapterClosure('2').has(id)).toBe(true);
    for (const id of assumed) expect(scope).not.toContain(id);
    // the whole-book planner would wander off to an unrelated foundation; the scoped one starts at X
    const global = nextTask({ concepts: curriculum, probesOf, attempts: [], cards: new Map(), now: 0, assumed });
    expect(global!.concept).not.toBe(X);
    const t = nextTask({ concepts: curriculum, probesOf, attempts: [], cards: new Map(), now: 0, assumed, scope });
    expect(t!.concept).toBe(X);
  });

  it('what is built on the start point comes before the rest of the chapter', () => {
    // a late idea in chapter 3: plenty of the chapter is not built on it
    const r = chapterRoute('3'), Y = r.stations.filter((s) => s.kind === 'section').at(-2)!.concepts.at(-1)!;
    const scope = scopeOrder('3', [Y], jumpAssumes([Y]));
    expect(scope[0]).toBe(Y);
    const ahead = new Set([...descendants(Y)].filter((d) => scope.includes(d)));
    for (const d of [...ahead]) for (const a of ancestors(d)) if (scope.includes(a) && a !== Y) ahead.add(a);
    const others = scope.filter((id) => id !== Y && !ahead.has(id));
    expect(others.length).toBeGreaterThan(0);
    if (ahead.size) expect(Math.max(...[...ahead].map((d) => scope.indexOf(d)))).toBeLessThan(scope.indexOf(others[0]!));
  });

  it('from 1 + 1 nothing is assumed and addition comes first', () => {
    const scope = scopeOrder('2', [], new Set());
    const st = conceptStates(curriculum, probesOf, []);
    expect(scope.find((id) => st.get(id)!.status === 'frontier')).toMatch(/^arith\./);
  });
});

describe("I'm on page N", () => {
  it('finds a page and the ideas it introduces first', () => {
    const c = byId.get('rigid.rotation-matrix')!, n = c.book[0]!.pages[0]!;
    const hit = pageHit(n)!;
    expect(hit.chapter).toBe(String(c.book[0]!.ch));
    expect(hit.cites).toContain(c.id);
    expect(hit.concepts.slice(0, hit.cites.length).sort()).toEqual([...hit.cites].sort());
  });
  it('front matter and unknown pages', () => {
    expect(pageHit(0)).toBeNull();
    expect(pageHit(10_000)).toBeNull();
    expect(pageHit(450)?.chapter ?? null).toBeNull();          // the index: no chapter
  });
});
