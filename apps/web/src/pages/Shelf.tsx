// Shelf: every concept the learner has learned, with its idea in one or two sentences,
// grouped by book chapter (foundations first). The learner's own reference — nothing else needed.
import { useState } from 'react';
import { useLearner, orderOf } from '../store/learner.ts';
import { concepts, LAYER_TITLES } from '../data.ts';
import { htmlRich, Title } from '../stage/rich.tsx';
import type { Concept } from '@crucible/content/schema';

const CHAPTER: Record<string, string> = {
  1: 'Chapter 1 · Introduction', 2: 'Chapter 2 · Rigid body motion', 3: 'Chapter 3 · Manipulator kinematics', 4: 'Chapter 4 · Robot dynamics and control',
  5: 'Chapter 5 · Multifingered hand kinematics', 6: 'Chapter 6 · Hand dynamics and control', 7: 'Chapter 7 · Nonholonomic behavior',
  8: 'Chapter 8 · Nonholonomic motion planning', 9: 'Chapter 9 · Future prospects', A: 'Appendix A · Lie groups and robot kinematics', B: 'Appendix B · Screw calculus software',
};
const chapterOf = (c: Concept): string => {
  const ch = c.book[0]?.ch;
  return ch === undefined ? `F·${c.layer}` : String(ch);
};
const groupTitle = (g: string) => (g.startsWith('F·') ? `Foundations · ${LAYER_TITLES[g.slice(2) as Concept['layer']]}` : CHAPTER[g] ?? `Chapter ${g}`);

export function Shelf() {
  const L = useLearner();
  const [q, setQ] = useState('');
  if (!L.ready) return <div className="center-note eyebrow">Loading…</div>;
  const known = concepts.filter((c) => { const s = L.states.get(c.id)?.status; return s === 'learned' || s === 'mastered'; });
  const needle = q.trim().toLowerCase();
  const shown = needle ? known.filter((c) => c.title.toLowerCase().includes(needle) || c.gist.toLowerCase().includes(needle)) : known;
  const groups = new Map<string, Concept[]>();
  for (const c of [...shown].sort((a, b) => orderOf(a.id) - orderOf(b.id))) (groups.get(chapterOf(c)) ?? groups.set(chapterOf(c), []).get(chapterOf(c))!).push(c);
  const keys = [...groups.keys()].sort((a, b) => (a.startsWith('F·') === b.startsWith('F·') ? orderOf(groups.get(a)![0]!.id) - orderOf(groups.get(b)![0]!.id) : a.startsWith('F·') ? -1 : 1));

  return (
    <div className="shelf-page">
      <header className="shelf-head">
        <div>
          <div className="eyebrow">Your shelf · {known.length} of {concepts.length} ideas</div>
          <h1>Everything you have learned.</h1>
        </div>
        <input className="search" placeholder="Search your shelf" value={q} onChange={(e) => setQ(e.target.value)} />
      </header>
      {!known.length && <p className="muted">Nothing yet. Each idea lands here once you solve all its pictures. <a href="#/learn">Start learning</a>.</p>}
      {keys.map((g) => (
        <section key={g} className="shelf-group">
          <div className="eyebrow">{groupTitle(g)} · {groups.get(g)!.length}</div>
          <div className="cards">
            {groups.get(g)!.map((c) => (
              <article key={c.id} className={`idea-card ${L.states.get(c.id)?.status}${L.states.get(c.id)?.slipping ? ' slipping' : ''}`}>
                <h3><Title text={c.title} /></h3>
                <p>{htmlRich(c.gist)}</p>
                <footer>
                  {c.book[0] && <span className="muted">§{c.book[0].sec}</span>}
                  {L.states.get(c.id)?.status === 'mastered' && <span className="pill">mastered</span>}
                  {L.states.get(c.id)?.slipping && <span className="pill warn">slipping</span>}
                  <span className="spacer" />
                  <a href={`#/map/${c.id}`}>Map</a>
                  <a href={`#/practice/${c.id}`}>Practice</a>
                </footer>
              </article>
            ))}
          </div>
        </section>
      ))}
    </div>
  );
}
