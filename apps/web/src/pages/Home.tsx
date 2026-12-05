// Home: one big Start, what is next, and how far through the book you are.
import { isDue } from '@crucible/engine';
import { useLearner, plan, streak } from '../store/learner.ts';
import { concepts, byId, LAYER_TITLES } from '../data.ts';

const CHAPTERS: { key: string; title: string }[] = [
  { key: 'F', title: 'Foundations' },
  { key: '1', title: '1 · Introduction' }, { key: '2', title: '2 · Rigid motion' }, { key: '3', title: '3 · Kinematics' },
  { key: '4', title: '4 · Dynamics & control' }, { key: '5', title: '5 · Hand kinematics' }, { key: '6', title: '6 · Hand dynamics' },
  { key: '7', title: '7 · Nonholonomic systems' }, { key: '8', title: '8 · Nonholonomic planning' }, { key: '9', title: '9 · Future' },
  { key: 'A', title: 'A · Lie groups' }, { key: 'B', title: 'B · Screw theory' },
];
const chapterOf = (id: string) => { const b = byId.get(id)?.book ?? []; return b.length ? String(b[0]!.ch) : 'F'; };

export function Home() {
  const L = useLearner();
  if (!L.ready) return <div className="center-note eyebrow">Loading…</div>;
  const next = plan(L, 0);
  const due = [...L.cards.values()].filter((c) => isDue(c, Date.now())).length;
  const learned = [...L.states.values()].filter((s) => s.status === 'learned' || s.status === 'mastered').length;
  const mastered = [...L.states.values()].filter((s) => s.status === 'mastered').length;
  const flagged = [...L.states.entries()].filter(([, s]) => s.flagged);
  const first = L.attempts.length === 0;
  const days = streak(L.attempts);

  return (
    <div className="home">
      <section className="today">
        {first ? (
          <>
            <div className="eyebrow">Start at the very beginning</div>
            <h1>Predict first.<br />Then see.</h1>
            <ol className="how">
              <li><span className="n">1</span><span><b>Look</b> at the picture.</span></li>
              <li><span className="n">2</span><span><b>Drag the ?</b> to your guess.</span></li>
              <li><span className="n">3</span><span><b>Check.</b> Wrong? Hints appear until you get it.</span></li>
            </ol>
            <p className="eyebrow">From 1 + 1 to the last page of the book. Nothing skipped.</p>
          </>
        ) : (
          <>
            <div className="eyebrow">{days > 0 ? `${days}-day streak` : 'Welcome back'}</div>
            <h1>{next ? byId.get(next.concept)?.title : 'All caught up'}</h1>
            <p className="eyebrow">{next ? `${next.kind === 'review' ? 'Review' : 'Next up'} · ${LAYER_TITLES[byId.get(next.concept)!.layer]}` : 'Nothing is due. Come back later.'}</p>
          </>
        )}
        <a className={`primary huge as-link ${next ? '' : 'disabled'}`} href={next ? '#/learn' : undefined}>{first ? 'Start with addition →' : 'Continue →'}</a>
        <div className="today-stats">
          <div><b>{due}</b><span>reviews due</span></div>
          <div><b>{learned}</b><span>learned</span></div>
          <div><b>{mastered}</b><span>mastered</span></div>
          <div className={flagged.length ? 'warn' : ''}><b>{flagged.length}</b><span>flagged</span></div>
        </div>
      </section>
      <section className="book">
        <div className="eyebrow">Through the book</div>
        <ul className="chapters">
          {CHAPTERS.map((ch) => {
            const ids = concepts.filter((c) => chapterOf(c.id) === ch.key).map((c) => c.id);
            if (!ids.length) return null;
            const l = ids.filter((id) => ['learned', 'mastered'].includes(L.states.get(id)?.status ?? '')).length;
            const m = ids.filter((id) => L.states.get(id)?.status === 'mastered').length;
            return <li key={ch.key}>
              <span className="ch-title">{ch.title}</span>
              <span className="bar"><span className="l" style={{ width: `${(100 * l) / ids.length}%` }} /><span className="m" style={{ width: `${(100 * m) / ids.length}%` }} /></span>
              <span className="ch-n">{l}/{ids.length}</span>
            </li>;
          })}
        </ul>
        {flagged.length > 0 && <>
          <div className="eyebrow" style={{ marginTop: 24 }}>Flagged · answer shown 3+ times</div>
          <div className="chips">{flagged.slice(0, 12).map(([id]) => <a key={id} className="chip warn" href={`#/practice/${id}`}>{byId.get(id)?.title}</a>)}</div>
        </>}
      </section>
    </div>
  );
}
