// Home: one big Start, what is next, and how far through the book you are.
import { useLearner, plan, streak, dueNow } from '../store/learner.ts';
import { concepts, pages, byId, LAYER_TITLES } from '../data.ts';
import { CHAPTERS, chapterSets } from '../chapters.ts';

/** Each chapter's true concept set, from the page map (every chapter 1–9 and both appendices). */
const SETS = chapterSets(pages, concepts);

export function Home() {
  const L = useLearner();
  if (!L.ready) return <div className="center-note eyebrow">Loading…</div>;
  const next = plan(L, 0);
  const due = dueNow(L).length;   // the same reviews a session serves first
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
            const ids = SETS.get(ch.key) ?? [];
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
