// The Book: every chapter of MLS as a card, where you left off, and "I'm on page N".
import { useEffect, useState } from 'react';
import { useLearner, plan, streak, dueNow, nextAt, routeLeft, type LearnerState } from '../store/learner.ts';
import { waitNote } from '../learn/recap.ts';
import { byId } from '../data.ts';
import { CHAPTERS, OWN, chapterClosure, chapterLabel, chapterByKey } from '../chapters.ts';
import { pageHit, PAGE_MAX } from '../book/page.ts';
import { Bar, tally } from '../book/ui.tsx';
import { Title } from '../stage/rich.tsx';

export function Home() {
  const L = useLearner();
  // a clock like the session's: "Next review in …" counts down, and Continue comes back once a review has rested
  const [, setTick] = useState(0);
  useEffect(() => { const id = setInterval(() => setTick((k) => k + 1), 20_000); return () => clearInterval(id); }, []);
  if (!L.ready) return <div className="center-note eyebrow">Loading…</div>;
  const fresh = L.attempts.length === 0 && !L.route;
  return (
    <div className="book-home">
      <section className="today">
        {fresh ? <Welcome /> : <Resume L={L} />}
        <PageJump />
      </section>
      <section className="book-chapters">
        <div className="eyebrow">The book · pick a chapter, start anywhere in it</div>
        <ol className="ch-cards">
          {CHAPTERS.map((ch) => {
            const own = OWN.get(ch.key) ?? [], t = tally(L.states, own), here = L.route?.chapter === ch.key;
            return (
              <li key={ch.key}>
                <a className={`ch-card${ch.overview ? ' overview' : ''}${here ? ' here' : ''}`} href={`#/book/${ch.key}`}>
                  <span className="eyebrow">{chapterLabel(ch.key)} · pp. {ch.pages[0]}–{ch.pages[1]}{here ? ' · you are here' : ''}</span>
                  <b className="ch-name">{ch.title}</b>
                  <span className="ch-goal">{ch.goal}</span>
                  <Bar t={t} />
                  <span className="ch-meta">{own.length} ideas · {chapterClosure(ch.key).size} from 1 + 1</span>
                </a>
              </li>
            );
          })}
        </ol>
      </section>
    </div>
  );
}

function Welcome() {
  return (<>
    <div className="eyebrow">Murray · Li · Sastry, one picture at a time</div>
    <h1>Predict first.<br />Then see.</h1>
    <ol className="how">
      <li><span className="n">1</span><span><b>Pick a chapter</b>, or the page you are on.</span></li>
      <li><span className="n">2</span><span><b>Start anywhere</b>: what is beneath counts as known.</span></li>
      <li><span className="n">3</span><span><b>Drag the ?</b> to your guess. Hints until you get it.</span></li>
    </ol>
    <div className="btn-row">
      <a className="primary huge as-link" href="#/book/2">Open Chapter 2 →</a>
      <a className="secondary as-link" href="#/learn">Start at 1 + 1</a>
    </div>
  </>);
}

function Resume({ L }: { L: LearnerState }) {
  const next = plan(L, 0);
  const due = dueNow(L).length;   // the same reviews a session serves first
  const now = Date.now(), wait = next ? null : waitNote(due, nextAt(L, now), now);
  const days = streak(L.attempts);
  const ch = L.route ? chapterByKey.get(L.route.chapter) : undefined;
  const left = L.route ? routeLeft(L).length : null;
  const learned = [...L.states.values()].filter((s) => s.status === 'learned' || s.status === 'mastered').length;
  const mastered = [...L.states.values()].filter((s) => s.status === 'mastered').length;
  const flagged = [...L.states.entries()].filter(([, s]) => s.flagged);
  return (<>
    <div className="eyebrow">{ch ? `${chapterLabel(ch.key)} · ${ch.title}${left !== null ? ` · ${left} left` : ''}` : days > 0 ? `${days}-day streak` : 'The whole book, from 1 + 1'}</div>
    <h1>{next ? <Title text={byId.get(next.concept)?.title} /> : left === 0 ? 'Chapter done.' : wait!.title.replace(/\.$/, '')}</h1>
    <p className="eyebrow">{next ? (next.kind === 'review' ? 'Review' : 'Next up') : wait!.note}</p>
    <div className="btn-row">
      <a className={`primary huge as-link ${next ? '' : 'disabled'}`} href={next ? '#/learn' : undefined}>Continue →</a>
      {ch && <a className="secondary as-link" href={`#/book/${ch.key}${next ? `/${next.concept}` : ''}`}>See the route</a>}
    </div>
    <div className="today-stats">
      <div><b>{due}</b><span>reviews due</span></div>
      <div><b>{learned}</b><span>learned</span></div>
      <div><b>{mastered}</b><span>mastered</span></div>
      <div className={flagged.length ? 'warn' : ''}><b>{flagged.length}</b><span>flagged</span></div>
    </div>
    {flagged.length > 0 && <>
      <div className="eyebrow" style={{ marginTop: 24 }}>Flagged · answer shown 3+ times</div>
      <div className="chips">{flagged.slice(0, 12).map(([id]) => <a key={id} className="chip warn" href={`#/practice/${id}`}><Title text={byId.get(id)?.title} /></a>)}</div>
    </>}
  </>);
}

/** "I'm on page N": opens that page's chapter with the page's concepts picked out. */
export function PageJump() {
  const [v, setV] = useState('');
  const [note, setNote] = useState<string | null>(null);
  const go = () => {
    const n = Number(v);
    const hit = Number.isInteger(n) ? pageHit(n) : null;
    if (!hit) { setNote(`Pages 1–${PAGE_MAX}.`); return; }
    if (!hit.chapter || !hit.concepts.length) { setNote(`Page ${n} has no ideas to learn.`); return; }
    location.hash = `#/book/${hit.chapter}/p${n}`;
  };
  return (
    <form className="page-jump" onSubmit={(e) => { e.preventDefault(); go(); }}>
      <label className="eyebrow" htmlFor="page-n">Reading the book? I'm on page</label>
      <div className="page-row">
        <input id="page-n" className="search" inputMode="numeric" placeholder="e.g. 42" value={v} onChange={(e) => { setV(e.target.value.replace(/\D/g, '')); setNote(null); }} />
        <button className="secondary" type="submit" disabled={!v}>Go</button>
      </div>
      {note && <span className="muted small">{note}</span>}
    </form>
  );
}
