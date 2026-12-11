// Progress: per-layer mastery, flagged concepts and the "Show answer" log.
import { dayOf } from '@crucible/engine';
import { useLearner, revealsBeforeSolve, revealsToday } from '../store/learner.ts';
import { concepts, byId, usedLayers, LAYER_TITLES } from '../data.ts';
import { Title } from '../stage/rich.tsx';
import { CHAPTERS, OWN, chapterLabel } from '../chapters.ts';
import { Bar, tally } from '../book/ui.tsx';

export function Progress() {
  const L = useLearner();
  if (!L.ready) return <div className="center-note eyebrow">Loading…</div>;
  const { solvedAfterReveals, stillOpen } = revealsBeforeSolve(L.attempts);
  const total = L.attempts.length, reveals = L.attempts.filter((a) => a.revealed).length;
  const firstTry = L.attempts.filter((a) => a.correct && a.tries === 1 && a.hintsSeen === 0 && !a.revealed).length;
  const week = new Set(Array.from({ length: 7 }, (_, k) => dayOf(Date.now() - k * 864e5)));
  const perDay = [...week].reverse().map((d) => ({ d, n: L.attempts.filter((a) => dayOf(a.at) === d).length }));
  const maxDay = Math.max(1, ...perDay.map((x) => x.n));
  const flagged = [...L.states.entries()].filter(([, s]) => s.flagged).sort((a, b) => b[1].reveals - a[1].reveals);

  return (
    <div className="progress-page">
      <section className="kpis">
        <div><b>{total}</b><span>predictions</span></div>
        <div><b>{total ? Math.round((100 * firstTry) / total) : 0}%</b><span>right first try</span></div>
        <div><b>{reveals}</b><span>answers shown</span></div>
        <div><b>{revealsToday(L)}</b><span>shown today</span></div>
        <div className="week">{perDay.map((x) => <span key={x.d} title={`${x.d}: ${x.n}`} style={{ height: `${8 + (52 * x.n) / maxDay}px` }} className={x.n ? 'on' : ''} />)}<em>last 7 days</em></div>
      </section>
      <div className="cols">
        <section>
          <div className="eyebrow">By chapter · learned of its own ideas</div>
          <ul className="layers">
            {CHAPTERS.map((ch) => {
              const t = tally(L.states, OWN.get(ch.key) ?? []);
              return <li key={ch.key}><a href={`#/book/${ch.key}`}>{chapterLabel(ch.key)} · {ch.title}</a><Bar t={t} /><span className="ch-n">{t.learned}/{t.n}</span></li>;
            })}
          </ul>
          <div className="eyebrow" style={{ marginTop: 28 }}>By subject</div>
          <ul className="layers">
            {usedLayers.map((l) => {
              const ids = concepts.filter((c) => c.layer === l).map((c) => c.id);
              const st = ids.map((id) => L.states.get(id)?.status);
              const le = st.filter((s) => s === 'learned' || s === 'mastered').length, ma = st.filter((s) => s === 'mastered').length;
              return <li key={l}><span>{LAYER_TITLES[l]}</span><span className="bar"><span className="l" style={{ width: `${(100 * le) / ids.length}%` }} /><span className="m" style={{ width: `${(100 * ma) / ids.length}%` }} /></span><span className="ch-n">{le}/{ids.length}</span></li>;
            })}
          </ul>
        </section>
        <section>
          <div className="eyebrow">Flagged · answer shown 3+ times</div>
          {flagged.length ? <ul className="log">{flagged.map(([id, s]) => <li key={id}><a href={`#/practice/${id}`}><Title text={byId.get(id)?.title} /></a><span className="pill warn">{s.reveals} shown</span></li>)}</ul> : <p className="muted">None. Keep it that way.</p>}
          <div className="eyebrow" style={{ marginTop: 28 }}>Answer shown, not yet solved alone</div>
          {stillOpen.length ? <ul className="log">{stillOpen.map((x) => { const c = L.attempts.find((a) => a.probe === x.probe)!.concept; return <li key={x.probe}><a href={`#/practice/${c}`}><Title text={byId.get(c)?.title} /></a><span className="pill">{x.reveals}× shown</span></li>; })}</ul> : <p className="muted">Nothing open.</p>}
          <div className="eyebrow" style={{ marginTop: 28 }}>Solved after seeing the answer</div>
          {solvedAfterReveals.length ? <ul className="log">{solvedAfterReveals.slice(-20).reverse().map((x, k) => <li key={k}><span><Title text={byId.get(x.concept)?.title} /></span><span className="pill">{x.reveals}× shown first</span><span className="muted">{dayOf(x.at)}</span></li>)}</ul> : <p className="muted">Nothing yet.</p>}
          <p className="muted small">Limit answers in <a href="#/settings">Settings</a>.</p>
        </section>
      </div>
    </div>
  );
}
