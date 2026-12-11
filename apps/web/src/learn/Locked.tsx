// A locked concept reached by URL: what it needs, and where to start instead.
import { blockers, firstOpen } from './practice.ts';
import { useLearner, orderOf, startAt, skipCount } from '../store/learner.ts';
import { chapterFor } from '../chapters.ts';
import { byId } from '../data.ts';
import { Title } from '../stage/rich.tsx';

export function Locked({ id }: { id: string }) {
  const L = useLearner();
  const c = byId.get(id)!;
  const needs = blockers(c.prereqs, L.states);
  const start = firstOpen(id, (x) => byId.get(x)?.prereqs ?? [], L.states, orderOf);
  return (
    <div className="caught-up locked">
      <div className="status-row st-locked"><span className="status-pill">Locked</span></div>
      <h1><Title text={c.title} /></h1>
      <div className="needs">
        <span className="eyebrow">Needs:</span>
        <div className="chips">{needs.map((p) => <a key={p} className={`chip L-${byId.get(p)?.layer}`} href={`#/map/${p}`}><Title text={byId.get(p)?.title} /></a>)}</div>
      </div>
      {start && <a className="primary as-link" href={`#/practice/${start}`}>Start: <Title text={byId.get(start)?.title} /> →</a>}
      <StartHere id={id} />
      <a className="muted small" href={`#/map/${id}`}>See on map</a>
    </div>
  );
}

/** Skip the climb: take everything beneath `id` as known and learn it now, on its chapter's route. */
export function StartHere({ id }: { id: string }) {
  const L = useLearner();
  const ch = chapterFor(id, L.route?.chapter);
  if (!ch) return null;
  const n = skipCount(L, [id]);
  return <button className="link-btn" onClick={() => void startAt(ch, [id]).then(() => { location.hash = '#/learn'; })}>I know what's beneath: start here{n ? ` (skips ${n})` : ''}</button>;
}
