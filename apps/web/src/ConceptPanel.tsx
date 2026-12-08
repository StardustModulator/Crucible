import { byId, dependents, ancestors, pathFromRoot, depth, LAYER_TITLES } from './data.ts';
import { useLearner, probesOf, orderOf } from './store/learner.ts';
import { blockers, firstOpen } from './learn/practice.ts';
import { Title } from './stage/rich.tsx';
import { byId as probeById } from '@crucible/probes';
import { promptOf, solvedProbes } from '@crucible/engine';

const STATUS: Record<string, string> = { locked: 'Locked', frontier: 'Ready to learn', learned: 'Learned', mastered: 'Mastered', soon: 'Coming soon' };

function Chip({ id, onSelect }: { id: string; onSelect: (id: string) => void }) {
  const c = byId.get(id);
  if (!c) return <span className="chip missing">{id}</span>;
  return <button className={`chip L-${c.layer}`} onClick={() => onSelect(id)}><Title text={c.title} /></button>;
}

export function ConceptPanel({ id, onSelect }: { id: string | null; onSelect: (id: string) => void }) {
  const learner = useLearner();
  if (!id) return (
    <aside className="panel empty">
      <div className="eyebrow">The map</div>
      <ol>
        <li>Each box is one idea.</li>
        <li>Addition is at the bottom. The book is at the top.</li>
        <li>Red edge: straight from the book.</li>
        <li>Click a box to see it.</li>
      </ol>
    </aside>
  );
  const c = byId.get(id)!;
  const chain = pathFromRoot(id);
  const below = ancestors(id).size;
  const unlocks = dependents.get(id) ?? [];
  const st = learner.states.get(id);
  const nProbes = probesOf(id).length;
  const solved = solvedProbes(learner.attempts);
  const open = !!st && st.status !== 'locked';   // nothing is practisable until the learner has loaded and the concept is open
  // a locked concept shows what it waits for (its prerequisites not yet learned) and where to start, not a solved count
  const needs = open ? [] : blockers(c.prereqs, learner.states);
  const start = open || !learner.ready ? null : firstOpen(id, (x) => byId.get(x)?.prereqs ?? [], learner.states, orderOf);
  return (
    <aside className="panel">
      {!learner.ready ? <div className="status-row"><span className="eyebrow">Loading…</span></div> :
      <div className={`status-row st-${st?.status ?? 'locked'}${st?.slipping ? ' slipping' : ''}`}>
        <span className="status-pill">{st?.slipping ? 'Slipping' : STATUS[st?.status ?? 'locked']}</span>
        {st && open && st.probesNeeded > 0 && <span className="eyebrow">{st.probesSolved}/{st.probesNeeded} solved{st.reveals ? ` · ${st.reveals} reveal${st.reveals > 1 ? 's' : ''}` : ''}{st.flagged ? ' · flagged' : ''}</span>}
        {nProbes > 0 && open && <a className="primary small as-link" href={`#/practice/${id}`}>Practise →</a>}
        {!open && start && <a className="primary small as-link" href={`#/practice/${start}`}>Start: <Title text={byId.get(start)?.title} /> →</a>}
      </div>}
      {learner.ready && !open && needs.length > 0 && <div className="unlock-row">
        <span className="eyebrow">Opens after</span>
        <div className="chips">{needs.map((p) => <Chip key={p} id={p} onSelect={onSelect} />)}</div>
      </div>}
      <div className="eyebrow">{LAYER_TITLES[c.layer]} · depth {depth.get(id)} · {below} concepts beneath</div>
      <h2><Title text={c.title} /></h2>
      <p className="gist">{c.gist}</p>

      <section>
        <div className="eyebrow">Prediction tasks ({nProbes})</div>
        {nProbes === 0 ? <span className="root">Coming soon.</span> :
          <ol className="probes">{probesOf(id).map((pid) => {
            const p = probeById.get(pid)!, done = solved.has(pid);
            return <li key={pid} className={done ? 'done' : ''}>
              {open ? <a href={`#/practice/${pid}`}>{promptOf(p)}</a> : <span>{promptOf(p)}</span>}{done && <span className="tick"> ✓</span>}
            </li>;
          })}</ol>}
      </section>

      {c.book.length > 0 && (
        <section>
          <div className="eyebrow">In the book</div>
          <ul className="refs">{c.book.map((r, i) => <li key={i}><b>§{r.sec}</b> <span>p. {r.pages.join(', ')}</span></li>)}</ul>
        </section>
      )}

      <section>
        <div className="eyebrow">Needs ({c.prereqs.length})</div>
        <div className="chips">{c.prereqs.length ? c.prereqs.map((p) => <Chip key={p} id={p} onSelect={onSelect} />) : <span className="root">Root: nothing comes before this.</span>}</div>
      </section>
      <section>
        <div className="eyebrow">Unlocks ({unlocks.length})</div>
        <div className="chips">{unlocks.map((p) => <Chip key={p} id={p} onSelect={onSelect} />)}</div>
      </section>
      <section>
        <div className="eyebrow">Full ladder from addition ({chain.length} steps)</div>
        <ol className="chain">{chain.map((x) => <li key={x}><button onClick={() => onSelect(x)}><Title text={byId.get(x)?.title ?? x} /></button></li>)}</ol>
      </section>
    </aside>
  );
}
