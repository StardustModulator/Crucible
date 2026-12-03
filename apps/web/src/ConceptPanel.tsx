import { byId, dependents, ancestors, pathFromRoot, depth, LAYER_TITLES } from './data.ts';

function Chip({ id, onSelect }: { id: string; onSelect: (id: string) => void }) {
  const c = byId.get(id);
  if (!c) return <span className="chip missing">{id}</span>;
  return <button className={`chip L-${c.layer}`} onClick={() => onSelect(id)}>{c.title}</button>;
}

export function ConceptPanel({ id, onSelect }: { id: string | null; onSelect: (id: string) => void }) {
  if (!id) return (
    <aside className="panel empty">
      <div className="eyebrow">How to review</div>
      <ol>
        <li>Every box is one concept a learner masters by predicting.</li>
        <li>Arithmetic is at the bottom; the book's chapters at the top.</li>
        <li>Boxes with a red edge come straight from the book.</li>
        <li>Click any concept to see what it needs and what it unlocks.</li>
      </ol>
    </aside>
  );
  const c = byId.get(id)!;
  const chain = pathFromRoot(id);
  const below = ancestors(id).size;
  const unlocks = dependents.get(id) ?? [];
  return (
    <aside className="panel">
      <div className="eyebrow">{LAYER_TITLES[c.layer]} · depth {depth.get(id)} · {below} concepts beneath</div>
      <h2>{c.title}</h2>
      <p className="gist">{c.gist}</p>

      <section>
        <div className="eyebrow">Prediction tasks</div>
        <ol className="probes">{c.probes.map((p, i) => <li key={i}>{p}</li>)}</ol>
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
        <ol className="chain">{chain.map((x) => <li key={x}><button onClick={() => onSelect(x)}>{byId.get(x)?.title ?? x}</button></li>)}</ol>
      </section>
    </aside>
  );
}
