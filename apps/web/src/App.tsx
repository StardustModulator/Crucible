import { useEffect, useState, useSyncExternalStore } from 'react';
import { ConceptMap } from './ConceptMap.tsx';
import { ConceptPanel } from './ConceptPanel.tsx';
import { concepts, pages, byId, usedLayers, LAYER_TITLES } from './data.ts';

const MIN_WIDTH = 1100;

/** Crucible is desktop-only: narrow or touch-only screens get one clear message. */
function useIsDesktop() {
  return useSyncExternalStore(
    (cb) => { addEventListener('resize', cb); return () => removeEventListener('resize', cb); },
    () => innerWidth >= MIN_WIDTH && matchMedia('(any-pointer: fine)').matches,
  );
}

function useHashSelection(): [string | null, (id: string | null) => void] {
  const read = () => { const m = location.hash.match(/^#\/c\/([\w.-]+)/); return m && byId.has(m[1]!) ? m[1]! : null; };
  const [sel, setSel] = useState<string | null>(read);
  useEffect(() => { const f = () => setSel(read()); addEventListener('hashchange', f); return () => removeEventListener('hashchange', f); }, []);
  return [sel, (id) => { location.hash = id ? `#/c/${id}` : '#/'; }];
}

export function App() {
  const desktop = useIsDesktop();
  const [selected, select] = useHashSelection();
  const [query, setQuery] = useState('');
  if (!desktop) return (
    <main className="gate">
      <div className="mark" aria-hidden />
      <h1>Crucible needs a desktop or laptop.</h1>
      <p className="eyebrow">Open this page on a screen at least {MIN_WIDTH} px wide, with a mouse or trackpad.</p>
    </main>
  );
  const bookConcepts = concepts.filter((c) => c.book.length).length;
  return (
    <div className="shell">
      <header className="topbar">
        <a className="brand" href="#/"><span className="mark" aria-hidden /><b>Crucible</b></a>
        <span className="eyebrow">Concept map · review</span>
        <div className="spacer" />
        <input className="search" placeholder="Find a concept" value={query} onChange={(e) => setQuery(e.target.value)}
          onKeyDown={(e) => {
            if (e.key !== 'Enter') return;
            const q = query.trim().toLowerCase();
            const hit = concepts.find((c) => c.title.toLowerCase().includes(q) || c.id.includes(q));
            if (hit) select(hit.id);
          }} />
        <div className="stats">
          <span><b>{concepts.length}</b> concepts</span>
          <span><b>{bookConcepts}</b> from the book</span>
          <span><b>{pages.length}</b> pages mapped</span>
          <span><b>{usedLayers.length}</b> layers</span>
        </div>
      </header>
      <div className="body">
        <ConceptMap selected={selected} onSelect={select} />
        <ConceptPanel id={selected} onSelect={select} />
      </div>
      <footer className="legend">
        {usedLayers.map((l) => <span key={l}>{LAYER_TITLES[l]}</span>)}
      </footer>
    </div>
  );
}
