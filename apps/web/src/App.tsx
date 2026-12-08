import { useEffect, useState, useSyncExternalStore } from 'react';
import { solvedProbes, type Task } from '@crucible/engine';
import { byId as probeById, ALL as ALL_PROBES } from '@crucible/probes';
import { ConceptMap } from './ConceptMap.tsx';
import { ConceptPanel } from './ConceptPanel.tsx';
import { concepts, byId } from './data.ts';
import { Session } from './learn/Session.tsx';
import { ProbeView } from './learn/ProbeView.tsx';
import { Home } from './pages/Home.tsx';
import { Progress } from './pages/Progress.tsx';
import { Settings } from './pages/Settings.tsx';
import { Shelf } from './pages/Shelf.tsx';
import { useLearner, loadLearner, probesOf, getLearner, streak } from './store/learner.ts';

// Dev-only: the list of probe ids, for the browser play-through (scripts/playthrough.mjs).
if (import.meta.env.DEV) (window as unknown as { __probeIds?: string[] }).__probeIds = ALL_PROBES.map((p) => p.id);

const MIN_WIDTH = 1100;

/** Crucible is desktop-only: narrow or touch-only screens get one clear message. */
function useIsDesktop() {
  return useSyncExternalStore(
    (cb) => { addEventListener('resize', cb); return () => removeEventListener('resize', cb); },
    () => innerWidth >= MIN_WIDTH && matchMedia('(any-pointer: fine)').matches,
  );
}

function useRoute(): string[] {
  const read = () => location.hash.replace(/^#\/?/, '').split('/').filter(Boolean).map(decodeURIComponent);
  const [r, setR] = useState(read);
  useEffect(() => { const f = () => setR(read()); addEventListener('hashchange', f); return () => removeEventListener('hashchange', f); }, []);
  return r;
}

/** A practice task for one concept: an unsolved probe first. */
function practiceTask(concept: string): Task | null {
  const ids = probesOf(concept); if (!ids.length) return null;
  const solved = solvedProbes(getLearner().attempts);   // the same count as the panel's checkmarks
  return { probe: ids.find((p) => !solved.has(p)) ?? ids[Math.floor(Math.random() * ids.length)]!, concept, kind: 'new' };
}

export function App() {
  const desktop = useIsDesktop();
  const route = useRoute();
  const L = useLearner();
  const [query, setQuery] = useState('');
  useEffect(() => { void loadLearner(); }, []);

  if (!desktop) return (
    <main className="gate">
      <div className="mark" aria-hidden />
      <h1>This won't open here.</h1>
      <p>Crucible needs a desktop or laptop: a screen at least {MIN_WIDTH} px wide and a mouse or trackpad.</p>
    </main>
  );

  const [page = '', arg] = route;
  const learned = [...L.states.values()].filter((s) => s.status === 'learned' || s.status === 'mastered').length;
  let body: React.ReactNode;
  switch (page) {
    case 'learn': body = <Session key="learn" />; break;
    case 'practice': { // #/practice/<concept>[/<probe-name>]
      const one = arg && route[2] ? `${arg}/${route[2]}` : null;
      const t = arg && byId.has(arg) ? (one && probeById.has(one) ? { probe: one, concept: arg, kind: 'new' as const } : practiceTask(arg)) : null;
      body = t ? <Session key={`p-${arg}-${route[2] ?? ''}`} start={t} /> : <Missing />; break;
    }
    case 'probe': { // preview one probe with a fixed seed (no progress is saved)
      const pid = `${arg}/${route[2] ?? ''}`, p = probeById.get(pid), seed = Number(route[3] ?? 1);
      body = p ? <div className="session solo"><ProbeView key={`${pid}:${seed}`} task={{ probe: p.id, concept: p.concept, kind: 'new' }} seed={seed} onFinish={() => {}} onNext={() => { location.hash = `#/probe/${p.id}/${seed + 1}`; }} /></div> : <Missing />;
      break;
    }
    case 'map': case 'c': {
      const sel = arg && byId.has(arg) ? arg : null;
      body = <div className="body"><ConceptMap selected={sel} states={L.states} onSelect={(id) => { location.hash = id ? `#/map/${id}` : '#/map'; }} /><ConceptPanel id={sel} onSelect={(id) => { location.hash = `#/map/${id}`; }} /></div>;
      break;
    }
    case 'progress': body = <Progress />; break;
    case 'shelf': body = <Shelf />; break;
    case 'settings': body = <Settings />; break;
    default: body = <Home />;
  }
  const nav = (href: string, label: string, on: boolean) => <a href={href} className={`nav ${on ? 'on' : ''}`}>{label}</a>;
  return (
    <div className="shell">
      <header className="topbar">
        <a className="brand" href="#/"><span className="mark" aria-hidden /><b>Crucible</b></a>
        <nav>
          {nav('#/learn', 'Learn', page === 'learn' || page === 'practice')}
          {nav('#/map', 'Map', page === 'map' || page === 'c')}
          {nav('#/shelf', 'Shelf', page === 'shelf')}
          {nav('#/progress', 'Progress', page === 'progress')}
          {nav('#/settings', 'Settings', page === 'settings')}
        </nav>
        <div className="spacer" />
        {(page === 'map' || page === 'c') && <input className="search" placeholder="Find a concept" value={query} onChange={(e) => setQuery(e.target.value)}
          onKeyDown={(e) => {
            if (e.key !== 'Enter') return;
            const q = query.trim().toLowerCase();
            const hit = concepts.find((c) => c.title.toLowerCase().includes(q) || c.id.includes(q));
            if (hit) location.hash = `#/map/${hit.id}`;
          }} />}
        <div className="stats">
          <span title="Days in a row"><b>{streak(L.attempts)}</b>day streak</span>
          <span><b>{learned}</b>/ {concepts.length} learned</span>
        </div>
      </header>
      <main className={`main page-${page || 'home'}`}>{body}</main>
    </div>
  );
}

function Missing() {
  return <div className="caught-up"><h1>Not found.</h1><a className="primary as-link" href="#/">Home</a></div>;
}
