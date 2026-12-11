import { useEffect, useState, useSyncExternalStore } from 'react';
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
import { ChapterRoute } from './pages/ChapterRoute.tsx';
import { You } from './pages/You.tsx';
import { isChapterKey } from './chapters.ts';
import { Locked } from './learn/Locked.tsx';
import { homeConcept } from './mapView.ts';
import { parseRoute, ROUTE_REPLACED } from './route.ts';
import { useLearner, loadLearner, probesOf, streak, orderOf } from './store/learner.ts';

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

/**
 * The route, and a count of real navigations. A URL rewritten in place (`replaceRoute`) updates the
 * route but not the count, so a session keyed by the count stays mounted: a practice run that hands
 * over to the planner becomes #/learn without restarting, and the nav then reads Learn like the URL.
 */
function useRoute(): { route: string[]; visit: number } {
  const read = () => parseRoute(location.hash);
  const [r, setR] = useState(() => ({ route: read(), visit: 0 }));
  useEffect(() => {
    const go = () => setR((x) => ({ route: read(), visit: x.visit + 1 }));
    const replaced = () => setR((x) => ({ route: read(), visit: x.visit }));
    addEventListener('hashchange', go); addEventListener(ROUTE_REPLACED, replaced);
    return () => { removeEventListener('hashchange', go); removeEventListener(ROUTE_REPLACED, replaced); };
  }, []);
  return r;
}

export function App() {
  const desktop = useIsDesktop();
  const { route, visit } = useRoute();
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
    // one key per visit: a new visit starts a new session, a URL rewritten in place keeps the one on show
    case 'learn': body = <Session key={`s${visit}`} />; break;
    case 'practice': { // #/practice/<concept>[/<probe-name>]: a short run on that concept, then the planner
      const c = arg && byId.has(arg) && probesOf(arg).length ? arg : null;
      const one = c && route[2] && probeById.has(`${c}/${route[2]}`) ? `${c}/${route[2]}` : undefined;
      body = !c ? <Missing />
        : !L.ready ? <div className="center-note eyebrow">Loading…</div>
        : L.states.get(c)?.status === 'locked' ? <Locked id={c} />   // prerequisites first: never practised by URL
        : <Session key={`s${visit}`} focus={{ concept: c, probe: one }} />;
      break;
    }
    case 'probe': { // preview one probe with a fixed seed (no progress is saved)
      const pid = `${arg}/${route[2] ?? ''}`, p = probeById.get(pid), seed = Number(route[3] ?? 1);
      body = p ? <div className="session solo"><ProbeView key={`${pid}:${seed}`} task={{ probe: p.id, concept: p.concept, kind: 'new' }} seed={seed} onFinish={() => {}} onNext={() => { location.hash = `#/probe/${p.id}/${seed + 1}`; }} /></div> : <Missing />;
      break;
    }
    case 'map': case 'c': {
      const sel = arg && byId.has(arg) ? arg : null;
      body = <div className="body"><ConceptMap selected={sel} states={L.states} home={L.ready ? homeConcept(L.states, L.attempts, orderOf, (id) => probesOf(id).length > 0) : undefined} onSelect={(id) => { location.hash = id ? `#/map/${id}` : '#/map'; }} /><ConceptPanel id={sel} onSelect={(id) => { location.hash = `#/map/${id}`; }} /></div>;
      break;
    }
    case 'book': // #/book/<chapter>[/<concept> | st:<station> | p<page>]: a chapter as a route
      body = isChapterKey(arg) ? <ChapterRoute chapter={arg} sel={route[2] ?? null} /> : <Home />;
      break;
    case 'you': body = <You />; break;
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
          {nav('#/', 'Book', page === '' || page === 'book')}
          {nav('#/learn', 'Learn', page === 'learn' || page === 'practice')}
          {nav('#/you', 'You', ['you', 'shelf', 'progress', 'settings', 'map', 'c'].includes(page))}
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
          <span title="Days in a row"><b>{L.ready ? streak(L.attempts) : '—'}</b>day streak</span>
          <span><b>{L.ready ? learned : '—'}</b>/ {concepts.length} learned</span>
        </div>
      </header>
      <main className={`main page-${page === 'book' && !isChapterKey(arg) ? 'home' : page || 'home'}`}>{body}</main>
    </div>
  );
}

function Missing() {
  return <div className="caught-up"><h1>Not found.</h1><a className="primary as-link" href="#/">Home</a></div>;
}
