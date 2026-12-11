// One chapter as a route: stations from 1 + 1 down to the chapter's own sections. Open a station to
// see its ideas; pick any idea, station or page and start there (what is beneath counts as known).
import { useEffect, useMemo, useState } from 'react';
import { useLearner, startAt, undoJump, setKnown, skipCount, routeScope, probesOf, type LearnerState } from '../store/learner.ts';
import { byId, ancestors, dependents, LAYER_TITLES } from '../data.ts';
import { chapterByKey, chapterLabel, type ChapterKey } from '../chapters.ts';
import { chapterRoute, type Station } from '../book/stations.ts';
import { pageHit } from '../book/page.ts';
import { Bar, tally, STATUS_LABEL } from '../book/ui.tsx';
import { replaceRoute } from '../route.ts';
import { Title } from '../stage/rich.tsx';

type Sel = { kind: 'concept'; id: string } | { kind: 'station'; id: string } | { kind: 'page'; n: number } | null;

export function parseSel(sel: string | null | undefined, closure: ReadonlySet<string>, stationIds: ReadonlySet<string>): Sel {
  if (!sel) return null;
  if (sel.startsWith('st:') && stationIds.has(sel.slice(3))) return { kind: 'station', id: sel.slice(3) };
  const p = /^p(\d+)$/.exec(sel);
  if (p) return { kind: 'page', n: Number(p[1]) };
  return closure.has(sel) ? { kind: 'concept', id: sel } : null;
}

/** Start at `pin` in `chapter`, then learn. */
async function begin(chapter: ChapterKey, pin: readonly string[]) {
  await startAt(chapter, pin);
  location.hash = '#/learn';
}

export function ChapterRoute({ chapter, sel: selArg }: { chapter: ChapterKey; sel: string | null }) {
  const L = useLearner();
  const meta = chapterByKey.get(chapter)!;
  const route = chapterRoute(chapter);
  const stationIds = useMemo(() => new Set(route.stations.map((s) => s.id)), [route]);
  const sel = parseSel(selArg, route.closure, stationIds);
  const select = (x: string | null) => replaceRoute(`#/book/${chapter}${x ? `/${x}` : ''}`);
  const [open, setOpen] = useState<ReadonlySet<string>>(() => new Set());
  const [query, setQuery] = useState('');

  const focusId = sel?.kind === 'concept' ? sel.id : null;
  const chain = useMemo(() => (focusId ? ancestors(focusId) : new Set<string>()), [focusId]);
  const pageSet = useMemo(() => new Set(sel?.kind === 'page' ? pageHit(sel.n)?.concepts ?? [] : []), [sel?.kind === 'page' ? sel.n : -1]);
  // "you are here": the next idea of this chapter, when it is the route being worked through
  const here = L.route?.chapter === chapter ? (routeScope(L) ?? []).find((id) => L.states.get(id)?.status === 'frontier' && probesOf(id).length > 0) ?? null : null;

  // open (and scroll to) the station holding what is selected, or where the learner is
  const target = focusId ?? (sel?.kind === 'station' ? null : here);
  useEffect(() => {
    const st = sel?.kind === 'station' ? sel.id : target ? route.stationOf.get(target) : undefined;
    const pageStations = [...pageSet].map((id) => route.stationOf.get(id)).filter((x): x is string => !!x);
    const add = [st, ...pageStations].filter((x): x is string => !!x);
    if (add.length) setOpen((o) => new Set([...o, ...add]));
    const t = setTimeout(() => {
      const el = (target ? document.getElementById(`c-${target}`) : null) ?? (st ? document.getElementById(`st-${st}`) : null);
      el?.scrollIntoView({ block: 'center', behavior: 'smooth' });
    }, 30);
    return () => clearTimeout(t);
  }, [selArg, L.ready]);

  if (!L.ready) return <div className="center-note eyebrow">Loading…</div>;
  const own = tally(L.states, route.own);
  const active = L.route?.chapter === chapter;
  const toggle = (id: string) => setOpen((o) => { const n = new Set(o); if (n.has(id)) n.delete(id); else n.add(id); return n; });
  const find = () => {
    const q = query.trim().toLowerCase();
    if (!q) return;
    const hit = route.stations.flatMap((s) => s.concepts).find((id) => byId.get(id)!.title.toLowerCase().includes(q));
    if (hit) select(hit);
  };

  return (
    <div className="body route-body">
      <div className="route-main">
        <header className="route-head">
          <div className="eyebrow"><a href="#/">The book</a> · {chapterLabel(chapter)} · pp. {meta.pages[0]}–{meta.pages[1]}</div>
          <h1>{meta.title}</h1>
          <p className="ch-goal">{meta.goal}</p>
          <div className="route-progress"><Bar t={own} /><span className="ch-n">{own.learned} learned · {own.assumed} known · {own.n} ideas</span></div>
          <div className="btn-row">
            {active ? <a className="primary as-link" href="#/learn">Continue →</a>
              : <button className="primary" onClick={() => void begin(chapter, [])}>Start from 1 + 1</button>}
            <input className="search" placeholder="Find an idea in this chapter" value={query} onChange={(e) => setQuery(e.target.value)} onKeyDown={(e) => { if (e.key === 'Enter') find(); }} />
          </div>
        </header>
        <ol className="route">
          <li className="route-end top"><span className="st-dot" /><span className="eyebrow">1 + 1</span></li>
          {route.stations.map((s) => (
            <StationRow key={s.id} s={s} L={L} open={open.has(s.id)} onToggle={() => { toggle(s.id); select(`st:${s.id}`); }}
              selected={sel?.kind === 'station' && sel.id === s.id} focus={focusId} chain={chain} page={pageSet} here={here}
              titleOf={(id) => route.stations.find((x) => x.id === id)?.title ?? id}
              onNeed={(id) => { setOpen((o) => new Set([...o, id])); select(`st:${id}`); }} onSelect={select} />
          ))}
          <li className="route-end"><span className="st-dot" /><span className="eyebrow">{chapterLabel(chapter)} · {meta.title}</span></li>
        </ol>
      </div>
      <aside className="panel route-sheet">
        {sel?.kind === 'concept' ? <ConceptSheet id={sel.id} chapter={chapter} L={L} onSelect={select} closure={route.closure} stationTag={route.stations.find((s) => s.id === route.stationOf.get(sel.id))?.title} />
          : sel?.kind === 'station' ? <StationSheet s={route.stations.find((x) => x.id === sel.id)!} chapter={chapter} L={L} onSelect={select} />
          : sel?.kind === 'page' ? <PageSheet n={sel.n} chapter={chapter} L={L} onSelect={select} />
          : <ChapterSheet chapter={chapter} L={L} active={active} here={here} stations={route.stations.length} closure={route.closure.size} />}
      </aside>
    </div>
  );
}

function StationRow({ s, L, open, onToggle, selected, focus, chain, page, here, titleOf, onNeed, onSelect }: {
  s: Station; L: LearnerState; open: boolean; onToggle: () => void; selected: boolean; focus: string | null; chain: ReadonlySet<string>;
  page: ReadonlySet<string>; here: string | null; titleOf: (id: string) => string; onNeed: (id: string) => void; onSelect: (x: string) => void;
}) {
  const t = tally(L.states, s.concepts);
  const onChain = s.concepts.some((id) => chain.has(id) || id === focus);
  const hasHere = !!here && s.concepts.includes(here);
  const onPage = s.concepts.some((id) => page.has(id));
  return (
    <li id={`st-${s.id}`} className={`station k-${s.kind}${open ? ' open' : ''}${selected ? ' sel' : ''}${onChain ? ' trail' : ''}${hasHere ? ' here' : ''}${onPage ? ' on-page' : ''}`}>
      <button className="st-head" onClick={onToggle} aria-expanded={open}>
        <span className="st-dot" />
        <span className="st-text"><span className="eyebrow">{s.tag}{hasHere ? ' · you are here' : ''}</span><b>{s.title}</b></span>
        <span className="st-n">{t.learned + t.assumed}/{t.n}</span>
        <Bar t={t} />
        <span className="st-chev" aria-hidden>{open ? '–' : '+'}</span>
      </button>
      {s.needs.length > 0 && <div className="st-needs"><span className="eyebrow">also needs</span>{s.needs.map((n) => <button key={n} className="chip" onClick={() => onNeed(n)}>{titleOf(n)}</button>)}</div>}
      {open && (
        <div className="st-concepts">
          {s.concepts.map((id) => {
            const st = L.states.get(id);
            return (
              <button key={id} id={`c-${id}`} onClick={() => onSelect(id)}
                className={`cpill st-${st?.status ?? 'locked'}${focus === id ? ' sel' : ''}${chain.has(id) ? ' trail' : ''}${here === id ? ' here' : ''}${page.has(id) ? ' on-page' : ''}`}>
                <Title text={byId.get(id)?.title} />
              </button>
            );
          })}
        </div>
      )}
    </li>
  );
}

function StartButton({ chapter, pin, L, label = 'Start here →' }: { chapter: ChapterKey; pin: readonly string[]; L: LearnerState; label?: string }) {
  const n = skipCount(L, pin);
  return (
    <div className="start-here">
      <button className="primary" onClick={() => void begin(chapter, pin)}>{label}</button>
      <span className="muted small">{n ? `${n} idea${n > 1 ? 's' : ''} beneath count as known` : 'Nothing skipped'}</span>
    </div>
  );
}

function ConceptSheet({ id, chapter, L, onSelect, closure, stationTag }: { id: string; chapter: ChapterKey; L: LearnerState; onSelect: (x: string) => void; closure: ReadonlySet<string>; stationTag: string | undefined }) {
  const c = byId.get(id)!, st = L.states.get(id), status = st?.status ?? 'locked';
  const done = status === 'learned' || status === 'mastered';
  const unlocks = (dependents.get(id) ?? []).filter((d) => closure.has(d));
  const chip = (x: string) => <button key={x} className={`chip cpill st-${L.states.get(x)?.status ?? 'locked'}`} onClick={() => onSelect(x)}><Title text={byId.get(x)?.title} /></button>;
  return (<>
    <div className={`status-row st-${status}${st?.slipping ? ' slipping' : ''}`}>
      <span className="status-pill">{st?.slipping ? 'Slipping' : STATUS_LABEL[status]}</span>
      {st && st.probesNeeded > 0 && (done || status === 'frontier') && <span className="eyebrow">{st.probesSolved}/{st.probesNeeded} solved</span>}
    </div>
    <div className="eyebrow">{stationTag ?? LAYER_TITLES[c.layer]} · {ancestors(id).size} ideas beneath</div>
    <h2><Title text={c.title} /></h2>
    <p className="gist">{c.gist}</p>
    {!done && <StartButton chapter={chapter} pin={[id]} L={L} />}
    <div className="btn-row">
      {status !== 'locked' && probesOf(id).length > 0 && <a className="secondary as-link" href={`#/practice/${id}`}>{done ? 'Practise' : 'Try one'}</a>}
      {status === 'assumed' ? <button className="link-btn" onClick={() => void setKnown(id, false)}>Not yet: learn it</button>
        : !done && <button className="link-btn" onClick={() => void setKnown(id, true)}>I know this</button>}
    </div>
    {c.book.length > 0 && <section>
      <div className="eyebrow">In the book</div>
      <ul className="refs">{c.book.map((r, i) => <li key={i}><b>§{r.sec}</b> <span>p. {r.pages.join(', ')}</span></li>)}</ul>
    </section>}
    <section>
      <div className="eyebrow">Needs ({c.prereqs.length})</div>
      <div className="chips">{c.prereqs.length ? c.prereqs.map(chip) : <span className="root">Nothing: this is where counting starts.</span>}</div>
    </section>
    {unlocks.length > 0 && <section>
      <div className="eyebrow">Leads to, in this chapter ({unlocks.length})</div>
      <div className="chips">{unlocks.map(chip)}</div>
    </section>}
  </>);
}

function StationSheet({ s, chapter, L, onSelect }: { s: Station; chapter: ChapterKey; L: LearnerState; onSelect: (x: string) => void }) {
  const t = tally(L.states, s.concepts);
  const todo = s.concepts.filter((id) => { const st = L.states.get(id)?.status; return st !== 'learned' && st !== 'mastered'; });
  return (<>
    <div className="eyebrow">{s.tag} · {s.concepts.length} ideas</div>
    <h2>{s.title}</h2>
    <div className="route-progress"><Bar t={t} /><span className="ch-n">{t.learned} learned · {t.assumed} known</span></div>
    {todo.length > 0 ? <StartButton chapter={chapter} pin={todo} L={L} label="Start at this station →" /> : <p className="muted">All learned.</p>}
    <section>
      <div className="eyebrow">Ideas here</div>
      <div className="chips">{s.concepts.map((id) => <button key={id} className={`chip cpill st-${L.states.get(id)?.status ?? 'locked'}`} onClick={() => onSelect(id)}><Title text={byId.get(id)?.title} /></button>)}</div>
    </section>
  </>);
}

function PageSheet({ n, chapter, L, onSelect }: { n: number; chapter: ChapterKey; L: LearnerState; onSelect: (x: string) => void }) {
  const hit = pageHit(n);
  if (!hit || !hit.concepts.length) return <><h2>Page {n}</h2><p className="muted">No ideas mapped on this page.</p></>;
  const pin = (hit.cites.length ? hit.cites : hit.concepts).filter((id) => { const st = L.states.get(id)?.status; return st !== 'learned' && st !== 'mastered'; });
  return (<>
    <div className="eyebrow">Page {n} · §{hit.page.sec}{hit.chapter && hit.chapter !== chapter ? ` · ${chapterLabel(hit.chapter)}` : ''}</div>
    <h2>What page {n} uses</h2>
    {pin.length > 0 ? <StartButton chapter={chapter} pin={pin} L={L} label={`Start at page ${n} →`} /> : <p className="muted">You have learned everything on this page.</p>}
    <section>
      <div className="eyebrow">{hit.cites.length ? 'Introduced here' : 'Ideas on this page'}</div>
      <div className="chips">{(hit.cites.length ? hit.cites : hit.concepts).map((id) => <button key={id} className={`chip cpill st-${L.states.get(id)?.status ?? 'locked'}`} onClick={() => onSelect(id)}><Title text={byId.get(id)?.title} /></button>)}</div>
    </section>
    {hit.cites.length > 0 && hit.concepts.length > hit.cites.length && <section>
      <div className="eyebrow">Also relied on</div>
      <div className="chips">{hit.concepts.filter((id) => !hit.cites.includes(id)).map((id) => <button key={id} className={`chip cpill st-${L.states.get(id)?.status ?? 'locked'}`} onClick={() => onSelect(id)}><Title text={byId.get(id)?.title} /></button>)}</div>
    </section>}
  </>);
}

function ChapterSheet({ chapter, L, active, here, stations, closure }: { chapter: ChapterKey; L: LearnerState; active: boolean; here: string | null; stations: number; closure: number }) {
  const last = L.jumps.at(-1);
  return (<>
    <div className="eyebrow">How this works</div>
    <ol className="how small">
      <li><span className="n">1</span><span>{stations} stations from 1 + 1 down to this chapter: {closure} ideas.</span></li>
      <li><span className="n">2</span><span>Open a station, pick an idea, press <b>Start here</b>.</span></li>
      <li><span className="n">3</span><span>Everything beneath it counts as known. Change your mind any time.</span></li>
    </ol>
    {active && here && <p className="eyebrow">Next up: <a href={`#/book/${chapter}/${here}`}><Title text={byId.get(here)?.title} /></a></p>}
    {last && last.added.length > 0 && <div className="undo">
      <span className="muted small">Last jump: {last.added.length} ideas taken as known{last.pin[0] ? <> at <Title text={byId.get(last.pin[0])?.title} /></> : null}.</span>
      <button className="link-btn" onClick={() => void undoJump()}>Undo</button>
    </div>}
  </>);
}
