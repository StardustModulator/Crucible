// A learning session: the planner picks the next task (new learning in book order,
// spaced reviews interleaved); a stuck learner can detour to a prerequisite and come back.
// Practice on one concept opens with a short focused run on its probes, then the planner takes over.
// At a soft goal (and on "End session") a recap shows what the session did.
import { useEffect, useRef, useState } from 'react';
import type { Attempt, ConceptState, Task } from '@crucible/engine';
import { solvedProbes, warmupOrder } from '@crucible/engine';
import { ProbeView } from './ProbeView.tsx';
import { focusLength, focusTask } from './practice.ts';
import { SESSION_GOAL, sessionRecap, sessionScreen, waitNote } from './recap.ts';
import { useLearner, getLearner, record, recordLeaving, plan, probesOf, orderOf, dueNow, nextAt, routeLeft, type LearnerState } from '../store/learner.ts';
import { byId } from '../data.ts';
import { CHAPTERS, chapterByKey, chapterLabel } from '../chapters.ts';
import { htmlRich, Title } from '../stage/rich.tsx';
import { preload3D } from '../stage/Stage.tsx';
import { replaceRoute } from '../route.ts';

const newSeed = () => Math.floor(Math.random() * 2 ** 31);

/** The nearest concept at or below `id` that has probes (a detour target), going down through the weakest prerequisites first. */
function detourTarget(id: string, seen = new Set<string>()): string | null {
  if (seen.has(id)) return null; seen.add(id);
  if (probesOf(id).length) return id;
  for (const p of warmupOrder(byId.get(id)?.prereqs ?? [], getLearner().states)) { const t = detourTarget(p, seen); if (t) return t; }
  return null;
}

/** A practice run on one concept: `n` tasks, the probes served so far in order. */
interface Focus { concept: string; n: number; served: string[] }

export function Session({ focus: practise }: { focus?: { concept: string; probe?: string } }) {
  const learner = useLearner();
  const [stack, setStack] = useState<Task[]>([]);
  const [cur, setCur] = useState<{ task: Task; seed: number; finished?: boolean } | null>(null);
  const [recentNew, setRecentNew] = useState(0);
  const [sessionNew, setSessionNew] = useState(0);   // while 0, the session is still opening with due reviews
  const [done, setDone] = useState(0);
  const [empty, setEmpty] = useState(false);
  const [focus, setFocus] = useState<Focus | null>(null);
  const [goal, setGoal] = useState(SESSION_GOAL);
  const [recap, setRecap] = useState(false);
  const started = useRef<{ states: ReadonlyMap<string, ConceptState>; n: number } | null>(null);
  const leave = useRef<(() => void) | null>(null);   // hands over the open task's wrong tries if it is left unfinished

  const advance = (rn = recentNew) => {
    const t = plan(getLearner(), rn, sessionNew);
    if (!t) { setCur(null); setEmpty(true); return; }
    setCur({ task: t, seed: newSeed() });
  };
  const focusNext = (f: Focus) => focusTask(f.concept, probesOf(f.concept), solvedProbes(getLearner().attempts), f.served);
  const serveFocus = (f: Focus, task: Task) => { setFocus({ ...f, served: [...f.served, task.probe] }); setCur({ task, seed: newSeed() }); };
  /** Practice is over (done or left): the planner takes over, and a reload no longer restarts it. */
  const leaveFocus = () => { setFocus(null); if (location.hash.startsWith('#/practice')) replaceRoute('#/learn'); };

  useEffect(() => {
    if (!learner.ready || cur || empty) return;
    started.current = { states: learner.states, n: learner.attempts.length };
    if (practise) {
      const probes = probesOf(practise.concept);
      const f: Focus = { concept: practise.concept, n: focusLength(probes.length), served: [] };
      const t = practise.probe && probes.includes(practise.probe) ? { probe: practise.probe, concept: practise.concept, kind: 'new' as const } : focusNext(f);
      if (t) { serveFocus(f, t); return; }
    }
    advance();
  }, [learner.ready]);
  // fetch the 3D stage (three.js) while the first tasks run, so a 3D probe never opens on an empty box
  useEffect(() => { const id = setTimeout(() => preload3D().catch(() => {}), 1500); return () => clearTimeout(id); }, []);

  const onFinish = (a: Attempt) => {
    void record(a);
    setCur((c) => (c ? { ...c, finished: true } : c));
    setDone((d) => d + 1);
    setRecentNew((r) => (a.review ? 0 : r + 1));
    if (!a.review) setSessionNew((n) => n + 1);
  };
  /** On to the next task. `pastGoal`: the recap was just seen, so the goal does not stop this step. */
  const proceed = (pastGoal = false) => {
    const parent = stack[stack.length - 1];
    if (parent) { setStack(stack.slice(0, -1)); setCur({ task: parent, seed: newSeed() }); return; }
    if (focus) {
      const t = focus.served.length < focus.n ? focusNext(focus) : null;
      if (t) { serveFocus(focus, t); return; }
      leaveFocus();
    }
    if (!pastGoal && done >= goal) { setRecap(true); return; }   // the soft goal: a recap first, then the planner on "Keep going"
    advance();
  };
  const onNext = () => proceed();
  /** A warm-up on (or below) `concept`; false when nothing beneath it has probes (the task stays open). */
  const onDetour = (concept: string, a: Attempt): boolean => {
    const target = detourTarget(concept);
    if (!target || !cur) return false;
    void record(a);
    const solved = solvedProbes(getLearner().attempts);
    const probes = probesOf(target);
    const probe = probes.find((p) => !solved.has(p)) ?? probes[Math.floor(Math.random() * probes.length)]!;
    setStack([...stack, cur.task]);
    setCur({ task: { probe, concept: target, kind: 'detour' }, seed: newSeed() });
    return true;
  };
  const exitFocus = () => { leave.current?.(); leaveFocus(); setStack([]); advance(); };   // the task left partway is on record before the planner picks
  const endSession = () => { if (done === 0) location.hash = '#/'; else setRecap(true); };
  /** Nothing was left to serve: look again (a review has rested, a card came due). */
  const resume = () => { setEmpty(false); advance(); };
  const keepGoing = () => {
    setRecap(false);
    setGoal(done + SESSION_GOAL);
    if (empty) { resume(); return; }
    if (!cur || cur.finished) proceed(true);     // the task on screen is done: on to the next one
  };
  // While nothing can be served, say honestly when the next review comes (and offer it once it has)
  const [now, setNow] = useState(() => Date.now());
  useEffect(() => {
    if (!empty) return;
    setNow(Date.now());
    const id = setInterval(() => setNow(Date.now()), 20_000);
    return () => clearInterval(id);
  }, [empty]);

  const screen = sessionScreen(recap, empty, !!cur, done);
  const showRecap = screen === 'recap' || screen === 'recap-over-task';
  // The recap covers the open task without unmounting it (an unfinished task keeps its tries and hints
  // for "Keep going"), so its keys (Enter = Check / Next, R = replay) must not reach it meanwhile.
  useEffect(() => {
    if (!showRecap) return;
    const block = (e: KeyboardEvent) => e.stopPropagation();
    addEventListener('keydown', block, true);
    return () => removeEventListener('keydown', block, true);
  }, [showRecap]);

  if (!learner.ready) return <div className="center-note eyebrow">Loading…</div>;
  // nothing to serve: the reviews Home counts as due are resting after a try, or none is due yet
  const wait = empty ? waitNote(dueNow(learner).length, nextAt(learner, now), now) : null;   // one clock for both
  const recapCard = showRecap && <RecapCard
    recap={sessionRecap(started.current?.states ?? new Map(), started.current?.n ?? learner.attempts.length, learner, Date.now(), orderOf)}
    caughtUp={screen === 'recap'} wait={wait} onKeep={keepGoing} />;
  if (screen === 'recap') return recapCard;
  const left = learner.route ? routeLeft(learner).length : null;
  if ((screen === 'caught-up' || !cur) && learner.route && left === 0) return <ChapterDone L={learner} wait={wait} onResume={resume} />;
  if (screen === 'caught-up' || !cur) return (
    <div className="caught-up">
      <div className="big-check">✓</div>
      <h1>{wait?.title ?? 'All caught up.'}</h1>
      <p className="eyebrow">{wait?.note ?? 'Nothing new is unlocked and no reviews are due. Come back later.'}</p>
      {wait?.ready ? <button className="primary" onClick={resume}>Continue →</button> : <a className="primary as-link" href="#/">Home</a>}
    </div>
  );
  const focusTitle = focus ? byId.get(focus.concept)?.title : undefined;
  return (<>
    {recapCard}
    <div className="session" style={showRecap ? { display: 'none' } : undefined}>
      <div className="session-meta eyebrow">
        <span className="goal" title="Session goal"><span className="goal-bar"><i style={{ width: `${Math.min(100, (100 * done) / goal)}%` }} /></span>{done} / {goal}</span>
        {focus && stack.length === 0 && <span className="focus-tag">Practising: <Title text={focusTitle} /> · {focus.served.length}/{focus.n}</span>}
        {focus && <button className="link-btn" onClick={exitFocus}>Exit practice</button>}
        {!focus && stack.length === 0 && <RouteTag L={learner} concept={cur.task.concept} left={left} />}
        {stack.length > 0 && <span className="detour-tag">↓ warm-up · returns to <Title text={byId.get(stack[stack.length - 1]!.concept)?.title} /></span>}
        <button className="end link-btn" onClick={endSession}>End session</button>
      </div>
      <ProbeView key={`${cur.task.probe}:${cur.seed}`} task={cur.task} seed={cur.seed} onFinish={onFinish} onNext={onNext} onDetour={onDetour}
        onLeave={(a) => void recordLeaving(a)} leaveRef={leave} />
    </div>
  </>);
}

/** What this session did: new ideas (with their gists), reviews, answers shown, tomorrow's reviews. */
function RecapCard({ recap: r, caughtUp, wait, onKeep }: { recap: ReturnType<typeof sessionRecap>; caughtUp: boolean; wait: ReturnType<typeof waitNote> | null; onKeep: () => void }) {
  const more = !caughtUp || !!wait?.ready;   // caught up: Keep going comes back once a review has rested
  return (
    <div className="recap">
      <div className="recap-head">
        <div className="eyebrow">{!caughtUp ? 'Session recap' : wait?.short ?? 'All caught up'}</div>
        <h1>{r.learned.length ? `${r.learned.length} new idea${r.learned.length > 1 ? 's' : ''}.` : 'Good work.'}</h1>
      </div>
      <div className="today-stats recap-stats">
        <div><b>{r.tasks}</b><span>tasks</span></div>
        <div><b>{r.reviews}</b><span>reviews</span></div>
        <div className={r.shown ? 'warn' : ''}><b>{r.shown}</b><span>answers shown</span></div>
        <div><b>{r.dueTomorrow}</b><span>due tomorrow</span></div>
      </div>
      <div className="btn-row">
        {more && <button className="primary" onClick={onKeep}>Keep going</button>}
        <a className={`${more ? 'secondary' : 'primary'} as-link`} href="#/">Done for today</a>
      </div>
      {r.learned.length > 0 && (
        <div className="recap-ideas">
          {r.learned.map((id) => {
            const c = byId.get(id);
            return c && <article key={id} className="idea-card"><h3>{htmlRich(c.title)}</h3><p>{htmlRich(c.gist)}</p></article>;
          })}
        </div>
      )}
    </div>
  );
}

/** Where this task sits: the chapter being worked through, how much is left, a way back to its route. */
function RouteTag({ L, concept, left }: { L: LearnerState; concept: string; left: number | null }) {
  const ch = L.route && chapterByKey.get(L.route.chapter);
  const prereqs = (byId.get(concept)?.prereqs ?? []).filter((p) => probesOf(p).length > 0);
  return (<>
    {ch ? <a className="route-tag" href={`#/book/${ch.key}/${concept}`} title="See it on the chapter route">{chapterLabel(ch.key)} · {ch.title}{left !== null ? ` · ${left} left` : ''}</a>
      : <a className="route-tag" href="#/" title="Pick a chapter">Whole book · from 1 + 1</a>}
    {prereqs.length > 0 && <details className="step-back">
      <summary className="link-btn">Step back</summary>
      <div className="step-menu">
        <span className="eyebrow">Practise what this needs</span>
        {prereqs.map((p) => <a key={p} className="chip" href={`#/practice/${p}`}><Title text={byId.get(p)?.title} /></a>)}
      </div>
    </details>}
  </>);
}

/** The chapter's route has nothing left to learn: say so, and point at the next chapter. */
function ChapterDone({ L, wait, onResume }: { L: LearnerState; wait: ReturnType<typeof waitNote> | null; onResume: () => void }) {
  const k = L.route!.chapter, i = CHAPTERS.findIndex((c) => c.key === k), next = CHAPTERS[i + 1];
  return (
    <div className="caught-up">
      <div className="big-check">✓</div>
      <div className="eyebrow">{chapterLabel(k)} · {chapterByKey.get(k)?.title}</div>
      <h1>Chapter done.</h1>
      <p className="eyebrow">{wait?.ready ? 'Reviews are waiting.' : wait?.note ?? 'Every idea of this chapter is learned or known.'}</p>
      <div className="btn-row">
        {wait?.ready && <button className="primary" onClick={onResume}>Reviews →</button>}
        {next && <a className={`${wait?.ready ? 'secondary' : 'primary'} as-link`} href={`#/book/${next.key}`}>{chapterLabel(next.key)} · {next.title} →</a>}
        <a className="secondary as-link" href={`#/book/${k}`}>The route</a>
      </div>
    </div>
  );
}
