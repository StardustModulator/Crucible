// One prediction: see the setup → move the ? → Check → hints until right (or Show answer).
import { useEffect, useMemo, useRef, useState, useCallback } from 'react';
import { htmlRich, Title } from '../stage/rich.tsx';
import { AttemptRunner, promptOf, startValue, warmupOrder, type Attempt, type El, type Prediction, type Task } from '@crucible/engine';
import { byId as probeById } from '@crucible/probes';
import { Stage } from '../stage/Stage.tsx';
import { DomWidget, isInStage, hasTools } from '../stage/Widgets.tsx';
import { byId, LAYER_TITLES } from '../data.ts';
import { useLearner, getLearner, revealsToday, markSeen } from '../store/learner.ts';
import { COACH, coachKind, toCommit, untouchedNote } from './coach.ts';
import { CursorIcon } from '../stage/Ghost.tsx';

export interface ProbeViewProps {
  task: Task; seed: number;
  onFinish: (a: Attempt) => void;      // correct or revealed: the attempt is complete
  onNext: () => void;
  /** Take a warm-up on `concept`; false when there is none to take (the attempt then stays open here). */
  onDetour?: (concept: string, a: Attempt) => boolean | void;
  /** Left unfinished after wrong tries (the view goes away, or the tab closes): the attempt so far, not solved. */
  onLeave?: (a: Attempt) => void;
  /** Set to a function that hands over the unfinished attempt now (before the session plans past this task). */
  leaveRef?: { current: (() => void) | null };
}

type Phase = 'predict' | 'wrong' | 'correct' | 'revealed';

export function ProbeView({ task, seed, onFinish, onNext, onDetour, onLeave, leaveRef }: ProbeViewProps) {
  const probe = probeById.get(task.probe)!;
  const concept = byId.get(task.concept)!;
  const learner = useLearner();
  // the warm-up (H5) goes to the weakest prerequisite first
  const runner = useMemo(() => new AttemptRunner(probe, seed, warmupOrder(concept.prereqs, getLearner().states)), [probe, seed, concept]);
  const inst = runner.instance;
  // Leaving partway (exit practice, done for today, another page, closing the tab) keeps the wrong tries
  // and hints seen as an unsolved attempt, once: a later quick solve is then not taken for a first-try one.
  const handedOver = useRef(false);                    // the attempt went to the session already (left or detour)
  const leaveCb = useRef(onLeave); leaveCb.current = onLeave;
  useEffect(() => {
    const leave = () => {
      if (handedOver.current || !leaveCb.current) return;
      const a = runner.leave(Date.now(), task.kind === 'review');
      if (a) { handedOver.current = true; leaveCb.current(a); }
    };
    if (leaveRef) leaveRef.current = leave;
    addEventListener('pagehide', leave);
    return () => { removeEventListener('pagehide', leave); if (leaveRef?.current === leave) leaveRef.current = null; leave(); };
  }, [runner]);
  const widget = useMemo(() => probe.widget(inst), [probe, inst]);
  const [value, setValue] = useState<Prediction | null>(null);
  const valueRef = useRef<Prediction | null>(null); // the latest prediction, even before React re-renders
  const [phase, setPhase] = useState<Phase>('predict');
  const [overlays, setOverlays] = useState<El[]>([]);
  const [level, setLevel] = useState(0);
  const [detour, setDetour] = useState<string | null>(null);
  const [flash, setFlash] = useState<string | null>(null);
  const [shake, setShake] = useState(0);
  const [touched, setTouched] = useState(false);       // the learner has changed the widget at least once
  const [drawn3D, setDrawn3D] = useState(false);       // a 3D stage has drawn its first frame
  const finished = phase === 'correct' || phase === 'revealed';
  const kind = coachKind(widget);

  // cause animation: t runs 0 → 1, then the learner predicts
  const [t, setT] = useState(probe.cause ? 0 : 1);
  const replay = useCallback(() => {
    if (!probe.cause) return;
    const start = performance.now(), dur = probe.cause * 1000;
    let raf = 0;
    const step = (now: number) => { const k = Math.min(1, (now - start) / dur); setT(k); if (k < 1) raf = requestAnimationFrame(step); };
    raf = requestAnimationFrame(step);
    return () => cancelAnimationFrame(raf);
  }, [probe]);
  useEffect(() => replay(), [replay]);
  const scene = useMemo(() => probe.scene(inst, t), [probe, inst, t]);
  // live elements follow the learner's answer; before the first touch they follow the widget's start value
  const settled = useMemo(() => probe.scene(inst, 1), [probe, inst]);
  const liveVal = value ?? startValue(widget, settled);
  const liveEls = probe.live && liveVal !== null ? probe.live(inst, liveVal as never) : null;

  const s = learner.settings;
  const budgetLeft = s.dailyRevealBudget === null ? Infinity : Math.max(0, s.dailyRevealBudget - revealsToday(learner));
  const revealBlocked =
    finished ? 'done' :
    s.lockOnReviews && task.kind === 'review' ? 'Locked in reviews' :
    budgetLeft <= 0 ? 'No reveals left today' :
    level < s.revealAfterHints ? `After ${s.revealAfterHints} hint${s.revealAfterHints > 1 ? 's' : ''}` : null;

  const check = () => {
    if (finished) { onNext(); return; }
    if (!canCheck) return;
    const value = toCommit(widget, valueRef.current, settled);
    if (value === null) { setFlash(untouchedNote(widget)); setShake((k) => k + 1); return; }
    if (valueRef.current === null) { valueRef.current = value; setValue(value); } // an untouched order commits the order shown
    const v = runner.commit(value);
    if (v.kind === 'correct') {
      setPhase('correct'); setOverlays(probe.reveal(inst));
      setFlash(runner.tries === 1 && runner.level === 0 ? 'Right — first try' : 'Right');
      onFinish(runner.toAttempt(Date.now(), task.kind === 'review'));
    } else {
      setPhase('wrong'); setOverlays(v.hint); setLevel(v.level); setShake((k) => k + 1);
      setFlash(v.level >= 5 ? 'Try a warm-up first' : 'Not yet — see the hint');
      if (v.detour) setDetour(v.detour);
    }
  };
  const reveal = () => {
    if (revealBlocked) return;
    setOverlays(runner.reveal()); setPhase('revealed'); setFlash('Here is the answer');
    if (widget.k === 'order') { valueRef.current = probe.truth(inst); setValue(valueRef.current); } // tiles slide into the right order
    onFinish(runner.toAttempt(Date.now(), task.kind === 'review'));
  };
  // the session records the attempt when it takes the warm-up; if it cannot, leaving later still records it
  const takeDetour = () => { if (detour && onDetour && onDetour(detour, runner.toAttempt(Date.now(), task.kind === 'review')) !== false) handedOver.current = true; };

  useEffect(() => {
    const key = (e: KeyboardEvent) => {
      if (e.key === 'Enter' && !(e.target instanceof HTMLInputElement && e.target.type !== 'range')) { e.preventDefault(); check(); }
      if (e.key.toLowerCase() === 'r' && probe.cause) replay();
    };
    addEventListener('keydown', key); return () => removeEventListener('keydown', key);
  });

  const onChange = (p: Prediction) => {
    if (finished) return;
    valueRef.current = p; setValue(p); setFlash(null);
    if (!touched) { setTouched(true); void markSeen(kind); }      // the first change retires this kind's coach for good
  };
  const inStage = isInStage(widget);
  const ready = t >= 1;
  const stageReady = scene.dim === 2 || drawn3D;               // Check waits for a 3D canvas to draw
  const canCheck = ready && stageReady;
  // first encounter with this widget kind: a tiny cue + a one-shot ghost hand, gone after the first change
  const coach = canCheck && phase === 'predict' && !touched && learner.ready && !learner.seen.has(kind);
  // Test hook (dev builds only): lets the end-to-end suite read the truth and set a prediction.
  if (import.meta.env.DEV) (window as unknown as { __probe?: unknown }).__probe = { id: probe.id, truth: probe.truth(inst), widget, set: onChange, phase, ready: canCheck };
  // restart the shake without remounting the stage (a remount would rebuild a 3D canvas)
  const stageEl = useRef<HTMLDivElement>(null);
  useEffect(() => {
    const el = stageEl.current; if (!el || !shake) return;
    el.classList.remove('shake'); void el.offsetWidth; el.classList.add('shake');
  }, [shake]);

  return (
    <div className={`probe phase-${phase}`}>
      <header className="probe-head">
        <div className="eyebrow">{task.kind === 'review' ? '↻ Review · ' : task.kind === 'detour' ? '↓ Warm-up · ' : ''}{LAYER_TITLES[concept.layer]} · <Title text={concept.title} /></div>
        <h1 className="prompt">{htmlRich(promptOf(probe, inst))}</h1>
        {finished && concept.gist && <Idea gist={concept.gist} />}
      </header>
      <div className="probe-stage" ref={stageEl}>
        <Stage scene={scene} overlays={liveEls ? [...liveEls, ...overlays] : overlays} widget={ready && inStage ? widget : null} value={value} onChange={onChange} locked={finished}
          coach={coach && inStage} onReady={() => setDrawn3D(true)} />
        {coach && <Coach text={COACH[kind].text} below={COACH[kind].below} />}
        <Legend phase={phase} />
      </div>
      {(!inStage || hasTools(widget)) && ready && <div className="probe-widget"><DomWidget widget={widget} value={value} onChange={onChange} locked={finished} truth={finished ? (probe.truth(inst) as Prediction) : null} coach={coach} /></div>}
      <footer className="probe-bar">
        <div className="bar-left">
          {probe.cause ? <button className="ghost-btn" onClick={replay} title="Replay (R)">⟲ Replay</button> : null}
          <div className="hint-dots" title="Hints shown">{[1, 2, 3, 4].map((k) => <span key={k} className={k <= level ? 'on' : ''} />)}</div>
          {flash && <span className={`flash ${phase}`} role="status">{flash}</span>}
        </div>
        <div className="bar-mid">
          {detour && !finished && onDetour && <button className="detour" onClick={takeDetour}>↓ Warm up: <Title text={byId.get(detour)?.title ?? detour} /></button>}
          <button className="primary" onClick={check} disabled={!canCheck && !finished}>{finished ? 'Next →' : phase === 'wrong' ? 'Check again' : 'Check'}</button>
        </div>
        <div className="bar-right">
          {!finished && <RevealButton blocked={revealBlocked} hold={s.holdToReveal} onReveal={reveal} left={budgetLeft} />}
        </div>
      </footer>
    </div>
  );
}

/** The first-encounter cue: ≤ 3 words with a cursor icon; at the bottom edge (pointing down) when the widget sits below the stage. */
function Coach({ text, below }: { text: string; below: boolean }) {
  return <div className={`coach ${below ? 'below' : ''}`} role="note">
    <CursorIcon />
    <span>{text.split('?').flatMap((part, i) => (i ? [<b key={i}>?</b>, part] : [part]))}</span>
    {below && !text.includes('↓') && <span aria-hidden>↓</span>}
  </div>;
}

/** After the answer: the concept's idea in words, so the picture has a name. Click to expand a long one. */
function Idea({ gist }: { gist: string }) {
  const [open, setOpen] = useState(false);
  return <p className={`idea ${open ? 'open' : ''}`} onClick={() => setOpen(!open)} title={open ? undefined : 'Show all'}><b>Idea</b> {htmlRich(gist)}</p>;
}

function Legend({ phase }: { phase: Phase }) {
  return <div className="legend-chips" aria-hidden>
    <span className="lg given">given</span>
    <span className="lg pred">you</span>
    {phase === 'wrong' && <span className="lg hint">hint</span>}
    {(phase === 'correct' || phase === 'revealed') && <span className="lg truth">answer</span>}
  </div>;
}

/** Show answer: deliberately quiet, counted, optionally press-and-hold. */
function RevealButton({ blocked, hold, onReveal, left }: { blocked: string | null; hold: boolean; onReveal: () => void; left: number }) {
  const [p, setP] = useState(0);
  const timer = useRef<number | null>(null);
  const stop = () => { if (timer.current) cancelAnimationFrame(timer.current); timer.current = null; setP(0); };
  const start = () => {
    if (blocked) return;
    if (!hold) { onReveal(); return; }
    const t0 = performance.now();
    const tick = (now: number) => { const k = Math.min(1, (now - t0) / 900); setP(k); if (k >= 1) { stop(); onReveal(); } else timer.current = requestAnimationFrame(tick); };
    timer.current = requestAnimationFrame(tick);
  };
  useEffect(() => stop, []);
  return <button className="reveal" disabled={!!blocked} onPointerDown={start} onPointerUp={stop} onPointerLeave={stop}
    title={blocked ?? (hold ? 'Hold to show the answer' : 'Show the answer')}>
    <span className="fill" style={{ transform: `scaleX(${p})` }} />
    <span className="txt">{blocked ?? (hold ? 'Hold: show answer' : 'Show answer')}{Number.isFinite(left) && !blocked ? ` · ${left} left` : ''}</span>
  </button>;
}
