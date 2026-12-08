// A learning session: the planner picks the next task (new learning in book order,
// spaced reviews interleaved); a stuck learner can detour to a prerequisite and come back.
import { useEffect, useState } from 'react';
import type { Attempt, Task } from '@crucible/engine';
import { solvedProbes, warmupOrder } from '@crucible/engine';
import { ProbeView } from './ProbeView.tsx';
import { useLearner, getLearner, record, plan, probesOf } from '../store/learner.ts';
import { byId } from '../data.ts';

const newSeed = () => Math.floor(Math.random() * 2 ** 31);

/** The nearest concept at or below `id` that has probes (a detour target), going down through the weakest prerequisites first. */
function detourTarget(id: string, seen = new Set<string>()): string | null {
  if (seen.has(id)) return null; seen.add(id);
  if (probesOf(id).length) return id;
  for (const p of warmupOrder(byId.get(id)?.prereqs ?? [], getLearner().states)) { const t = detourTarget(p, seen); if (t) return t; }
  return null;
}

export function Session({ start }: { start?: Task | null }) {
  const learner = useLearner();
  const [stack, setStack] = useState<Task[]>([]);
  const [cur, setCur] = useState<{ task: Task; seed: number } | null>(null);
  const [recentNew, setRecentNew] = useState(0);
  const [sessionNew, setSessionNew] = useState(0);   // while 0, the session is still opening with due reviews
  const [done, setDone] = useState(0);
  const [empty, setEmpty] = useState(false);
  const coach = learner.attempts.length === 0;

  const advance = (rn = recentNew) => {
    const t = plan(getLearner(), rn, sessionNew);
    if (!t) { setCur(null); setEmpty(true); return; }
    setCur({ task: t, seed: newSeed() });
  };
  useEffect(() => { if (learner.ready && !cur && !empty) start ? setCur({ task: start, seed: newSeed() }) : advance(); }, [learner.ready]);

  const onFinish = (a: Attempt) => {
    void record(a);
    setDone((d) => d + 1);
    setRecentNew((r) => (a.review ? 0 : r + 1));
    if (!a.review) setSessionNew((n) => n + 1);
  };
  const onNext = () => {
    const parent = stack[stack.length - 1];
    if (parent) { setStack(stack.slice(0, -1)); setCur({ task: parent, seed: newSeed() }); return; }
    advance();
  };
  const onDetour = (concept: string, a: Attempt) => {
    const target = detourTarget(concept);
    if (!target || !cur) return;
    void record(a);
    const solved = solvedProbes(getLearner().attempts);
    const probes = probesOf(target);
    const probe = probes.find((p) => !solved.has(p)) ?? probes[Math.floor(Math.random() * probes.length)]!;
    setStack([...stack, cur.task]);
    setCur({ task: { probe, concept: target, kind: 'detour' }, seed: newSeed() });
  };

  if (!learner.ready) return <div className="center-note eyebrow">Loading…</div>;
  if (empty || !cur) return (
    <div className="caught-up">
      <div className="big-check">✓</div>
      <h1>All caught up.</h1>
      <p className="eyebrow">Nothing new is unlocked and no reviews are due. Come back later.</p>
      <a className="primary as-link" href="#/">Home</a>
    </div>
  );
  return (
    <div className="session">
      <div className="session-meta eyebrow">
        <span>{done} done this session</span>
        {stack.length > 0 && <span className="detour-tag">↓ warm-up · returns to {byId.get(stack[stack.length - 1]!.concept)?.title}</span>}
        <a href="#/" className="end">End session</a>
      </div>
      <ProbeView key={`${cur.task.probe}:${cur.seed}`} task={cur.task} seed={cur.seed} onFinish={onFinish} onNext={onNext} onDetour={onDetour} coach={coach} />
    </div>
  );
}
