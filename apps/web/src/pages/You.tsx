// You: what you have learned, how it is going, your limits, and the whole map of the book.
import { useLearner } from '../store/learner.ts';
import { concepts } from '../data.ts';

export function You() {
  const L = useLearner();
  const learned = [...L.states.values()].filter((s) => s.status === 'learned' || s.status === 'mastered').length;
  const known = [...L.states.values()].filter((s) => s.status === 'assumed').length;
  const tiles: [string, string, string][] = [
    ['#/shelf', 'Shelf', `${learned} ideas learned, each in a sentence`],
    ['#/progress', 'Progress', 'Chapters, subjects, answers shown'],
    ['#/map', 'Atlas', `All ${concepts.length} ideas on one map`],
    ['#/settings', 'Settings', 'Answer limits, backup, reset'],
  ];
  return (
    <div className="you-page">
      <div className="eyebrow">{learned} learned · {known} known already · of {concepts.length}</div>
      <h1>You.</h1>
      <div className="you-tiles">{tiles.map(([href, t, d]) => <a key={href} className="ch-card" href={href}><b className="ch-name">{t}</b><span className="ch-goal">{d}</span></a>)}</div>
    </div>
  );
}
