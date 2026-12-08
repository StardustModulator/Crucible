// First-encounter coaching and untouched-Check rules, per widget kind. Pure (no React), so the
// store and the tests can use it too.
import { startValue, type Prediction, type Scene, type Widget } from '@crucible/engine';

/** A widget kind as the learner meets it: a value is either a slider or a number line. */
export type CoachKind =
  | 'point' | 'vector' | 'frame' | 'angle' | 'slider' | 'numberline' | 'interval' | 'sketch'
  | 'point3' | 'frame3' | 'count' | 'order' | 'choice' | 'pick';

export const coachKind = (w: Widget): CoachKind =>
  w.k === 'value' ? (w.display === 'numberline' ? 'numberline' : 'slider') : w.k;

/**
 * The tiny cue shown the first time a learner meets a widget kind (≤ 3 words; `·`, `?`, `↑ ↓`, `−`, `+` are glyphs).
 * `below`: the widget lives under the stage, so the cue sits at the stage's bottom edge and points down.
 */
export const COACH: Record<CoachKind, { text: string; below: boolean }> = {
  point: { text: 'Drag the ?', below: false },
  numberline: { text: 'Drag the ?', below: false },
  vector: { text: 'Drag the tip', below: false },
  angle: { text: 'Drag the tip', below: false },
  frame: { text: 'Drag · turn ring', below: false },
  interval: { text: 'Drag both ends', below: false },
  sketch: { text: 'Drag to draw', below: false },
  point3: { text: 'Drag the arrows', below: false },
  frame3: { text: 'Turn · drag arrows', below: false },
  slider: { text: 'Slide to set', below: true },
  count: { text: 'Tap − or +', below: true },
  order: { text: 'Use ↑ ↓', below: true },
  choice: { text: 'Tap one card', below: true },
  pick: { text: 'Tap all correct', below: true },
};

/**
 * What Check says when nothing has been entered yet. `order` has no entry: its tiles already show
 * a complete answer (there is no `?` placeholder), so Check commits the shown order.
 */
export const UNTOUCHED: Record<Exclude<CoachKind, 'order'>, string> = {
  point: 'Move the ? first',
  numberline: 'Move the ? first',
  vector: 'Drag the tip first',
  angle: 'Drag the tip first',
  frame: 'Move or turn it first',
  interval: 'Drag an end first',
  sketch: 'Draw the curve first',
  point3: 'Drag an arrow first',
  frame3: 'Turn or move it first',
  slider: 'Slide first',
  count: 'Set a number first',
  choice: 'Pick a card first',
  pick: 'Pick every card that fits',
};

/**
 * The prediction Check commits, or null when the widget still counts as untouched:
 * nothing entered yet, or a pick whose cards were all toggled off again (a pick truth is never empty).
 * An untouched order commits the order on screen.
 */
export function toCommit(w: Widget, value: Prediction | null, scene: Scene): Prediction | null {
  if (value === null) return w.k === 'order' ? startValue(w, scene) : null;
  if (w.k === 'pick' && Array.isArray(value) && value.length === 0) return null;
  return value;
}

export const untouchedNote = (w: Widget): string => {
  const k = coachKind(w);
  return k === 'order' ? '' : UNTOUCHED[k];
};
