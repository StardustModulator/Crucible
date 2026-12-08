// The ghost hand: a one-shot cursor that shows how to work a widget the first time a learner meets it.
// It never takes pointer events and fades out by itself (played twice).
import { useEffect, useRef, useSyncExternalStore, type CSSProperties } from 'react';

const REDUCE = '(prefers-reduced-motion: reduce)';
/** The learner asked the system for less motion (false where there is no window, e.g. in tests). */
export function useReducedMotion(): boolean {
  return useSyncExternalStore((cb) => {
    if (typeof matchMedia !== 'function') return () => {};
    const q = matchMedia(REDUCE); q.addEventListener('change', cb); return () => q.removeEventListener('change', cb);
  }, () => typeof matchMedia === 'function' && matchMedia(REDUCE).matches, () => false);
}

/** An arrow cursor with its tip at (0, 0). */
const CURSOR = 'M0,0 L0,17 L4.3,13 L7.4,19.6 L10.4,18.3 L7.4,11.9 L13,11.9 Z';

/** The cursor as a DOM element, placed by its tip; `drag` slides it sideways instead of tapping. */
export function GhostCursor({ drag, delay, style }: { drag?: boolean; delay?: number; style?: CSSProperties }) {
  return <svg className={`ghost-cursor ${drag ? 'drag' : ''}`} viewBox="-1 -1 16 22" width={17} height={23} aria-hidden
    style={{ ...style, ...(delay ? { animationDelay: `${delay}s` } : {}) }}>
    <path d={CURSOR} />
  </svg>;
}

/** A small inline cursor icon for the coach pill. */
export const CursorIcon = () => <svg className="coach-icon" viewBox="-1 -1 16 22" width={11} height={15} aria-hidden><path d={CURSOR} /></svg>;

/**
 * The cursor inside an SVG stage: it glides in to the handle (`approach` = the share of `path` spent
 * getting there), presses, and drags along the rest of `path` (screen pixels) with a faint knob in tow.
 * With reduced motion (`still`, by default the system setting) it just rests on the handle, like the CSS
 * ghost does: SMIL ignores the CSS media query, so this is decided here.
 */
export function Ghost2D({ path, approach, at, still }: { path: string; approach: number; at: readonly [number, number]; still?: boolean }) {
  const reduce = useReducedMotion();
  return (still ?? reduce) ? <StillGhost at={at} /> : <MovingGhost path={path} approach={approach} />;
}

function StillGhost({ at }: { at: readonly [number, number] }) {
  return <g className="ghost2d still" transform={`translate(${at[0].toFixed(1)},${at[1].toFixed(1)})`} opacity={0.9} pointerEvents="none">
    <path d={CURSOR} className="ghost-arrow" />
  </g>;
}

function MovingGhost({ path, approach }: { path: string; approach: number }) {
  const g = useRef<SVGGElement>(null);
  // SMIL timing counts from the document start, so begin explicitly when the ghost appears
  useEffect(() => { g.current?.querySelectorAll('animate, animateMotion').forEach((a) => (a as SVGAnimationElement).beginElement?.()); }, []);
  const a = Math.min(0.9, Math.max(0.05, approach)).toFixed(3);
  const T = { dur: '2.8s', repeatCount: '2', fill: 'freeze', begin: 'indefinite' } as const;
  return <g ref={g} className="ghost2d" opacity={0} pointerEvents="none">
    <animateMotion {...T} path={path} calcMode="linear" keyPoints={`0;${a};${a};1;1`} keyTimes="0;0.3;0.42;0.82;1" />
    <animate attributeName="opacity" {...T} values="0;1;1;0" keyTimes="0;0.12;0.86;1" />
    <circle r={9} className="ghost-knob" opacity={0}><animate attributeName="opacity" {...T} values="0;0;0.8;0.8;0" keyTimes="0;0.34;0.42;0.86;1" /></circle>
    <path d={CURSOR} className="ghost-arrow" />
  </g>;
}
