// The 2D stage: renders a declarative scene (world coordinates, y up) and the in-stage
// prediction widgets (drag point / vector / frame / angle / number-line value / interval / sketch).
import { useLayoutEffect, useRef, useState, type PointerEvent as RPE, type JSX } from 'react';
import { svgRich } from './rich.tsx';
import type { El2, Scene2, Widget, Pose2, Prediction } from '@crucible/engine';
import { clamp, round } from '@crucible/math';
import { Ghost2D } from './Ghost.tsx';

type V2 = readonly [number, number];
const ROLES = ['given', 'fixed', 'ghost', 'pred', 'truth', 'hint', 'accent', 'x', 'y', 'z'] as const;

export interface Stage2DProps {
  scene: Scene2;
  overlays?: readonly El2[];             // hints and reveal, drawn above the scene
  widget?: Widget | null;
  value?: Prediction | null;             // current prediction (null = untouched → show the ? ghost)
  onChange?: (v: Prediction) => void;
  locked?: boolean;                      // after correct / reveal
  compact?: boolean;                     // picture-choice thumbnails
  coach?: boolean;                       // first encounter with this widget: play the ghost hand once
}

export function Stage2D({ scene, overlays = [], widget, value, onChange, locked, compact, coach }: Stage2DProps) {
  const svg = useRef<SVGSVGElement>(null);
  const [px, setPx] = useState({ w: 600, h: 400 });
  useLayoutEffect(() => {
    const el = svg.current; if (!el) return;
    const ro = new ResizeObserver(([e]) => setPx({ w: e!.contentRect.width, h: e!.contentRect.height }));
    ro.observe(el); return () => ro.disconnect();
  }, []);
  const [x0, y0, x1, y1] = scene.view;
  const m = compact ? 10 : 0;                                         // card margin so edge labels aren't clipped
  const k = Math.min((px.w - 2 * m) / (x1 - x0), (px.h - 2 * m) / (y1 - y0)) || 1;      // pixels per world unit
  const cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
  const S = (p: V2): V2 => [px.w / 2 + (p[0] - cx) * k, px.h / 2 - (p[1] - cy) * k];
  const W = (s: V2): [number, number] => [cx + (s[0] - px.w / 2) / k, cy - (s[1] - px.h / 2) / k];
  const view = { S, W, k, x0: cx - px.w / 2 / k, x1: cx + px.w / 2 / k, y0: cy - px.h / 2 / k, y1: cy + px.h / 2 / k };

  return (
    <svg ref={svg} className={`stage2d ${compact ? 'compact' : ''}`} width="100%" height="100%">
      <defs>
        {ROLES.map((r) => (
          <marker key={r} id={`ah-${r}`} viewBox="0 0 10 10" refX="8.5" refY="5" markerWidth="7" markerHeight="7" orient="auto-start-reverse">
            <path d="M0,0 L10,5 L0,10 z" className={`fill-${r}`} />
          </marker>
        ))}
        {/* heads for thick arrows: half the relative size, so a heavy shaft doesn't get a huge head */}
        {ROLES.map((r) => (
          <marker key={`s${r}`} id={`ahs-${r}`} viewBox="0 0 10 10" refX="8.5" refY="5" markerWidth="3.5" markerHeight="3.5" orient="auto-start-reverse">
            <path d="M0,0 L10,5 L0,10 z" className={`fill-${r}`} />
          </marker>
        ))}
      </defs>
      <g>{scene.els.map((e, i) => <Element key={i} e={e} v={view} />)}</g>
      <g className="overlays">{overlays.map((e, i) => <Element key={`o${i}`} e={e} v={view} />)}</g>
      {widget && onChange && <InStageWidget widget={widget} value={value ?? null} onChange={onChange} v={view} svg={svg} locked={!!locked} coach={!!coach} given={scene.els} />}
    </svg>
  );
}

interface View { S: (p: V2) => V2; W: (s: V2) => [number, number]; k: number; x0: number; x1: number; y0: number; y1: number }
const cls = (e: { role?: string; dash?: boolean }, extra = '') => `r-${e.role ?? 'given'}${e.dash ? ' dash' : ''} ${extra}`;
const pts = (v: View, ps: readonly V2[]) => ps.map((p) => v.S(p).join(',')).join(' ');
const niceStep = (span: number) => { const raw = span / 10, p = 10 ** Math.floor(Math.log10(raw)); const m = raw / p; return (m < 1.5 ? 1 : m < 3.5 ? 2 : m < 7.5 ? 5 : 10) * p; };

function Label({ at, text, v, role, size = 13, dx = 8, dy = -8 }: { at: V2; text?: string; v: View; role?: string; size?: number; dx?: number; dy?: number }) {
  if (!text) return null;
  const [x, y] = v.S(at);
  return <text x={x + dx} y={y + dy} className={`lbl r-${role ?? 'given'}`} fontSize={size}>{svgRich(text)}</text>;
}

function Element({ e, v }: { e: El2; v: View }) {
  const op = e.opacity ?? 1;
  switch (e.k) {
    case 'grid': {
      const st = e.step ?? niceStep(v.x1 - v.x0), lines: JSX.Element[] = [];
      for (let x = Math.ceil(v.x0 / st) * st; x <= v.x1; x += st) { const [a] = v.S([x, 0]); lines.push(<line key={`x${x}`} x1={a} x2={a} y1={0} y2="100%" className={Math.abs(x) < st / 2 && e.axes !== false ? 'axis' : 'gridline'} />); }
      for (let y = Math.ceil(v.y0 / st) * st; y <= v.y1; y += st) { const [, b] = v.S([0, y]); lines.push(<line key={`y${y}`} y1={b} y2={b} x1={0} x2="100%" className={Math.abs(y) < st / 2 && e.axes !== false ? 'axis' : 'gridline'} />); }
      if (e.labels) {
        const every = e.labels * st, [ox, oy] = v.S([0, 0]);
        const H = v.S([0, v.y0])[1], W = v.S([v.x1, 0])[0], lx = Math.min(Math.max(oy + 16, 14), H - 4), ly = Math.min(Math.max(ox - 6, 22), W - 4);
        for (let x = Math.ceil(v.x0 / every) * every; x <= v.x1; x += every) if (Math.abs(x) > st / 2 && v.S([x, 0])[0] > 16 && v.S([x, 0])[0] < W - 16) lines.push(<text key={`lx${x}`} x={v.S([x, 0])[0]} y={lx} className="ticklbl">{fmt(x).replace('-', '−')}</text>);
        for (let y = Math.ceil(v.y0 / every) * every; y <= v.y1; y += every) if (Math.abs(y) > st / 2 && v.S([0, y])[1] > 16 && v.S([0, y])[1] < H - 12) lines.push(<text key={`ly${y}`} x={ly} y={v.S([0, y])[1] + 4} className="ticklbl" textAnchor="end">{fmt(y).replace('-', '−')}</text>);
      }
      return <g opacity={op}>{lines}</g>;
    }
    case 'numberline': {
      const y = e.y ?? 0, st = e.step ?? 1, [ax, ay] = v.S([e.from, y]), [bx] = v.S([e.to, y]), ticks: JSX.Element[] = [];
      for (let x = e.from; x <= e.to + 1e-9; x += st) {
        const [tx] = v.S([x, y]), major = Math.abs(x - Math.round(x)) < 1e-9;
        ticks.push(<line key={x} x1={tx} x2={tx} y1={ay - (major ? 7 : 4)} y2={ay + (major ? 7 : 4)} className="tick" />);
        if (e.labels !== false && major) ticks.push(<text key={`l${x}`} x={tx} y={ay + 24} className="ticklbl">{Math.round(x)}</text>);
      }
      return <g opacity={op}><line x1={ax - 10} x2={bx + 10} y1={ay} y2={ay} className="nline" />{ticks}</g>;
    }
    case 'point': { const [x, y] = v.S(e.at); return <g opacity={op}><circle cx={x} cy={y} r={e.size ?? 6} className={cls(e, 'dot')} /><Label at={e.at} text={e.label} v={v} role={e.role} /></g>; }
    case 'dots': { const r = e.size ?? Math.min(18, Math.max(7, 0.15 * v.k)); /* size (px) wins; otherwise dots fill a 0.3-unit cell */ return <g opacity={op}>{e.pts.map((p, i) => { const [x, y] = v.S(p); return <circle key={i} cx={x} cy={y} r={r} className={cls(e, 'dot')} />; })}</g>; }
    case 'segment': { const [a, b] = [v.S(e.a), v.S(e.b)]; return <g opacity={op}><line x1={a[0]} y1={a[1]} x2={b[0]} y2={b[1]} strokeWidth={e.width ?? 2} className={cls(e, 'stroke')} /><Label at={[(e.a[0] + e.b[0]) / 2, (e.a[1] + e.b[1]) / 2]} text={e.label} v={v} role={e.role} /></g>; }
    case 'arrow': { const [a, b] = [v.S(e.from), v.S(e.to)]; return <g opacity={op}><line x1={a[0]} y1={a[1]} x2={b[0]} y2={b[1]} strokeWidth={e.width ?? 2.5} className={cls(e, 'stroke')} markerEnd={`url(#${(e.width ?? 2.5) > 4 ? 'ahs' : 'ah'}-${e.role ?? 'given'})`} /><Label at={e.to} text={e.label} v={v} role={e.role} /></g>; }
    case 'polyline': {
      if (e.closed && e.holes?.length) {
        const ring = (ps: readonly V2[]) => ps.map((p, i) => `${i ? 'L' : 'M'}${v.S(p).join(',')}`).join('') + 'Z';
        return <g opacity={op}><path d={[e.pts, ...e.holes].map(ring).join('')} fillRule="evenodd" className={cls(e, e.fill ? 'fillsoft stroke' : 'stroke')} fill={e.fill ? undefined : 'none'} strokeWidth={e.width ?? 2} /><Label at={e.pts[e.pts.length - 1] ?? [0, 0]} text={e.label} v={v} role={e.role} /></g>;
      }
      const Tag = e.closed ? 'polygon' : 'polyline';
      return <g opacity={op}><Tag points={pts(v, e.pts)} className={cls(e, e.fill ? 'fillsoft stroke' : 'stroke')} fill={e.fill ? undefined : 'none'} strokeWidth={e.width ?? 2} /><Label at={e.pts[e.pts.length - 1] ?? [0, 0]} text={e.label} v={v} role={e.role} /></g>;
    }
    case 'circle': { const [x, y] = v.S(e.c); return <g opacity={op}><circle cx={x} cy={y} r={e.r * v.k} className={cls(e, e.fill ? 'fillsoft stroke' : 'stroke')} fill={e.fill ? undefined : 'none'} strokeWidth={e.width ?? 2} /><Label at={[e.c[0] + e.r * 0.7, e.c[1] + e.r * 0.7]} text={e.label} v={v} role={e.role} /></g>; }
    case 'arc': {
      const n = 32, ps: V2[] = [];
      for (let i = 0; i <= n; i++) { const a = e.a0 + ((e.a1 - e.a0) * i) / n; ps.push([e.c[0] + e.r * Math.cos(a), e.c[1] + e.r * Math.sin(a)]); }
      const body = e.wedge ? [e.c, ...ps] : ps, mid = (e.a0 + e.a1) / 2;
      return <g opacity={op}><polyline points={pts(v, body)} className={cls(e, e.wedge ? 'fillsoft stroke' : 'stroke')} fill={e.wedge ? undefined : 'none'} strokeWidth={e.width ?? 2} />
        <Label at={[e.c[0] + e.r * 1.25 * Math.cos(mid), e.c[1] + e.r * 1.25 * Math.sin(mid)]} text={e.label} v={v} role={e.role} dx={-6} dy={5} /></g>;
    }
    case 'frame': return <Frame2 pose={e.pose} len={e.len ?? 1} role={e.role} label={e.label} v={v} op={op} dash={e.dash} />;
    case 'body': {
      const c = Math.cos(e.pose.t), s = Math.sin(e.pose.t);
      const ps = e.shape.map(([a, b]) => [e.pose.x + c * a - s * b, e.pose.y + s * a + c * b] as V2);
      return <g opacity={op}><polygon points={pts(v, ps)} className={cls(e, 'fillsoft stroke')} strokeWidth={2} /></g>;
    }
    case 'arm': {
      const w = e.width ?? 14, ps = e.pts.map(v.S);
      return <g opacity={op} className={cls(e, 'arm')}>
        {e.base !== false && <polygon points={`${ps[0]![0] - 18},${ps[0]![1] + 14} ${ps[0]![0] + 18},${ps[0]![1] + 14} ${ps[0]![0] + 8},${ps[0]![1]} ${ps[0]![0] - 8},${ps[0]![1]}`} className="armbase" />}
        {ps.slice(1).map((p, i) => <line key={i} x1={ps[i]![0]} y1={ps[i]![1]} x2={p[0]} y2={p[1]} strokeWidth={w} className="link" strokeLinecap="round" />)}
        {ps.slice(0, -1).map((p, i) => <circle key={`j${i}`} cx={p[0]} cy={p[1]} r={w * 0.42} className="joint" />)}
        <circle cx={ps[ps.length - 1]![0]} cy={ps[ps.length - 1]![1]} r={w * 0.32} className="tip" />
      </g>;
    }
    case 'curve': case 'param': {
      const n = 160, ps: V2[] = [];
      for (let i = 0; i <= n; i++) {
        const s = e.from + ((e.to - e.from) * i) / n;
        const p: V2 = e.k === 'curve' ? [s, e.f(s)] : e.f(s);
        if (Number.isFinite(p[0]) && Number.isFinite(p[1])) ps.push(p);
      }
      return <g opacity={op}><polyline points={pts(v, ps)} className={cls(e, 'stroke')} fill="none" strokeWidth={e.width ?? 2.5} /><Label at={ps[ps.length - 1] ?? [0, 0]} text={e.label} v={v} role={e.role} /></g>;
    }
    case 'field': {
      const st = e.step ?? niceStep(v.x1 - v.x0) * 1.5, out: JSX.Element[] = [];
      const [rx0, ry0, rx1, ry1] = e.region ?? [v.x0, v.y0, v.x1, v.y1];
      for (let x = Math.ceil(rx0 / st) * st; x <= rx1 + 1e-9; x += st) for (let y = Math.ceil(ry0 / st) * st; y <= ry1 + 1e-9; y += st) {
        const d = e.f([x, y]), n = Math.hypot(d[0], d[1]); if (n < 1e-9 || !Number.isFinite(n)) continue;
        if (e.ticks) { const h = st * 0.3, a = v.S([x - (d[0] / n) * h, y - (d[1] / n) * h]), b = v.S([x + (d[0] / n) * h, y + (d[1] / n) * h]); out.push(<line key={`${x},${y}`} x1={a[0]} y1={a[1]} x2={b[0]} y2={b[1]} className={cls(e, 'stroke field')} strokeWidth={1.4} />); continue; }
        const len = e.scale ? Math.min(st * 0.9, n * e.scale) : Math.min(st * 0.4, n * st * 0.4), a = v.S([x, y]), b = v.S([x + (d[0] / n) * len, y + (d[1] / n) * len]);
        out.push(<line key={`${x},${y}`} x1={a[0]} y1={a[1]} x2={b[0]} y2={b[1]} className={cls(e, 'stroke field')} strokeWidth={1.4} markerEnd={`url(#ah-${e.role ?? 'fixed'})`} />);
      }
      return <g opacity={op}>{out}</g>;
    }
    case 'bar': { const w = e.w ?? 0.8, y0 = e.y0 ?? 0, [a, b] = [v.S([e.x - w / 2, y0 + Math.max(e.h, 0)]), v.S([e.x + w / 2, y0 + Math.min(e.h, 0)])]; return <g opacity={op}><rect x={a[0]} y={a[1]} width={b[0] - a[0]} height={b[1] - a[1]} className={cls(e, 'fillsoft stroke')} strokeWidth={1.5} /><Label at={[e.x, y0 + e.h]} text={e.label} v={v} role={e.role} dx={-6} dy={-8} /></g>; }
    case 'interval': {
      const y = e.y ?? 0, [a, b] = [v.S([e.a, y]), v.S([e.b, y])];
      return <g opacity={op}><line x1={a[0]} y1={a[1]} x2={b[0]} y2={b[1]} className={cls(e, 'stroke')} strokeWidth={7} strokeLinecap="butt" />
        <circle cx={a[0]} cy={a[1]} r={7} className={cls(e, e.openA ? 'openend' : 'dot')} /><circle cx={b[0]} cy={b[1]} r={7} className={cls(e, e.openB ? 'openend' : 'dot')} /></g>;
    }
    case 'text': { const [x, y] = v.S(e.at); return <text x={x} y={y} className={`lbl big r-${e.role ?? 'given'}`} style={{ fontSize: e.size ?? 20 }} textAnchor="middle" dominantBaseline="middle" opacity={op}>{svgRich(e.text)}</text>; }
    case 'matrix': {
      // columns widen to fit their longest entry; font follows the cell size
      const c = e.cell ?? 34, rows = e.rows, [x, y] = v.S(e.at), h = rows.length * c, fs = Math.max(11, Math.min(22, (15 * c) / 34));
      const txt = (val: number | string) => (typeof val === 'number' ? fmt(val) : val);
      const ncol = rows[0]?.length ?? 1;
      const cw = Array.from({ length: ncol }, (_, j) => Math.max(c * 1.4, ...rows.map((r) => String(txt(r[j] ?? '')).length * fs * 0.62 + fs * 0.9)));
      const pad = 8, cx = cw.map((_, j) => pad + cw.slice(0, j).reduce((a, b) => a + b, 0) + cw[j]! / 2), w = cw.reduce((a, b) => a + b, 0) + 2 * pad;
      return <g opacity={op} className={`matrix r-${e.role ?? 'given'}`}>
        <path d={`M${x + 6},${y} h-6 v${h} h6 M${x + w - 6},${y} h6 v${h} h-6`} className="bracket" />
        {rows.map((r, i) => r.map((val, j) => <text key={`${i}${j}`} x={x + cx[j]!} y={y + (i + 0.62) * c} textAnchor="middle" className="cellnum" style={{ fontSize: fs }}>{svgRich(String(txt(val)))}</text>))}
      </g>;
    }
  }
}
const fmt = (x: number) => (Math.abs(x) < 5e-3 ? '0' : Number.isInteger(x) ? String(x) : x.toFixed(2).replace(/0$/, ''));

function Frame2({ pose, len, role, label, v, op = 1, dash }: { pose: Pose2; len: number; role?: string; label?: string; v: View; op?: number; dash?: boolean }) {
  const o = v.S([pose.x, pose.y]), c = Math.cos(pose.t), s = Math.sin(pose.t);
  const xa = v.S([pose.x + c * len, pose.y + s * len]), ya = v.S([pose.x - s * len, pose.y + c * len]);
  const tint = role === 'pred' || role === 'ghost' || role === 'truth' || role === 'hint' ? role : null;
  return <g opacity={op} className={dash ? 'dash' : ''}>
    <line x1={o[0]} y1={o[1]} x2={xa[0]} y2={xa[1]} strokeWidth={3} className={`stroke r-${tint ?? 'x'}`} markerEnd={`url(#ah-${tint ?? 'x'})`} />
    <line x1={o[0]} y1={o[1]} x2={ya[0]} y2={ya[1]} strokeWidth={3} className={`stroke r-${tint ?? 'y'}`} markerEnd={`url(#ah-${tint ?? 'y'})`} />
    <circle cx={o[0]} cy={o[1]} r={4.5} className={`dot r-${role ?? 'given'}`} />
    {label && <text x={o[0] - 10} y={o[1] + 18} className={`lbl r-${role ?? 'given'}`} textAnchor="end" fontSize={14}>{svgRich(label)}</text>}
  </g>;
}

// ───────────── in-stage widgets ─────────────
/** Screen-space path for the ghost hand: glide in to `at` from below right, then drag along `drag` (points after `at`). */
function ghostPath(at: V2, drag: readonly V2[]): { path: string; approach: number; at: V2 } {
  const from: V2 = [at[0] + 36, at[1] + 44], all = [from, at, ...drag];
  let total = 0; const seg: number[] = [];
  for (let i = 1; i < all.length; i++) { const d = Math.hypot(all[i]![0] - all[i - 1]![0], all[i]![1] - all[i - 1]![1]); seg.push(d); total += d; }
  return { path: all.map((p, i) => `${i ? 'L' : 'M'}${p[0].toFixed(1)},${p[1].toFixed(1)}`).join(' '), approach: total ? seg[0]! / total : 0.5, at };
}
/** Points along a circle (screen space) from angle a0 to a1 (world radians, counter-clockwise on screen when a1 > a0). */
const arcPts = (c: V2, r: number, a0: number, a1: number, n = 10): V2[] =>
  Array.from({ length: n }, (_, i) => { const a = a0 + ((a1 - a0) * (i + 1)) / n; return [c[0] + r * Math.cos(a), c[1] - r * Math.sin(a)] as V2; });

function InStageWidget({ widget, value, onChange, v, svg, locked, coach, given }: { widget: Widget; value: Prediction | null; onChange: (p: Prediction) => void; v: View; svg: React.RefObject<SVGSVGElement | null>; locked: boolean; coach: boolean; given: readonly El2[] }) {
  const drag = useRef<((w: [number, number]) => void) | null>(null);
  const latest = useRef<number[]>([]), lastI = useRef<number | null>(null);
  const toWorld = (e: { clientX: number; clientY: number }): [number, number] => {
    const r = svg.current!.getBoundingClientRect();
    return v.W([e.clientX - r.left, e.clientY - r.top]);
  };
  const start = (fn: (w: [number, number]) => void) => (e: RPE) => {
    if (locked) return;
    e.stopPropagation(); e.preventDefault();
    drag.current = fn; fn(toWorld(e));
    // Track the pointer on the window so re-renders of the handle never drop the drag.
    const move = (ev: PointerEvent) => { if (drag.current) drag.current(toWorld(ev)); };
    const up = () => { drag.current = null; lastI.current = null; removeEventListener('pointermove', move); removeEventListener('pointerup', up); removeEventListener('pointercancel', up); };
    addEventListener('pointermove', move); addEventListener('pointerup', up); addEventListener('pointercancel', up);
  };
  const untouched = value === null;
  const snap = (x: number, s?: number) => (s ? round(x, s) : x);
  const handles: V2[] = [];                                   // where the handles sit (world), for the given-point guard below
  const Handle = ({ at, onDrag, ring }: { at: V2; onDrag: (w: [number, number]) => void; ring?: boolean }): JSX.Element => {
    const [x, y] = v.S(at);
    handles.push(at);
    return <g className={`handle ${untouched ? 'pulse' : ''} ${locked ? 'locked' : ''}`} onPointerDown={start(onDrag)}>
      <title>{ring ? 'Turn' : 'Drag'}</title>
      <circle cx={x} cy={y} r={20} className="hit" />
      <circle cx={x} cy={y} r={ring ? 9 : 8} className={ring ? 'ring' : 'knob'} />
    </g>;
  };
  const Q = ({ at }: { at: V2 }): JSX.Element | null => { if (!untouched) return null; const [x, y] = v.S(at); return <g className="qmark"><circle cx={x + 18} cy={y - 18} r={11} /><text x={x + 18} y={y - 14} textAnchor="middle">?</text></g>; };
  const role = untouched ? 'ghost' : 'pred';
  let body: JSX.Element | null = null;
  let ghost: { path: string; approach: number; at: V2 } | null = null;   // the ghost hand's demo stroke (screen space)
  switch (widget.k) {
    case 'point': {
      const p = (value as V2 | null) ?? widget.start ?? [(v.x0 + v.x1) / 2, (v.y0 + v.y1) / 2];
      const a = widget.through, d = a ? Math.hypot(p[0] - a[0], p[1] - a[1]) : 0;
      const far = (v.x1 - v.x0) + (v.y1 - v.y0);
      const ends = a && d > 1e-6 ? [v.S([a[0] - ((p[0] - a[0]) / d) * far, a[1] - ((p[1] - a[1]) / d) * far]), v.S([a[0] + ((p[0] - a[0]) / d) * far, a[1] + ((p[1] - a[1]) / d) * far])] : null;
      body = <>
        {ends && <line x1={ends[0]![0]} y1={ends[0]![1]} x2={ends[1]![0]} y2={ends[1]![1]} strokeWidth={2.5} className={`stroke r-${role} ${untouched ? 'dash' : ''}`} />}
        {a && <circle cx={v.S(a)[0]} cy={v.S(a)[1]} r={5} className="dot r-given" />}
        <circle cx={v.S(p)[0]} cy={v.S(p)[1]} r={7} className={`dot r-${role}`} />
        {Handle({ at: p, onDrag: (w) => onChange([snap(w[0], widget.snap), snap(w[1], widget.snap)]) })}{Q({ at: p })}
      </>;
      { const s0 = v.S(p); ghost = ghostPath(s0, [[s0[0] + 54, s0[1] - 30]]); }
      break;
    }
    case 'vector': {
      const tip = (value as V2 | null) ?? widget.start ?? [widget.from[0] + 1, widget.from[1] + 0.5];
      const [a, b] = [v.S(widget.from), v.S(tip)];
      body = <>
        <line x1={a[0]} y1={a[1]} x2={b[0]} y2={b[1]} strokeWidth={3} className={`stroke r-${role} ${untouched ? 'dash' : ''}`} markerEnd={`url(#ah-${role})`} />
        {Handle({ at: tip, onDrag: (w) => onChange([snap(w[0], widget.snap), snap(w[1], widget.snap)]) })}{Q({ at: tip })}
      </>;
      { const d = [b[0] - a[0], b[1] - a[1]], L = Math.hypot(d[0]!, d[1]!) || 1; ghost = ghostPath(b, [[b[0] + (d[0]! / L) * 40 - (d[1]! / L) * 24, b[1] + (d[1]! / L) * 40 + (d[0]! / L) * 24]]); }
      break;
    }
    case 'frame': {
      const p = (value as Pose2 | null) ?? widget.start, L = 1;
      const tipX: V2 = [p.x + Math.cos(p.t) * L, p.y + Math.sin(p.t) * L];
      const sp = widget.snap;
      // until the frame has been turned, a two-headed arc through the ring says "this turns"
      const turned = Math.abs(p.t - widget.start.t) > 1e-9, o = v.S([p.x, p.y]), rp = L * v.k;
      const cue = !turned && !locked ? arcPts(o, rp, p.t - 0.42, p.t + 0.42, 16) : null;
      body = <>
        <Frame2 pose={p} len={L} role={role} v={v} dash={untouched} />
        {cue && <polyline points={[[o[0] + rp * Math.cos(p.t - 0.42), o[1] - rp * Math.sin(p.t - 0.42)], ...cue].map((q) => q.join(',')).join(' ')} className={`stroke r-${role} turn-cue`} fill="none" strokeWidth={1.6} markerStart={`url(#ah-${role})`} markerEnd={`url(#ah-${role})`} />}
        {Handle({ at: [p.x, p.y], onDrag: (w) => onChange({ t: p.t, x: snap(w[0], sp?.pos), y: snap(w[1], sp?.pos) }) })}
        {Handle({ at: tipX, ring: true, onDrag: (w) => onChange({ ...p, t: snap(Math.atan2(w[1] - p.y, w[0] - p.x), sp?.ang) }) })}
        {Q({ at: [p.x, p.y] })}
      </>;
      ghost = ghostPath(v.S(tipX), arcPts(o, rp, p.t, p.t + 0.9, 12));   // the hidden part: turning by the ring
      break;
    }
    case 'angle': {
      const R = widget.radius ?? 1.5, t = (value as number | null) ?? widget.start ?? 0.6;
      const tip: V2 = [widget.center[0] + R * Math.cos(t), widget.center[1] + R * Math.sin(t)];
      const [a, b] = [v.S(widget.center), v.S(tip)];
      body = <>
        <line x1={a[0]} y1={a[1]} x2={b[0]} y2={b[1]} strokeWidth={3} className={`stroke r-${role} ${untouched ? 'dash' : ''}`} />
        {Handle({ at: tip, onDrag: (w) => onChange(snap(Math.atan2(w[1] - widget.center[1], w[0] - widget.center[0]), widget.snap)) })}{Q({ at: tip })}
      </>;
      ghost = ghostPath(b, arcPts(a, R * v.k, t, t + 0.7, 10));
      break;
    }
    case 'value': {
      if (widget.display !== 'numberline') return null;
      const x = (value as number | null) ?? widget.start ?? (widget.min + widget.max) / 2;
      body = <>
        <line x1={v.S([x, 0])[0]} x2={v.S([x, 0])[0]} y1={v.S([x, 0])[1] - 26} y2={v.S([x, 0])[1]} className={`stroke r-${role}`} strokeWidth={2.5} />
        {Handle({ at: [x, 0], onDrag: (w) => onChange(clamp(snap(w[0], widget.step), widget.min, widget.max)) })}{Q({ at: [x, 0] })}
      </>;
      { const s0 = v.S([x, 0]), dir = x > (widget.min + widget.max) / 2 ? -1 : 1; ghost = ghostPath(s0, [[s0[0] + dir * 70, s0[1]]]); }
      break;
    }
    case 'interval': {
      const [a, b] = (value as [number, number] | null) ?? [widget.min + (widget.max - widget.min) * 0.3, widget.min + (widget.max - widget.min) * 0.6];
      const set = (lo: number, hi: number) => onChange([clamp(snap(Math.min(lo, hi), widget.step), widget.min, widget.max), clamp(snap(Math.max(lo, hi), widget.step), widget.min, widget.max)]);
      const [pa, pb] = [v.S([a, 0]), v.S([b, 0])];
      body = <>
        <line x1={pa[0]} y1={pa[1]} x2={pb[0]} y2={pb[1]} className={`stroke r-${role}`} strokeWidth={8} />
        {Handle({ at: [a, 0], onDrag: (w) => set(w[0], b) })}{Handle({ at: [b, 0], onDrag: (w) => set(a, w[0]) })}{Q({ at: [a, 0] })}{Q({ at: [b, 0] })}
      </>;
      ghost = ghostPath(pa, [[pa[0] - 50, pa[1]], [pa[0] - 50, pa[1] - 34], [pb[0], pb[1] - 34], [pb[0], pb[1]], [pb[0] + 50, pb[1]]]);
      break;
    }
    case 'sketch': {
      const n = widget.samples, xs = Array.from({ length: n }, (_, i) => widget.from + ((widget.to - widget.from) * i) / (n - 1));
      const ys = (value as number[] | null) ?? xs.map(() => (widget.yMin + widget.yMax) / 2);
      latest.current = ys;
      const paint = (w: [number, number]) => {
        const i = Math.round(((w[0] - widget.from) / (widget.to - widget.from)) * (n - 1));
        if (i < 0 || i >= n) { lastI.current = null; return; }
        const y = clamp(w[1], widget.yMin, widget.yMax), next = [...latest.current];
        // fill every sample between the previous and current pointer position so fast strokes stay continuous
        const j0 = lastI.current ?? i, y0 = lastI.current === null ? y : next[j0]!;
        const lo = Math.min(j0, i), hi = Math.max(j0, i);
        for (let j = lo; j <= hi; j++) next[j] = hi === lo ? y : y0 + ((y - y0) * (j - j0)) / (i - j0);
        lastI.current = i; latest.current = next;
        onChange(next);
      };
      const [a] = v.S([widget.from, 0]), [b] = v.S([widget.to, 0]);
      body = <>
        <rect x={a} y={0} width={b - a} height="100%" className="sketchpad" onPointerDown={start(paint)} />
        <polyline points={pts(v, xs.map((x, i) => [x, ys[i]!] as V2))} className={`stroke r-${role} ${untouched ? 'dash' : ''}`} fill="none" strokeWidth={3} pointerEvents="none" />
      </>;
      { // a wave drawn across the pad
        const [, ym] = v.S([0, (widget.yMin + widget.yMax) / 2]), amp = Math.abs(v.S([0, widget.yMax])[1] - ym) * 0.5, w = b - a;
        ghost = ghostPath([a + w * 0.08, ym], Array.from({ length: 16 }, (_, i) => [a + w * (0.08 + (0.84 * (i + 1)) / 16), ym - amp * Math.sin(((i + 1) / 16) * Math.PI * 2)] as V2));
      }
      break;
    }
    default: return null;
  }
  // a given point under an untouched handle stays visible: draw it again above the ghost, its label below
  const covered = untouched && !locked ? given.filter((e): e is Extract<El2, { k: 'point' }> => e.k === 'point' && e.role !== 'fixed' &&
    handles.some((h) => Math.hypot(v.S(h)[0] - v.S(e.at)[0], v.S(h)[1] - v.S(e.at)[1]) < 14)) : [];
  return <g className="widget">
    {body}
    {covered.length > 0 && <g className="covered" pointerEvents="none">{covered.map((e, i) => <g key={i}>
      <Element e={{ ...e, label: undefined }} v={v} />
      {/* its usual label spot (up right) is under the ?, so name it below instead */}
      <Label at={e.at} text={e.label} v={v} role={e.role} dx={-4} dy={30} />
    </g>)}</g>}
    {coach && untouched && !locked && ghost && <Ghost2D path={ghost.path} approach={ghost.approach} at={ghost.at} />}
  </g>;
}
