import { useMemo, useRef, useState, useEffect, useCallback } from 'react';
import { computeLayout, NODE_W, NODE_H } from './layout.ts';
import { concepts, ancestors, descendants, byId, LAYER_TITLES } from './data.ts';
import type { Layer } from '@crucible/content/schema';
import type { ConceptState } from '@crucible/engine';
import { centreView, fitView, type View } from './mapView.ts';
import { svgRich } from './stage/rich.tsx';

/**
 * The concept graph. `home` is the concept to open on (the learner's next one): undefined while
 * the learner is still loading, so the map never paints at a spot it then jumps away from.
 */
export function ConceptMap({ selected, onSelect, states, home }: { selected: string | null; onSelect: (id: string | null) => void; states?: ReadonlyMap<string, ConceptState>; home?: string | null }) {
  const layout = useMemo(computeLayout, []);
  const wrap = useRef<HTMLDivElement>(null);
  const [view, setView] = useState<View>({ x: 0, y: 0, k: 0.5 });
  const [placed, setPlaced] = useState(false);
  const [hover, setHover] = useState<string | null>(null);
  const drag = useRef<{ x: number; y: number; vx: number; vy: number } | null>(null);

  const size = () => ({ w: wrap.current?.clientWidth ?? 0, h: wrap.current?.clientHeight ?? 0 });
  const fit = () => { const { w, h } = size(); setView(fitView(layout, w, h)); };
  const goHome = () => { const { w, h } = size(); if (home) setView(centreView(layout, home, w, h)); };

  // First paint: readable, centred on the selected concept or the learner's next one (the overview if neither).
  useEffect(() => {
    if (placed || home === undefined || !wrap.current) return;
    const { w, h } = size(), id = selected ?? home;
    setView(id ? centreView(layout, id, w, h) : fitView(layout, w, h));
    setPlaced(true);
  }, [layout, home]);

  // Center the selected concept (at the current zoom).
  useEffect(() => {
    const el = wrap.current, n = selected ? layout.nodes.get(selected) : null;
    if (!el || !n || !placed) return;
    setView((v) => centreView(layout, n.id, el.clientWidth, el.clientHeight, v.k));
  }, [selected, layout]);

  const focus = hover ?? selected;
  const lit = useMemo(() => {
    if (!focus) return null;
    return { down: ancestors(focus), up: descendants(focus) };
  }, [focus]);

  const onWheel = useCallback((e: React.WheelEvent) => {
    const el = wrap.current!; const r = el.getBoundingClientRect();
    const mx = e.clientX - r.left, my = e.clientY - r.top;
    setView((v) => {
      const k = Math.max(0.12, Math.min(2.5, v.k * Math.exp(-e.deltaY * 0.0015)));
      return { k, x: mx - ((mx - v.x) * k) / v.k, y: my - ((my - v.y) * k) / v.k };
    });
  }, []);

  const edgeClass = (from: string, to: string) => {
    if (!lit || !focus) return 'edge';
    const inDown = (from === focus || lit.down.has(from)) && (to === focus || lit.down.has(to));
    const inUp = (from === focus || lit.up.has(from)) && (to === focus || lit.up.has(to));
    return inDown ? 'edge down' : inUp ? 'edge up' : 'edge dim';
  };
  const nodeClass = (id: string) => {
    const c = byId.get(id)!;
    const cls = ['node', `L-${c.layer}`, `st-${states?.get(id)?.status ?? 'locked'}`];
    if (states?.get(id)?.flagged) cls.push('flagged');
    if (states?.get(id)?.slipping) cls.push('slipping');
    if (c.book.length) cls.push('book');
    if (id === selected) cls.push('selected');
    if (lit && focus) cls.push(id === focus ? 'focus' : lit.down.has(id) ? 'down' : lit.up.has(id) ? 'up' : 'dim');
    return cls.join(' ');
  };

  return (
    <div className="map" ref={wrap} onWheel={onWheel}
      onPointerDown={(e) => { if ((e.target as Element).closest('.node, .map-tools')) return; drag.current = { x: e.clientX, y: e.clientY, vx: view.x, vy: view.y }; (e.currentTarget as Element).setPointerCapture(e.pointerId); }}
      onPointerMove={(e) => { const d = drag.current; if (d) setView((v) => ({ ...v, x: d.vx + e.clientX - d.x, y: d.vy + e.clientY - d.y })); }}
      onPointerUp={(e) => { const d = drag.current; drag.current = null; if (d && Math.hypot(e.clientX - d.x, e.clientY - d.y) < 4) onSelect(null); }}>
      <svg width="100%" height="100%">
        <defs>{/* slipping: learned grey with a red band along the bottom */}
          <linearGradient id="slip-fill" x1="0" y1="0" x2="0" y2="1"><stop offset="0.8" className="slip-a" /><stop offset="0.8" className="slip-b" /></linearGradient>
        </defs>
        <g transform={`translate(${view.x},${view.y}) scale(${view.k})`} visibility={placed ? 'visible' : 'hidden'}>
          {layout.bands.map((b, i) => (
            <g key={b.layer} className="band">
              <rect x={layout.minX} y={b.top - 18} width={layout.width} height={b.bottom - b.top + 36} className={i % 2 ? 'odd' : ''} />
              <text x={layout.minX + 24} y={b.top - 2} className="band-label">{LAYER_TITLES[b.layer as Layer].toUpperCase()}</text>
            </g>
          ))}
          <g>
            {concepts.flatMap((c) => c.prereqs.map((p) => {
              const a = layout.nodes.get(p), b = layout.nodes.get(c.id);
              if (!a || !b) return null;
              const y1 = a.y - NODE_H / 2, y2 = b.y + NODE_H / 2, my = (y1 + y2) / 2;
              return <path key={p + '>' + c.id} className={edgeClass(p, c.id)} d={`M${a.x},${y1} C${a.x},${my} ${b.x},${my} ${b.x},${y2}`} />;
            }))}
          </g>
          {concepts.map((c) => {
            const n = layout.nodes.get(c.id)!;
            return (
              <g key={c.id} className={nodeClass(c.id)} transform={`translate(${n.x - NODE_W / 2},${n.y - NODE_H / 2})`}
                onMouseEnter={() => setHover(c.id)} onMouseLeave={() => setHover(null)}
                onClick={() => onSelect(c.id)}>
                <rect width={NODE_W} height={NODE_H} rx={3} />
                {c.book.length > 0 && <rect className="book-tick" width={4} height={NODE_H} rx={1} />}
                <text x={c.book.length ? 12 : 10} y={NODE_H / 2 + 4}>{svgRich(c.title.length > 24 ? c.title.slice(0, 23) + '…' : c.title)}</text>
              </g>
            );
          })}
        </g>
      </svg>
      {placed && <div className="map-tools">
        {home && <button className="ghost-btn" onClick={goHome} title="Centre on your next concept">Next up</button>}
        <button className="ghost-btn" onClick={fit} title="See the whole map">Fit all</button>
      </div>}
      <div className="map-hint eyebrow"><span className="key st-mastered" />mastered <span className="key st-learned" />learned <span className="key slipping" />slipping <span className="key st-frontier" />ready <span className="key st-locked" />locked · scroll to zoom · drag to pan</div>
    </div>
  );
}
