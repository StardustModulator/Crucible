// Prediction widgets that live below the stage (DOM): slider value, count stepper,
// picture choice (mini stages), order tiles. In-stage widgets live in Stage2D / Stage3D.
import type { Widget, Prediction, Scene } from '@crucible/engine';
import { htmlRich } from './rich.tsx';
import { rotX, rotY, rotZ, mul, rotOf, transOf, homog, type Mat } from '@crucible/math';
import { Stage } from './Stage.tsx';
import { GhostCursor } from './Ghost.tsx';

export const IN_STAGE = new Set<Widget['k']>(['point', 'vector', 'frame', 'angle', 'interval', 'sketch', 'point3', 'frame3']);
export const isInStage = (w: Widget) => IN_STAGE.has(w.k) || (w.k === 'value' && w.display === 'numberline');
/** Widgets that live on the stage but also get a toolbar below it. */
export const hasTools = (w: Widget) => w.k === 'frame3';

interface Props {
  widget: Widget; value: Prediction | null; onChange: (p: Prediction) => void; locked: boolean; truth?: Prediction | null;
  coach?: boolean;                 // first encounter with this widget kind: a ghost hand shows the move once
}

const fmt = (x: number, step: number) => {
  const d = Math.min(4, (String(step).split('.')[1] ?? '').length); // as many decimals as the step has (0.25 → 2)
  return x.toFixed(d).replace(/^-0(\.0*)?$/, '0');
};

export function DomWidget({ widget, value, onChange, locked, truth, coach }: Props) {
  const ghost = !!coach && !locked;
  switch (widget.k) {
    case 'value': {
      if (widget.display === 'numberline') return null;
      const v = (value as number | null) ?? widget.start ?? widget.min;
      const untouched = value === null;
      return <div className={`w-slider ${untouched ? 'untouched' : ''}`}>
        <span className="w-end">{fmt(widget.min, widget.step)}</span>
        <span className="w-track">
          <input type="range" min={widget.min} max={widget.max} step={widget.step} value={v} disabled={locked}
            aria-label="value" onChange={(e) => onChange(Number(e.target.value))} />
          {ghost && untouched && <GhostCursor drag style={{ left: `calc(${((v - widget.min) / (widget.max - widget.min || 1)) * 100}% + ${8 - ((v - widget.min) / (widget.max - widget.min || 1)) * 16}px)` }} />}
        </span>
        <span className="w-end">{fmt(widget.max, widget.step)}</span>
        <output className="w-readout">{untouched ? '?' : fmt(v, widget.step)}</output>
      </div>;
    }
    case 'count': {
      const n = (value as number | null) ?? widget.start ?? 0, untouched = value === null;
      const set = (x: number) => onChange(Math.max(0, Math.min(widget.max, x)));
      return <div className={`w-count ${untouched ? 'untouched' : ''}`}>
        <button className="w-step" disabled={locked || n <= 0} onClick={() => set(n - 1)} aria-label="minus">−</button>
        <output className="w-readout big">{untouched ? '?' : n}</output>
        <button className="w-step" disabled={locked || n >= widget.max} onClick={() => set(n + 1)} aria-label="plus">+{ghost && untouched && <GhostCursor />}</button>
      </div>;
    }
    case 'choice': {
      const sel = value as number | null;
      return <div className={`w-choice ${widget.tall ? 'tall' : ''}`} style={{ gridTemplateColumns: `repeat(${Math.min(4, widget.options.length)}, 1fr)` }}>
        {widget.options.map((sc: Scene, k) => (
          <button key={k} disabled={locked}
            className={`w-card ${sel === k ? 'on' : ''} ${locked && truth === k ? 'truth' : ''}`}
            onClick={() => onChange(k)} aria-label={`option ${String.fromCharCode(65 + k)}`}>
            <span className="w-key">{String.fromCharCode(65 + k)}</span>
            <div className="w-mini"><Stage scene={sc} compact /></div>
            {ghost && sel === null && k === 0 && <GhostCursor />}
          </button>
        ))}
      </div>;
    }
    case 'pick': {
      const sel = new Set((value as number[] | null) ?? []), want = new Set((truth as number[] | undefined) ?? []);
      const toggle = (k: number) => { const s = new Set(sel); s.has(k) ? s.delete(k) : s.add(k); onChange([...s].sort((a, b) => a - b)); };
      // multi-select: square check boxes (choice cards have none) and a standing "One or more"
      return <div className="w-pick">
        <div className="eyebrow w-multi">One or more</div>
        <div className={`w-choice ${widget.tall ? 'tall' : ''}`} style={{ gridTemplateColumns: `repeat(${Math.min(4, widget.options.length)}, 1fr)` }}>
          {widget.options.map((sc: Scene, k) => (
            <button key={k} disabled={locked} aria-pressed={sel.has(k)}
              className={`w-card ${sel.has(k) ? 'on' : ''} ${locked && want.has(k) ? 'truth' : ''}`}
              onClick={() => toggle(k)} aria-label={`option ${String.fromCharCode(65 + k)}`}>
              <span className="w-key"><span className={`w-box ${sel.has(k) ? 'on' : ''}`} aria-hidden>{sel.has(k) ? '✓' : ''}</span>{String.fromCharCode(65 + k)}</span>
              <div className="w-mini"><Stage scene={sc} compact /></div>
              {ghost && value === null && k < 2 && <GhostCursor delay={0.3 + k * 1.3} />}
            </button>
          ))}
        </div>
      </div>;
    }
    case 'order': {
      const ord = (value as number[] | null) ?? widget.tiles.map((_, k) => k);
      const move = (i: number, d: -1 | 1) => {
        const j = i + d; if (j < 0 || j >= ord.length) return;
        const next = [...ord]; [next[i], next[j]] = [next[j]!, next[i]!]; onChange(next);
      };
      return <ol className={`w-order ${value === null ? 'untouched' : ''}`}>
        {ord.map((t, i) => (
          <li key={t} className="w-tile">
            <span className="w-num">{i + 1}</span>
            <span className="w-text">{htmlRich(widget.tiles[t])}</span>
            <button disabled={locked || i === 0} onClick={() => move(i, -1)} aria-label="up">↑</button>
            <button disabled={locked || i === ord.length - 1} onClick={() => move(i, 1)} aria-label="down">↓{ghost && value === null && i === 0 && <GhostCursor />}</button>
          </li>
        ))}
      </ol>;
    }
    case 'frame3': {
      const g = (value as Mat | null) ?? widget.start;
      const turn = (ax: 'x' | 'y' | 'z', deg: number) => {
        const a = (deg * Math.PI) / 180, R = ax === 'x' ? rotX(a) : ax === 'y' ? rotY(a) : rotZ(a);
        onChange(homog(mul(R, rotOf(g)), transOf(g)));      // turn about the fixed axis, in place
      };
      return <div className={`w-turns ${value === null && !locked ? 'untouched' : ''}`}>
        <span className="eyebrow">Turn</span>
        {(['x', 'y', 'z'] as const).map((ax) => <span key={ax} className={`w-turn ax-${ax}`}>
          <button disabled={locked} onClick={() => turn(ax, 15)} aria-label={`turn +15 about ${ax}`}>↺{ghost && value === null && ax === 'z' && <GhostCursor />}</button>
          <b>{ax}</b>
          <button disabled={locked} onClick={() => turn(ax, -15)} aria-label={`turn -15 about ${ax}`}>↻</button>
        </span>)}
        <span className="eyebrow">15° per click · drag the arrows to move</span>
      </div>;
    }
    default: return null;
  }
}

