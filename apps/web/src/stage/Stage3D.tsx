// The 3D stage (z up): renders El3 elements and the 3D prediction widgets
// (point3: drag along axes; frame3: drag + rotate a frame with an on-screen gizmo).
import { Canvas, useFrame, useThree } from '@react-three/fiber';
import { htmlRich } from './rich.tsx';
import { OrbitControls, Line, PivotControls, Grid } from '@react-three/drei';
import { Matrix4, Vector3, Quaternion } from 'three';
import { useMemo, useRef, useState, type RefObject } from 'react';
import { Loading3D } from './Loading3D.tsx';
import { GhostCursor } from './Ghost.tsx';
import type { El3, Scene3, Widget, Prediction } from '@crucible/engine';
import { add, scale, normalize, sub, norm } from '@crucible/math';

type V3 = readonly [number, number, number];
export const ROLE_COLOR: Record<string, string> = {
  given: '#111111', fixed: '#8a8b8c', ghost: '#a31f34', pred: '#a31f34', truth: '#1f5fbf', hint: '#d98a00', accent: '#6d3fa6',
  x: '#c8452f', y: '#2e8b57', z: '#2d63c8',
};
const col = (role?: string) => ROLE_COLOR[role ?? 'given'] ?? ROLE_COLOR.given!;

export interface Stage3DProps {
  scene: Scene3; overlays?: readonly El3[]; widget?: Widget | null; value?: Prediction | null;
  onChange?: (v: Prediction) => void; locked?: boolean; compact?: boolean;
  coach?: boolean;                 // first encounter: a ghost hand over the point's handle
  onReady?: () => void;            // the canvas has drawn its first frame
}

export function Stage3D({ scene, overlays = [], widget, value, onChange, locked, compact, coach, onReady }: Stage3DProps) {
  const [drawn, setDrawn] = useState(false);
  const vw = scene.view ?? {};
  const target = (vw.target ?? [0, 0, 0.5]) as V3, d = vw.distance ?? 6, yaw = vw.yaw ?? -0.9, pitch = vw.pitch ?? 0.45;
  const cam: [number, number, number] = [target[0] + d * Math.cos(pitch) * Math.cos(yaw), target[1] + d * Math.cos(pitch) * Math.sin(yaw), target[2] + d * Math.sin(pitch)];
  const labels = useMemo(() => collectLabels([...scene.els, ...overlays]), [scene, overlays]);
  const q = widget && onChange && value === null && (widget.k === 'point3' || widget.k === 'frame3')
    ? (widget.k === 'point3' ? widget.start : ([widget.start[0]![3]!, widget.start[1]![3]!, widget.start[2]![3]!] as V3)) : null;
  const all = q ? [...labels, { at: q, text: '?', cls: 'q3' }, ...(coach && widget?.k === 'point3' ? [{ at: q, text: '', cls: 'hand3' }] : [])] : labels;
  const spans = useRef<(HTMLSpanElement | null)[]>([]);
  return (
    <div className={`stage3d ${compact ? 'compact' : ''}`}>
      <Canvas camera={{ position: cam, fov: 40, up: [0, 0, 1], near: 0.05, far: 200 }} dpr={[1, 2]} gl={{ antialias: true, preserveDrawingBuffer: true }}>
        <color attach="background" args={['#ffffff']} />
        <ambientLight intensity={0.85} />
        <directionalLight position={[3, -4, 6]} intensity={0.9} />
        {scene.els.map((e, i) => <Element3 key={i} e={e} />)}
        {overlays.map((e, i) => <Element3 key={`o${i}`} e={e} />)}
        {widget && onChange && <Widget3 widget={widget} value={value ?? null} onChange={onChange} locked={!!locked} />}
        <OrbitControls target={target as unknown as [number, number, number]} makeDefault enablePan={false} enabled={!compact} />
        <Projector items={all} spans={spans} />
        {!drawn && <FirstFrame onDrawn={() => { setDrawn(true); onReady?.(); }} />}
      </Canvas>
      <div className="labels3" aria-hidden>{all.map((l, i) => <span key={`${i}:${l.cls}:${l.text}`} ref={(el) => { spans.current[i] = el; }} className={l.cls} style={l.size ? { fontSize: l.size } : undefined}>{l.cls === 'hand3' ? <GhostCursor /> : htmlRich(l.text)}</span>)}</div>
      {!drawn && !compact && <Loading3D />}
    </div>
  );
}

export interface Label3 { at: V3; text: string; cls: string; size?: number }
/** The + end of a drawn axis3 line (it runs `length` long, centred on `point`). */
const axisEnd = (e: Extract<El3, { k: 'axis3' }>, past = 0): V3 => add(e.point, scale(normalize(e.dir), (e.length ?? 4) / 2 + past)) as unknown as V3;
/** Where each element's label sits: a point, a frame's origin, an arrow's tip, a segment's end, a sphere's centre, just past an axis's + end. */
export function collectLabels(els: readonly El3[]): Label3[] {
  const out: Label3[] = [];
  for (const e of els) {
    const cls = `lbl3 r-${e.role ?? 'given'}`;
    if (e.k === 'text3') out.push({ at: e.at, text: e.text, cls, ...(e.size ? { size: e.size } : {}) });
    else if (e.label) {
      const at: V3 | null = e.k === 'point3' ? e.at : e.k === 'frame3' ? [e.g[0]![3]!, e.g[1]![3]!, e.g[2]![3]!] : e.k === 'arrow3' ? e.to : e.k === 'segment3' ? e.b
        : e.k === 'sphere3' ? e.c : e.k === 'axis3' ? axisEnd(e, 0.12) : null;
      if (at) out.push({ at, text: e.label, cls });
    }
  }
  return out;
}

/** Calls back once two frames have been rendered (the first frame is on screen). */
function FirstFrame({ onDrawn }: { onDrawn: () => void }) {
  const n = useRef(0);
  useFrame(() => { if (++n.current === 2) onDrawn(); });
  return null;
}

/** Projects 3D label anchors to screen space every frame (no React re-render). */
function Projector({ items, spans }: { items: readonly Label3[]; spans: RefObject<(HTMLSpanElement | null)[]> }) {
  const { camera, size } = useThree();
  const v = useMemo(() => new Vector3(), []);
  useFrame(() => {
    items.forEach((l, i) => {
      const el = spans.current?.[i]; if (!el) return;
      v.set(l.at[0], l.at[1], l.at[2]).project(camera);
      const hidden = v.z > 1;
      el.style.transform = `translate(${((v.x + 1) / 2) * size.width}px, ${((1 - v.y) / 2) * size.height}px)`;
      el.style.visibility = hidden ? 'hidden' : 'visible';
    });
  });
  return null;
}

const V = (p: V3) => new Vector3(p[0], p[1], p[2]);

function Arrow3({ from, to, color, width = 3, dashed }: { from: V3; to: V3; color: string; width?: number; dashed?: boolean }) {
  const dir = sub(to, from), L = norm(dir);
  const q = useMemo(() => new Quaternion().setFromUnitVectors(new Vector3(0, 1, 0), V(normalize(dir) as unknown as V3)), [dir[0], dir[1], dir[2]]);
  if (L < 1e-9) return null;
  const head = Math.min(0.18, L * 0.35), base = add(from, scale(dir, (L - head) / L)) as unknown as V3;
  const mid = add(base, scale(dir, head / 2 / L)) as unknown as V3;
  return <group>
    <Line points={[V(from), V(base)]} color={color} lineWidth={width} dashed={dashed} dashSize={0.08} gapSize={0.06} />
    <mesh position={V(mid)} quaternion={q}><coneGeometry args={[head * 0.4, head, 16]} /><meshStandardMaterial color={color} /></mesh>
  </group>;
}

function Frame3({ g, len = 1, role, dashed }: { g: readonly (readonly number[])[]; len?: number; role?: string; label?: string; dashed?: boolean }) {
  const o: V3 = [g[0]![3]!, g[1]![3]!, g[2]![3]!];
  const tint = role === 'pred' || role === 'ghost' || role === 'truth' || role === 'hint' ? col(role) : null;
  const axes = [0, 1, 2].map((j) => [o[0] + g[0]![j]! * len, o[1] + g[1]![j]! * len, o[2] + g[2]![j]! * len] as V3);
  return <group>
    {axes.map((a, j) => <Arrow3 key={j} from={o} to={a} color={tint ?? col(['x', 'y', 'z'][j])} dashed={dashed} />)}
    <mesh position={V(o)}><sphereGeometry args={[0.05, 16, 16]} /><meshStandardMaterial color={col(role)} /></mesh>
  </group>;
}

function Element3({ e }: { e: El3 }) {
  const c = col(e.role), op = e.opacity ?? 1, transparent = op < 1;
  switch (e.k) {
    case 'floor': return <Grid args={[e.size ?? 6, e.size ?? 6]} rotation={[Math.PI / 2, 0, 0]} cellSize={e.step ?? 0.5} sectionSize={(e.step ?? 0.5) * 2} cellColor="#e3e3df" sectionColor="#c2c0bf" fadeDistance={30} infiniteGrid={false} />;
    case 'point3': return <mesh position={V(e.at)}><sphereGeometry args={[e.size ?? 0.07, 20, 20]} /><meshStandardMaterial color={c} transparent={transparent} opacity={op} /></mesh>;
    case 'segment3': return <Line points={[V(e.a), V(e.b)]} color={c} lineWidth={e.width ?? 2.5} dashed={e.dash} dashSize={0.08} gapSize={0.06} transparent={transparent} opacity={op} />;
    case 'arrow3': return <Arrow3 from={e.from} to={e.to} color={c} width={e.width} dashed={e.dash} />;
    case 'path3': return <Line points={[...e.pts, ...(e.closed && e.pts.length ? [e.pts[0]!] : [])].map(V)} color={c} lineWidth={e.width ?? 2.5} dashed={e.dash} transparent={transparent} opacity={op} />;
    case 'frame3': return <Frame3 g={e.g} len={e.len} role={e.role} label={e.label} dashed={e.dash} />;
    case 'axis3': {
      const L = e.length ?? 4, u = normalize(e.dir), end = axisEnd(e), head = 0.2;
      const line = <Line points={[V(add(e.point, scale(u, -L / 2)) as unknown as V3), V(end)]} color={c} lineWidth={e.width ?? 1.5} dashed={!e.solid} dashSize={0.12} gapSize={0.08} transparent={transparent} opacity={op} />;
      if (!e.arrow) return line;
      // the turning sense: a cone whose tip is the + end
      const q = new Quaternion().setFromUnitVectors(new Vector3(0, 1, 0), V(u as unknown as V3));
      return <group>{line}<mesh position={V(axisEnd(e, -head / 2))} quaternion={q}><coneGeometry args={[head * 0.35, head, 16]} /><meshStandardMaterial color={c} transparent={transparent} opacity={op} /></mesh></group>;
    }
    case 'box3': {
      const m = new Matrix4().set(e.g[0]![0]!, e.g[0]![1]!, e.g[0]![2]!, e.g[0]![3]!, e.g[1]![0]!, e.g[1]![1]!, e.g[1]![2]!, e.g[1]![3]!, e.g[2]![0]!, e.g[2]![1]!, e.g[2]![2]!, e.g[2]![3]!, 0, 0, 0, 1);
      return <mesh matrixAutoUpdate={false} matrix={m}><boxGeometry args={[e.half[0] * 2, e.half[1] * 2, e.half[2] * 2]} /><meshStandardMaterial color={c} transparent opacity={e.opacity ?? 0.35} /></mesh>;
    }
    case 'plane3': {
      const q = new Quaternion().setFromUnitVectors(new Vector3(0, 0, 1), V(normalize(e.normal) as unknown as V3));
      return <mesh position={V(e.point)} quaternion={q}><planeGeometry args={[e.size ?? 3, e.size ?? 3]} /><meshStandardMaterial color={c} transparent opacity={e.opacity ?? 0.18} side={2} /></mesh>;
    }
    case 'sphere3': return <mesh position={V(e.c)}><sphereGeometry args={[e.r, 32, 32]} /><meshStandardMaterial color={c} transparent opacity={e.opacity ?? 0.2} /></mesh>;
    case 'arm3': return <group>{e.joints.slice(1).map((p, i) => <Link3 key={i} a={e.joints[i]!} b={p} r={(e.width ?? 0.08)} color={c} op={op} />)}{e.joints.map((p, i) => <mesh key={`j${i}`} position={V(p)}><sphereGeometry args={[(e.width ?? 0.08) * 1.25, 20, 20]} /><meshStandardMaterial color={i === e.joints.length - 1 ? col('accent') : '#dd7a1f'} transparent={op < 1} opacity={op} /></mesh>)}</group>;
    case 'text3': return null;
  }
}

function Link3({ a, b, r, color, op = 1 }: { a: V3; b: V3; r: number; color: string; op?: number }) {
  const d = sub(b, a), L = norm(d);
  if (L < 1e-9) return null;
  const q = new Quaternion().setFromUnitVectors(new Vector3(0, 1, 0), V(normalize(d) as unknown as V3));
  return <mesh position={V(add(a, scale(d, 0.5)) as unknown as V3)} quaternion={q}><cylinderGeometry args={[r, r, L, 16]} /><meshStandardMaterial color={color} transparent={op < 1} opacity={op} /></mesh>;
}

/** 3D prediction widgets driven by an on-screen gizmo. */
function Widget3({ widget, value, onChange, locked }: { widget: Widget; value: Prediction | null; onChange: (p: Prediction) => void; locked: boolean }) {
  const untouched = value === null;
  if (widget.k === 'point3') {
    const p = (value as V3 | null) ?? widget.start;
    const m = new Matrix4().makeTranslation(p[0], p[1], p[2]);
    return <PivotControls matrix={m} autoTransform={false} disableRotations disableScaling disableSliders={false} depthTest={false} scale={0.9} lineWidth={3} visible={!locked} enabled={!locked}
      onDrag={(local) => { const v = new Vector3().setFromMatrixPosition(local), s = widget.snap ?? 0.05, q = (x: number) => Math.round(x / s) * s; onChange([q(v.x), q(v.y), q(v.z)]); }}>
      <mesh position={[0, 0, 0]}><sphereGeometry args={[0.09, 20, 20]} /><meshStandardMaterial color={col(untouched ? 'ghost' : 'pred')} /></mesh>
    </PivotControls>;
  }
  if (widget.k === 'frame3') {
    const g = (value as readonly (readonly number[])[] | null) ?? widget.start;
    const m = new Matrix4().set(g[0]![0]!, g[0]![1]!, g[0]![2]!, g[0]![3]!, g[1]![0]!, g[1]![1]!, g[1]![2]!, g[1]![3]!, g[2]![0]!, g[2]![1]!, g[2]![2]!, g[2]![3]!, 0, 0, 0, 1);
    const id: number[][] = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
    return <PivotControls matrix={m} autoTransform={false} disableScaling disableSliders depthTest={false} scale={1.1} lineWidth={3} visible={!locked} enabled={!locked}
      onDrag={(local) => { const e = local.elements, q = (x: number) => Math.round(x / 0.05) * 0.05; onChange([[e[0]!, e[4]!, e[8]!, q(e[12]!)], [e[1]!, e[5]!, e[9]!, q(e[13]!)], [e[2]!, e[6]!, e[10]!, q(e[14]!)], [0, 0, 0, 1]]); }}>
      <Frame3 g={id} len={0.9} role={untouched ? 'ghost' : 'pred'} dashed={untouched} />
    </PivotControls>;
  }
  return null;
}
