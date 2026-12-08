// Light math markup in stage text: x_1, R_{ab}, x^2, e^{tA} → real sub/superscripts.
// Accents (θ̇, θ̈, ξ̂, σ̄, x̃) are drawn by hand: most UI fonts place combining dots beside the letter, not above it.
import type { JSX } from 'react';

type Part = { t: string; k: 'n' | 'sub' | 'sup' };
// _ takes a run of digits (q_1u → q₁u) or a letter-led run (g_ab → g with ab below); ^ takes one symbol (x^2y → x², then y).
const RE = /_(\{(?:[^{}]|\{[^{}]*\})*\}|\((?:[^()]|\([^()]*\))*\)|\*|\p{Nd}+′*|[\p{Lu}\p{Ll}\p{Lt}\p{Lo}][\p{Lu}\p{Ll}\p{Lt}\p{Lo}\p{Nd}\p{M}′]*)|\^(\{(?:[^{}]|\{[^{}]*\})*\}|\((?:[^()]|\([^()]*\))*\)|[^\s_^{}(),.;:!?]\p{M}*)/gu;
// Inside a group, a nested _x or ^x becomes Unicode sub/superscript characters (one level of real offset is enough).
const SUB: Record<string, string> = Object.fromEntries([...'0123456789+−-=()aehijklmnoprstuvxβγρφχ'].map((c, i) => [c, [...'₀₁₂₃₄₅₆₇₈₉₊₋₋₌₍₎ₐₑₕᵢⱼₖₗₘₙₒₚᵣₛₜᵤᵥₓᵦᵧᵨᵩᵪ'][i]!]));
const SUP: Record<string, string> = Object.fromEntries([...'0123456789+−-=()niTk'].map((c, i) => [c, [...'⁰¹²³⁴⁵⁶⁷⁸⁹⁺⁻⁻⁼⁽⁾ⁿⁱᵀᵏ'][i]!]));
const conv = (t: string, map: Record<string, string>) => [...t].every((c) => map[c]) ? [...t].map((c) => map[c]).join('') : t;
const flat = (b: string) => b.replace(/([_^])(\{[^{}]*\}|\([^()]*\)|\p{Nd}+|[\p{L}])/gu, (_m, op: string, x: string) => {
  const t = x.startsWith('{') || x.startsWith('(') ? x.slice(1, -1) : x;
  return conv(t, op === '_' ? SUB : SUP);
});
function parts(s: string): Part[] {
  const out: Part[] = []; let last = 0;
  for (const m of s.matchAll(RE)) {
    if (m.index! > last) out.push({ t: s.slice(last, m.index), k: 'n' });
    const raw = (m[1] ?? m[2])!, body = raw.startsWith('{') || raw.startsWith('(') ? flat(raw.slice(1, -1)) : raw;
    out.push({ t: body, k: m[1] !== undefined ? 'sub' : 'sup' });
    last = m.index! + m[0].length;
  }
  if (last < s.length) out.push({ t: s.slice(last), k: 'n' });
  return out;
}

// a base letter followed by a combining hat, tilde, bar, dot or two dots
const ACC = /(\P{M})([\u0302\u0303\u0304\u0305\u0307\u0308])/gu;
const MARK: Record<string, string> = { '\u0302': '\u02c6', '\u0303': '\u02dc', '\u0304': '\u00af', '\u0305': '\u00af', '\u0307': '\u02d9', '\u0308': '\u00a8' }; // hat, tilde, bar, bar, dot, two dots
type Run = { t: string; mark?: string };
function runs(s: string): Run[] {
  const out: Run[] = []; let last = 0;
  for (const m of s.matchAll(ACC)) {
    if (m.index! > last) out.push({ t: s.slice(last, m.index) });
    out.push({ t: m[1]!, mark: MARK[m[2]!]! });
    last = m.index! + m[0].length;
  }
  if (last < s.length) out.push({ t: s.slice(last) });
  return out;
}
const has = (s: string) => /[_^\u0302\u0303\u0304\u0305\u0307\u0308]/.test(s);

/** SVG <text> children. Dots are centred over the letter by an estimated glyph width. */
export function svgRich(s: string | undefined): string | JSX.Element[] | undefined {
  if (!s || !has(s)) return s;
  const out: JSX.Element[] = [];
  const WB = 0.54, WD = 0.33, UP = -0.18; // est. letter width, dot glyph width, dot lift (em)
  let cur = 0, dxNext = 0, k = 0;           // pen's vertical offset from the baseline; pending x correction (em)
  // y and cur are in full-size em; a tspan's own em is 0.72 of that when small, so convert before emitting
  const push = (t: string, y: number, small: boolean, dx = 0) => {
    const f = small ? 0.72 : 1, dy = (y - cur) / f, x = dx + dxNext; cur = y; dxNext = 0;
    out.push(<tspan key={k++} dx={x ? `${x}em` : undefined} dy={dy ? `${+dy.toFixed(4)}em` : undefined} fontSize={small ? '72%' : undefined}>{t}</tspan>);
  };
  for (const p of parts(s)) {
    const y = p.k === 'sub' ? 0.3 : p.k === 'sup' ? -0.45 : 0, small = p.k !== 'n';
    for (const r of runs(p.t)) {
      push(r.t, y, small);
      if (r.mark) { push(r.mark, y + UP, small, -(WB + WD) / 2); dxNext = (WB - WD) / 2; }
    }
  }
  return out;
}

/** HTML children (prompts, 3D labels, tiles). */
export function htmlRich(s: string | undefined): string | JSX.Element[] | undefined {
  if (!s || !has(s)) return s;
  const acc = (t: string, key: string) => runs(t).map((r, j) => (r.mark ? <span key={`${key}.${j}`} className="acc">{r.t}<span className="acc-m" aria-hidden>{r.mark}</span></span> : <span key={`${key}.${j}`}>{r.t}</span>));
  return parts(s).map((p, i) => (p.k === 'sub' ? <sub key={i}>{acc(p.t, `${i}`)}</sub> : p.k === 'sup' ? <sup key={i}>{acc(p.t, `${i}`)}</sup> : <span key={i}>{acc(p.t, `${i}`)}</span>));
}

/**
 * A concept title (or any name with math in it) in its own letter case, math markup rendered. An
 * uppercase eyebrow or tag around it never changes it: e and E, g and G mean different things.
 */
export function Title({ text }: { text: string | undefined }) {
  return <span className="cased">{htmlRich(text)}</span>;
}
