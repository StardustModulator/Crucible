// Light math markup in stage text: x_1, R_{ab}, x^2, e^{tA} → real sub/superscripts.
import type { JSX } from 'react';

type Part = { t: string; k: 'n' | 'sub' | 'sup' };
// _ takes a whole run of letters/digits (g_ab → g with ab below); ^ takes one symbol (x^2y → x², then y).
const RE = /_(\{[^}]*\}|\([^)]*\)|[\p{L}\p{N}\p{M}′]+)|\^(\{[^}]*\}|\([^)]*\)|[^\s_^{}()]\p{M}*)/gu;
function parts(s: string): Part[] {
  const out: Part[] = []; let last = 0;
  for (const m of s.matchAll(RE)) {
    if (m.index! > last) out.push({ t: s.slice(last, m.index), k: 'n' });
    const raw = (m[1] ?? m[2])!, body = raw.startsWith('{') || raw.startsWith('(') ? raw.slice(1, -1) : raw;
    out.push({ t: body, k: m[1] !== undefined ? 'sub' : 'sup' });
    last = m.index! + m[0].length;
  }
  if (last < s.length) out.push({ t: s.slice(last), k: 'n' });
  return out;
}
const has = (s: string) => /[_^]/.test(s);

/** SVG <text> children. */
export function svgRich(s: string | undefined): string | JSX.Element[] | undefined {
  if (!s || !has(s)) return s;
  let shift = 0;
  return parts(s).map((p, i) => {
    const want = p.k === 'sub' ? 0.3 : p.k === 'sup' ? -0.45 : 0, dy = want - shift; shift = want;
    return <tspan key={i} dy={`${dy}em`} fontSize={p.k === 'n' ? undefined : '72%'}>{p.t}</tspan>;
  });
}

/** HTML children (3D labels, DOM text). */
export function htmlRich(s: string | undefined): string | JSX.Element[] | undefined {
  if (!s || !has(s)) return s;
  return parts(s).map((p, i) => (p.k === 'sub' ? <sub key={i}>{p.t}</sub> : p.k === 'sup' ? <sup key={i}>{p.t}</sup> : <span key={i}>{p.t}</span>));
}
