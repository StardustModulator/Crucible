import { test, expect } from 'vitest';
import { renderToStaticMarkup } from 'react-dom/server';
import { htmlRich } from '../src/stage/rich.tsx';

// Strip the wrapper spans: keep only <sub>/<sup> structure and text.
const h = (s: string) => renderToStaticMarkup(htmlRich(s) as never).replace(/<\/?span>/g, '');

test('sub/superscript markup', () => {
  expect(h('R_ab')).toBe('R<sub>ab</sub>');
  expect(h('q_1u_2')).toBe('q<sub>1</sub>u<sub>2</sub>');
  expect(h('L_2²')).toBe('L<sub>2</sub>²');
  expect(h('J_hᵀ')).toBe('J<sub>h</sub>ᵀ');
  expect(h('F_*X')).toBe('F<sub>*</sub>X');
  expect(h('Ad_{g_1}')).toBe('Ad<sub>g₁</sub>');
  expect(h('e^(ε(A+B))')).toBe('e<sup>ε(A+B)</sup>');
  expect(h('Ad_((g1 g2)⁻¹)')).toBe('Ad<sub>(g1 g2)⁻¹</sub>');
  expect(h('g_{ab}^{-1}')).toBe('g<sub>ab</sub><sup>-1</sup>');
  expect(h('(Rw)^, then')).toBe('(Rw)^, then');
});
