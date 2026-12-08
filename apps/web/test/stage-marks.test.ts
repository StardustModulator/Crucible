// Stage marks that carry meaning: an open interval end is a hollow ring (never read as included),
// and a 3D axis carries its label (axes are numbered, e.g. "1" and "3" must align).
import { describe, it, expect } from 'vitest';
import { readFileSync } from 'node:fs';
import { createElement as h } from 'react';
import { renderToStaticMarkup } from 'react-dom/server';
import type { El3, Scene2 } from '@crucible/engine';
import { Stage2D } from '../src/stage/Stage2D.tsx';
import { collectLabels } from '../src/stage/Stage3D.tsx';

describe('open interval ends', () => {
  it('draw as rings in the element colour, closed ends as dots', () => {
    const scene: Scene2 = { dim: 2, view: [-5, -2, 5, 2], els: [{ k: 'interval', a: -3, b: 2, openA: true, role: 'truth' }] };
    const html = renderToStaticMarkup(h(Stage2D, { scene }));
    expect(html).toMatch(/<circle[^>]*class="r-truth openend"/);
    expect(html).toMatch(/<circle[^>]*class="r-truth dot"/);
    const css = readFileSync(new URL('../src/stage/stage.css', import.meta.url), 'utf8');
    const rule = /\.stage2d \.openend \{([^}]*)\}/.exec(css)?.[1] ?? '';
    expect(rule).toMatch(/fill: #fff/);
    expect(rule).toMatch(/stroke: var\(--c/);
  });
});

describe('3D labels', () => {
  it('an axis is labelled just past its + end', () => {
    const els: El3[] = [
      { k: 'axis3', point: [1, 0, 0], dir: [0, 0, 2], length: 3, label: '1', role: 'accent' },
      { k: 'axis3', point: [0, 0, 0], dir: [1, 0, 0], label: '2' },
      { k: 'axis3', point: [0, 0, 0], dir: [0, 1, 0] },                                   // no label: nothing
      { k: 'point3', at: [1, 2, 3], label: 'p' },
    ];
    const ls = collectLabels(els);
    expect(ls.map((l) => l.text)).toEqual(['1', '2', 'p']);
    expect(ls[0]!.at.map((x) => +x.toFixed(6))).toEqual([1, 0, 1.62]);       // 3/2 + 0.12 along +z
    expect(ls[0]!.cls).toBe('lbl3 r-accent');
    expect(ls[1]!.at.map((x) => +x.toFixed(6))).toEqual([2.12, 0, 0]);       // default length 4
  });
});
