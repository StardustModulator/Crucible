// Coverage report: which concepts still need probes. Informational unless COVERAGE_STRICT=1.
// Print the list: COVERAGE=1 npx vitest run packages/probes/test/coverage.test.ts
import { describe, it, expect } from 'vitest';
import { load } from '../../content/src/graph.ts';
import { probesOf } from '../src/index.ts';
import { readFileSync } from 'node:fs';

const g = load();
const need = (sketches: number) => Math.max(2, Math.min(3, sketches));

describe('probe coverage', () => {
  it('reports concepts missing probes', () => {
    const scope = process.env.PROBES_FILE ? new Set<string>(JSON.parse(readFileSync(process.env.PROBES_FILE, 'utf8'))) : null;
    const missing = g.concepts.filter((c) => !scope || scope.has(c.id)).filter((c) => probesOf(c.id).length < need(c.probes.length));
    const byLayer = new Map<string, number>();
    for (const c of missing) byLayer.set(c.layer, (byLayer.get(c.layer) ?? 0) + 1);
    if (process.env.COVERAGE) {
      console.log(`${g.concepts.length - missing.length}/${g.concepts.length} concepts fully covered`);
      for (const [l, k] of byLayer) console.log(`  ${l}: ${k} missing`);
      if (process.env.COVERAGE === 'list') for (const c of missing) console.log(`  - ${c.id} (${probesOf(c.id).length}/${need(c.probes.length)})`);
    }
    if (process.env.COVERAGE_STRICT) expect(missing.map((c) => c.id)).toEqual([]);
  });
});
