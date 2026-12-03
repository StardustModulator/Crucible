// pnpm graph:check [--from <pdf> --to <pdf>]   validate the concept graph + page map
import { load, check } from '../src/graph.ts';

const a = process.argv.slice(2);
const at = (k: string) => { const i = a.indexOf(k); return i >= 0 ? Number(a[i + 1]) : undefined; };
const from = at('--from'), to = at('--to');
const g = load();
const r = check(g, from && to ? { pdfRange: [from, to] } : {});
for (const w of r.warnings.slice(0, 40)) console.log('⚠ ', w);
for (const e of r.errors.slice(0, 80)) console.log('✗ ', e);
if (r.errors.length > 80) console.log(`… ${r.errors.length - 80} more`);
console.log(`\n${Object.entries(r.stats).map(([k, v]) => `${k} ${v}`).join(' · ')} · ${r.warnings.length} warnings · ${r.errors.length} errors`);
process.exit(r.errors.length ? 1 : 0);
