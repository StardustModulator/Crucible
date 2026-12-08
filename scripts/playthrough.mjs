// Plays every probe in a real browser: a wrong prediction must get a hint, the true one must be
// judged right, and the page must stay free of errors and NaN.
//
//   node scripts/playthrough.mjs                 # all probes, starts its own dev server
//   node scripts/playthrough.mjs arith. rigid.   # only ids starting with these prefixes
//   SEEDS=3 node scripts/playthrough.mjs         # seeds per probe (default 2)
//
// Needs Playwright with Chromium (`npm i -g playwright && npx playwright install chromium`).
import { spawn } from 'node:child_process';
import { createRequire } from 'node:module';
import { fileURLToPath } from 'node:url';

const require = createRequire(import.meta.url);
let chromium;
try { ({ chromium } = require('playwright')); } catch { ({ chromium } = createRequire(`${process.cwd()}/`)('playwright')); }

const root = fileURLToPath(new URL('..', import.meta.url));
const PORT = Number(process.env.PORT ?? 5299);
const SEEDS = Number(process.env.SEEDS ?? 2);
const prefixes = process.argv.slice(2);

/** A clearly wrong prediction for the widget (mirrors packages/probes/test/probes.test.ts). */
function wrongValue(w, t) {
  switch (w.k) {
    case 'point': case 'vector': return [t[0] + 1.5, t[1] - 1.5];
    case 'point3': return [t[0] + 1.2, t[1] - 1.2, t[2] + 1.2];
    case 'frame': return { t: t.t + Math.PI / 2, x: t.x + 1.5, y: t.y };
    case 'frame3': return t.map((r, i) => r.map((v, j) => (j === 3 && i < 3 ? v + 1.2 : v)));
    case 'angle': return t + Math.PI / 3;
    case 'value': { const d = Math.max((w.max - w.min) * 0.25, w.step * 3); return t + d <= w.max ? t + d : t - d; }
    case 'count': return t + 1 <= w.max ? t + 1 : t - 1;
    case 'choice': return (t + 1) % w.options.length;
    case 'pick': { const s = new Set(t); s.has(0) ? s.delete(0) : s.add(0); if (!s.size) s.add(1); return [...s].sort((a, b) => a - b); } // never empty: an empty pick is 'untouched'
    case 'order': { const o = [...t]; [o[0], o[1]] = [o[1], o[0]]; return o; }
    case 'interval': { const d = Math.max((w.max - w.min) * 0.25, w.step * 3); return t[1] + d <= w.max ? [t[0] + d, t[1] + d] : [t[0] - d, t[1] - d]; }
    case 'sketch': return t.map((y) => y + (w.yMax - w.yMin) * 0.4 * (y > (w.yMin + w.yMax) / 2 ? -1 : 1));
    default: throw new Error(`unknown widget ${w.k}`);
  }
}

const server = process.env.URL ? null : spawn(process.execPath, [`${root}/apps/web/node_modules/vite/bin/vite.js`, '--port', String(PORT), '--strictPort', '--bypass-lock'], { cwd: `${root}/apps/web`, stdio: 'pipe' });
process.on('exit', () => server?.kill());
const base = process.env.URL ?? `http://localhost:${PORT}/`;
if (server) await new Promise((ok, fail) => {
  const to = setTimeout(() => fail(new Error('dev server did not start')), 60000);
  server.stdout.on('data', (d) => { if (String(d).includes('Local')) { clearTimeout(to); ok(); } });
  server.on('exit', (c) => fail(new Error(`dev server exited ${c}`)));
});

const browser = await chromium.launch({ args: ['--use-gl=angle', '--use-angle=swiftshader', '--enable-unsafe-swiftshader'] });
const page = await browser.newPage({ viewport: { width: 1440, height: 900 } });
let errs = [];
page.on('pageerror', (e) => errs.push(String(e).slice(0, 200)));
page.on('console', (m) => { if (m.type() === 'error') errs.push(m.text().slice(0, 200)); });

await page.goto(base);
await page.waitForFunction(() => Array.isArray(window.__probeIds), null, { timeout: 60000 });
const ids = (await page.evaluate(() => window.__probeIds)).filter((id) => !prefixes.length || prefixes.some((p) => id.startsWith(p)));
console.log(`${ids.length} probes × ${SEEDS} seeds`);

const fails = [];
/** Let React re-render (two animation frames) so key handlers see the new value. */
const settle = () => page.evaluate(() => new Promise((r) => requestAnimationFrame(() => requestAnimationFrame(() => r(true)))));
const phaseIs = (ph) => page.waitForFunction((ph) => window.__probe?.phase === ph, ph, { timeout: 15000 });
for (const id of ids) {
  for (let s = 1; s <= SEEDS; s++) {
    const seed = 1 + (s - 1) * 7919, tag = `${id} seed ${seed}`;
    errs = [];
    try {
      await page.evaluate((h) => { location.hash = h; }, `#/probe/${id}/${seed}`);
      await page.waitForFunction(({ id }) => window.__probe?.id === id && window.__probe.phase === 'predict', { id }, { timeout: 15000 });
      const { truth, widget } = await page.evaluate(() => ({ truth: window.__probe.truth, widget: window.__probe.widget }));
      // Check is enabled only once the intro animation has finished and a 3D stage has drawn
      await page.waitForFunction(() => window.__probe?.ready === true, null, { timeout: 30000 });
      await page.waitForSelector('.probe-stage .stage2d, .probe-stage canvas', { timeout: 15000 });
      await settle();
      // stage drew something and nothing is NaN
      const drawn = await page.evaluate(() => {
        const svg = document.querySelector('.probe-stage .stage2d');
        if (svg) return { nan: /NaN|Infinity/.test(svg.outerHTML), n: svg.querySelectorAll('*').length };
        return { nan: false, n: document.querySelector('.probe-stage canvas') ? 99 : 0 };
      });
      if (drawn.nan) throw new Error('NaN in stage');
      if (drawn.n < 3) throw new Error('empty stage');
      // wrong → hint
      await page.evaluate((v) => window.__probe.set(v), wrongValue(widget, truth));
      await settle();
      await page.keyboard.press('Enter');
      await phaseIs('wrong');
      const hinted = await page.evaluate(() => /NaN/.test(document.querySelector('.probe-stage')?.innerHTML ?? ''));
      if (hinted) throw new Error('NaN after hint');
      // truth → correct
      await page.evaluate((v) => window.__probe.set(v), truth);
      await settle();
      await page.keyboard.press('Enter');
      await phaseIs('correct');
      if (errs.length) throw new Error(errs[0]);
    } catch (e) {
      fails.push(`${tag}: ${String(e.message ?? e).split('\n')[0]}`);
      console.log(`✗ ${tag}: ${String(e.message ?? e).split('\n')[0]}`);
    }
  }
}
await browser.close();
server?.kill();
console.log(`\n${ids.length * SEEDS - fails.length}/${ids.length * SEEDS} passed`);
process.exit(fails.length ? 1 : 0);
