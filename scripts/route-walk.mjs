// Walks the book-first journey in a real browser: the Book shows every chapter, a chapter opens as a
// route of stations, "Start here" on an idea serves that idea first, the session links back to the
// route, "I'm on page N" lands on that page's ideas, and all of it survives a reload.
//
//   node scripts/route-walk.mjs                  # starts its own dev server
//   SHOTS=/some/dir node scripts/route-walk.mjs  # also saves screenshots there
//   CHROME=/path/to/chrome node scripts/route-walk.mjs
//
// Needs Playwright with Chromium (`npm i -g playwright && npx playwright install chromium`).
import { spawn } from 'node:child_process';
import { createRequire } from 'node:module';
import { fileURLToPath } from 'node:url';

const require = createRequire(import.meta.url);
let chromium;
try { ({ chromium } = require('playwright')); } catch { ({ chromium } = createRequire(`${process.cwd()}/`)('playwright')); }

const root = fileURLToPath(new URL('..', import.meta.url));
const PORT = Number(process.env.PORT ?? 5298);
const SHOTS = process.env.SHOTS;
const X = 'rigid.rotation-matrix';

const server = spawn('npx', ['vite', '--port', String(PORT), '--strictPort'], { cwd: `${root}apps/web`, stdio: 'pipe' });
await new Promise((ok, fail) => {
  server.stdout.on('data', (d) => { if (String(d).includes('Local')) ok(); });
  server.on('exit', (c) => fail(new Error(`vite exited ${c}`)));
  setTimeout(() => fail(new Error('vite did not start')), 30_000);
});

const browser = await chromium.launch(process.env.CHROME ? { executablePath: process.env.CHROME } : {});
const page = await browser.newPage({ viewport: { width: 1440, height: 900 } });
const errors = [];
page.on('pageerror', (e) => errors.push(String(e)));
page.on('console', (m) => { if (m.type() === 'error') errors.push(m.text()); });
const base = `http://localhost:${PORT}/`;
const shot = async (name) => { if (SHOTS) await page.screenshot({ path: `${SHOTS}/${name}.png` }); };
let failed = 0;
const check = (ok, what) => { console.log(`${ok ? '✓' : '✗'} ${what}`); if (!ok) failed++; };

try {
  // 1. the Book
  await page.goto(base);
  await page.waitForSelector('.ch-card');
  check(await page.locator('.ch-cards .ch-card').count() === 11, 'the Book shows 11 chapters');
  await shot('1-book');

  // 2. a chapter as a route
  await page.locator('.ch-cards .ch-card', { hasText: 'Manipulator kinematics' }).click();
  await page.waitForSelector('.station');
  const n = await page.locator('.station').count();
  check(n >= 12 && n <= 26, `chapter 3 is a route of ${n} stations`);
  await page.locator('.station.k-section .st-head').first().click();
  await page.waitForSelector('.st-concepts .cpill');
  await shot('2-route');

  // 3. start at one idea
  await page.goto(`${base}#/book/2/${X}`);
  await page.waitForSelector('.route-sheet .start-here button');
  check((await page.locator('.cpill.sel').count()) === 1, 'the picked idea is selected on its open station');
  await shot('3-concept');
  await page.locator('.route-sheet .start-here button').click();
  await page.waitForFunction(() => location.hash === '#/learn');
  await page.waitForSelector('.route-tag');
  const href = await page.locator('.route-tag').getAttribute('href');
  check(href === `#/book/2/${X}`, `the first task is the start point (${href})`);
  await shot('4-session');

  // 4. back to the route from the session
  await page.locator('.route-tag').click();
  await page.waitForSelector('.cpill.sel');
  check((await page.locator('.cpill.sel').innerText()).length > 0, 'the session links back to the route, idea selected');
  check((await page.locator('.station.here').count()) === 1, 'the route marks where you are');

  // 5. I'm on page N
  await page.goto(base);
  await page.waitForSelector('#page-n');
  await page.fill('#page-n', '40');
  await page.locator('.page-jump button').click();
  await page.waitForFunction(() => location.hash === '#/book/2/p40');
  await page.waitForSelector('.route-sheet h2');
  check((await page.locator('.route-sheet h2').innerText()).includes('page 40'), "I'm on page 40 lands on its ideas");
  check((await page.locator('.cpill.on-page').count()) > 0, "the page's ideas are marked on the route");
  await shot('5-page');

  // 6. a reload keeps it all
  await page.goto(base);
  await page.reload();
  await page.waitForSelector('.ch-card.here');
  check((await page.locator('.ch-card.here').innerText()).includes('Rigid body motion'), 'after a reload the Book shows where you are');
  await shot('6-home-after');
  check(errors.length === 0, `no page errors${errors.length ? `: ${errors.slice(0, 3).join(' | ')}` : ''}`);
} catch (e) {
  console.log(`✗ ${e.message}`); failed++;
  await shot('error');
} finally {
  await browser.close();
  server.kill();
}
console.log(failed ? `\n${failed} failed` : '\nall good');
process.exit(failed ? 1 : 0);
