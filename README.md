# Crucible

Predictive learning for robotics mathematics. Starting from addition, a learner masters every concept in
*A Mathematical Introduction to Robotic Manipulation* (Murray, Li, Sastry) by **predicting on graphs**
before seeing the answer.

**Live app:** https://stardustmodulator.github.io/Crucible/ (desktop only)

## Status

| milestone | state |
|---|---|
| M0 · Concept graph | ✅ all 474 pages of Ch 1–9 and App. A–B mapped; 1,126 concepts, every one reaches addition |
| M1 · Platform | ✅ predict → hints → show answer loop, 2D + 3D stages, spaced review (FSRS), local progress, self-limits |
| M2 · Probes for every concept | ✅ 3,131 probes, at least 2 per concept, all through the quality gate |
| M3 · Book-first | ✅ chapters as routes of stations, start anywhere, "I'm on page N"; next: faster first load |

How to use it: open the app on a desktop and pick a chapter (or type the page of the book you are on).
Each chapter is a route from 1 + 1 down to its own sections. Open a station, pick any idea and press
**Start here**: everything beneath it counts as known, and the session starts on that idea. Then
predict: wrong predictions get visual hints until you get it, and **Show answer** is always there but logged.
Your progress stays in your browser (Settings → Backup to save a copy).

Design: [docs/DESIGN.md](docs/DESIGN.md). Writing probes: [docs/PROBES.md](docs/PROBES.md). The previous version of this project lives on the `previous/older` branch.

## Develop

```bash
pnpm install
pnpm graph:check   # validate the concept graph
pnpm test          # tests (includes the probe quality gate)
pnpm typecheck
pnpm playthrough   # plays every probe in a browser, wrong then right (needs Playwright)
node scripts/route-walk.mjs   # walks Book → chapter route → start here → session in a browser
pnpm dev           # run the app locally
```
