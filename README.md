# Crucible

Predictive learning for robotics mathematics. Starting from addition, a learner masters every concept in
*A Mathematical Introduction to Robotic Manipulation* (Murray, Li, Sastry) by **predicting on graphs**
before seeing the answer.

**Live concept map:** https://stardustmodulator.github.io/Crucible/ (desktop only)

## Status

| milestone | state |
|---|---|
| M0 · Concept graph | ✅ every page of Ch 1–7, 9 and App. A–B mapped; every concept reaches addition. Ch 8 in progress |
| M1 · Platform | ✅ predict → hints → show answer loop, 2D + 3D stages, spaced review (FSRS), local progress, self-limits |
| M2 · Probes for every concept | in progress, from arithmetic upward |

How to use it: open the app on a desktop, press **Start**, and predict. Wrong predictions get visual hints
until you get it; **Show answer** is always there but logged. Your progress stays in your browser
(Settings → Backup to save a copy).

Design: [docs/DESIGN.md](docs/DESIGN.md). Writing probes: [docs/PROBES.md](docs/PROBES.md). The previous version of this project lives on the `previous/older` branch.

## Develop

```bash
pnpm install
pnpm graph:check   # validate the concept graph
pnpm test          # tests (includes the probe quality gate)
pnpm typecheck
pnpm playthrough   # plays every probe in a browser, wrong then right (needs Playwright)
pnpm dev           # run the app locally
```
