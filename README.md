# Crucible

Predictive learning for robotics mathematics. Starting from addition, a learner masters every concept in
*A Mathematical Introduction to Robotic Manipulation* (Murray, Li, Sastry) by **predicting on graphs**
before seeing the answer.

**Live concept map:** https://stardustmodulator.github.io/Crucible/ (desktop only)

## Status

| milestone | state |
|---|---|
| M0 · Concept graph for Chapters 2–4 | ✅ 592 concepts, every page 19–210 mapped, every concept reaches addition |
| M1 · Platform (prediction engine, widgets, storage) | next |
| M2 · First playable path (addition → base/tool/object frames) | planned |

Design: [docs/DESIGN.md](docs/DESIGN.md). The previous version of this project lives on the `previous/older` branch.

## Develop

```bash
pnpm install
pnpm graph:check   # validate the concept graph
pnpm test          # tests
pnpm dev           # run the app locally
```
