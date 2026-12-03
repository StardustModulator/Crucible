# Crucible: design

**Goal.** Starting from addition, a learner can master every concept in *A Mathematical
Introduction to Robotic Manipulation* (Murray, Li, Sastry, 1994; "MLS"). They do it by
**predicting**, not reading. A high-school student should be able to walk the whole path.

**Status.** Design v1. Scope is the whole book; we build Chapters 2–4 first.

---

## 1. Principles

1. **Predict before you see.** Every step asks you to commit a prediction first, made with your hands on a graph. Only then does the truth appear.
2. **Graphs, not paragraphs.** All understanding happens in interactive graphics, and text is a label, never a lesson.
3. **No ambiguity.** At every moment exactly one thing is asked: the prompt names it and the stage highlights it.
4. **First principles, no gaps.** Every concept traces back through prerequisites to addition and subtraction, and a test proves it.
5. **Real math.** Every truth shown is computed by a tested math core, never hand-drawn.
6. **Never forget.** Mastery means unaided correct predictions across varied cases, kept alive by spaced review.
7. **Answers are allowed, never the habit.** "Show answer" always exists. Every use is logged, shown back to you, and can be limited by you.

## 2. Text policy

| allowed | limit | example |
|---|---|---|
| prompt (the one question on screen) | ≤ 8 words | "Where does the dot land?" |
| labels (axes, frames, buttons) | ≤ 3 words | "Base frame", "Commit", "Hint" |
| math symbols and numbers | as needed | θ, ω, g_st, 0.5, R ∈ SO(3) |
| formula card | revealed after mastery, as a reward | g_so = g_st · g_to |
| paragraphs, explanations, definitions | **never** | — |

Every prompt comes from a small, fixed vocabulary of question patterns (§4.3). Learners
meet the same handful of phrasings again and again, so nothing is ever ambiguous.

## 3. The prediction loop

```
 SETUP ──► CAUSE ──► PREDICT ──► COMMIT ──► JUDGE ──┬─ correct ─► REVEAL ─► NEXT
 (scene)   (what     (? ghost:    (lock)    (math    │
            happens)  you place)            error)   └─ wrong ───► HINT n ─► PREDICT again
                                                                      │
                                                     [Show answer] ◄──┘ (always available, logged)
```

- **SETUP:** the scene shows the givens, e.g. a frame and a point.
- **CAUSE:** an animation shows what happens, e.g. "frame turns by θ". It can be replayed at any time (⟲).
- **PREDICT:** a pulsing **?** ghost marks the slot. You manipulate it with one of the prediction widgets (§5).
- **JUDGE:** the error is measured in the problem's own geometry and compared to a per-probe tolerance. Examples: point distance, angle between axes, area between curves, wrong sign.
- **Correct:**
  - Your ghost and the truth overlap, with a short success mark.
  - The probe goes back into the schedule (§6).
- **Wrong:**
  - Nothing about the answer is revealed.
  - The next **visual hint** in that probe's ladder appears, and you predict again. Hints keep coming as long as you keep trying.
- **Show answer:**
  - It is always visible. Using it reveals the truth with a slow replay of the cause.
  - The use is logged: per probe, per concept, and per day.
  - That attempt never counts toward mastery.

### 3.1 Hint ladder (visual, cumulative, per probe)

| level | what it does | example (rotate a frame by θ) |
|---|---|---|
| H1 · **Focus** | highlights the part of the scene that matters | the rotation axis glows |
| H2 · **Direction** | shows which way, not how far | a curved arrow shows the turning sense |
| H3 · **Bracket** | narrows the answer to a region | a wedge where the x-axis must land |
| H4 · **Sub-step** | shows the intermediate result of a two-step cause | the frame after the first rotation only |
| H5 · **Prerequisite** | a one-tap detour to a quick prediction on the prerequisite this error points to, then back | "Order matters" mini-probe |

**Misconception detectors** classify a wrong answer before choosing the hint. For example:
- The answer equals g_to·g_st, so you composed in the wrong order.
- The answer used θ in the wrong direction.

Each detector maps to the hint that addresses that specific mistake, and if it repeats, to the H5 detour.

### 3.2 Show-answer accountability

- **Logged:** every reveal event `{probe, concept, attempt#, hintsSeen, timestamp}`.
- **Visible:** each concept shows its reveal count on the graph map, as a small mark on the node, and in your progress view.
- **Self-limits** (Settings, your choice; all off by default):
  - Show answer only after *k* hints, with *k* = 0–5.
  - Daily reveal budget, *n* per day.
  - Lock reveals on mastered concepts, so reviews must be honest.
  - Any concept with ≥ 3 reveals is flagged and gets extra spaced review.

## 4. Content model

### 4.1 Concept graph

One directed acyclic graph runs from the roots (counting, addition, subtraction) to every MLS concept.

```ts
Concept {
  id: "rigid.compose-transforms"      // stable, kebab-case, namespaced by layer
  title: "Composing transforms"        // ≤ 4 words, shown on the map
  layer: "arith" | "algebra" | "geometry" | "trig" | "vectors" | "linalg" | "calculus"
       | "ode" | "groups" | "rigid" | "kinematics" | "jacobian" | "dynamics" | "stability"
       | "control" | "grasp" | "contact" | "constraints" | "nonholonomic" | "lie"
  prereqs: ConceptId[]                 // direct prerequisites only
  book: { chapter: number, section: string, pages: number[] }[]   // empty for pure foundations
  probes: ProbeId[]                    // 3–8 prediction tasks
  formula?: FormulaCard                // revealed after mastery
}
```

**Graph invariants** are enforced by tests in CI:
1. The graph is acyclic.
2. Every node reaches a root (`arith.add` or `arith.subtract`) by following prerequisites. Nothing floats.
3. Every content page of the book is covered: each page lists the concepts it uses or introduces (§4.4), and every listed concept exists.
4. Every concept has at least 3 probes, and every probe has a full hint ladder (H1–H4) and a tolerance.
5. Ids are unique and titles are unique.

### 4.2 Probes

```ts
Probe {
  id, concept
  pattern: QuestionPattern                 // fixes the prompt text + widget (§4.3)
  generate(seed): Instance                 // parameters: reproducible, varied, bounded difficulty
  truth(instance): Answer                  // computed by @crucible/math
  error(answer, prediction): number        // in the problem's geometry
  tolerance: number
  hints: [H1, H2, H3, H4]                  // visual overlays, functions of the instance
  misconceptions?: { test(pred, inst): boolean, hint: Hint, detour?: ConceptId }[]
  difficulty: 1..5
}
```

Probes are *generators*, so every attempt is a fresh instance and mastery cannot come from
memorizing one picture.

### 4.3 Question patterns (the whole prompt vocabulary)

| pattern | prompt | widget |
|---|---|---|
| place-point | "Where does the point land?" | drag point |
| place-vector | "Draw the result." | drag arrow tip |
| place-frame | "Where does the frame end up?" | drag + turn frame (2D/3D) |
| set-value | "How big is it?" | slider / number dial |
| sketch-curve | "Sketch what happens next." | freehand → fitted curve |
| pick-picture | "Which one is right?" | 2–4 picture cards |
| order-steps | "Put the steps in order." | drag tiles |
| mark-region | "Where is it possible?" | paint region |
| match-pairs | "Match each to its partner." | draw links |

New patterns are added only when a concept genuinely needs one, so the vocabulary stays small.

### 4.4 Extracting every concept from the book: method

The PDF stays local (gitignored, copyrighted). The repo holds only original concept names,
page references and our own visual designs. No book text is ever committed.

1. **Pass A, page sweep (top-down).**
   - Every page of the book (all 474 PDF pages) is read.
   - For each page we record the concepts it introduces or uses, with section and page numbers. Non-content pages (blank, index, bibliography) are recorded as such.
   - Output: `content/book/pages.json`, a page → concept-id list. A test checks that every page appears.
2. **Pass B, decomposition (bottom-up).**
   - Each book concept is broken into its direct prerequisites, recursively, until the chain reaches addition and subtraction.
   - Example chain: rigid-body transform ← rotation matrix ← matrix × vector ← dot product ← multiplication ← repeated addition ← addition.
3. **Pass C, merge and verify.**
   - Synonyms are de-duplicated. Each concept is checked to be atomic, meaning one prediction-sized idea.
   - Layers are assigned and the invariants in §4.1 are checked.
   - The graph is reviewed with you as a visual map before probes are written.
4. **Cross-check.** The old line-by-line atlas on `previous/older` is used *only* as a second checklist after the fresh pass, to catch anything missed.

## 5. Prediction widgets (`@crucible/widgets`)

Each widget has one job, and all share these behaviors:
- It snaps to sensible precision.
- It works with keyboard and mouse.
- It shows the **?** ghost until it is touched.
- It emits a typed prediction.

The widgets are: PointDrag, VectorDrag, FrameDrag2D, FrameOrbit3D (arcball rotate + translate gizmo), Slider/Dial, CurveSketch (with a smoothing fit), PictureChoice, TileOrder, RegionPaint and PairLinks.

## 6. Learning model (mastery that sticks)

- **Evidence:**
  - Recorded per probe attempt: correct without hints, correct after hints, or revealed.
  - Also recorded: error magnitude and time.
- **Mastery of a concept:**
  - Its probes must be correct, unaided, on fresh instances: at least 3 of its probes, at least 2 times each.
  - The successes must fall on 2 different days.
- **Unlocking:** a concept opens when all its prerequisites are mastered. Everyone starts at addition.
- **Retention:**
  - Each (concept × probe) is a card in **FSRS** (via `ts-fsrs`), the current best open spaced-repetition scheduler.
  - The rating depends on how you got it: unaided correct = Good, quick and precise = Easy, needed hints = Hard, revealed = Again.
  - Each session opens with the reviews that are due, mixed in with new material.
- **Decay propagation:** if a review fails, its dependents are scheduled for an early check. If a prerequisite slips, the system notices before you build on it.
- **Session shape:** about 20 minutes. Due reviews come first, then the next 1–3 frontier concepts, with interleaving.

## 7. Screens

1. **Desktop gate.**
   - Viewports narrower than 1100 px, or touch-only devices, get one screen: "Crucible needs a desktop or laptop."
   - There is no mobile layout.
2. **Map.** The concept graph as the home screen.
   - **Layout:** layered top-down, from Arithmetic up to Nonholonomic.
   - **Node states:** locked (faint), frontier (cardinal outline, pulsing), mastered (solid black), due for review (cardinal dot), revealed ≥ 3 times (gray flag).
   - **Navigation:** zoom by layer. Clicking a node opens its probes, and hovering it highlights its full prerequisite chain.
   - **Today:** one primary button, "Today's session".
3. **Probe stage**, the main screen.
   - **Top:** the prompt (≤ 8 words) and a progress strip.
   - **Center:** the stage (2D SVG or 3D WebGL).
   - **Bottom bar:** ⟲ Replay · Commit · Show answer, with a reveal count beside the button.
   - **Hints** appear on the stage itself, never as text.
4. **Progress.**
   - Mastery per layer and per book chapter.
   - The reviews forecast.
   - The reveal log, flagged concepts, and the self-limits settings.
5. **Formula shelf.** Every mastered concept's formula card, collected. This is the reward and the reference.

## 8. Visual design

The aesthetic is a classic engineering-school look:
- **Palette:** cardinal red `#A31F34`, silver gray `#8A8B8C`, light gray `#C2C0BF`, black and white.
- **Type:** Inter for UI, Inter Tight for headings, IBM Plex Mono for numbers and metadata.
- **Surfaces:** hairline rules and a strict grid.

Semantic colors on the stage are fixed for the whole course:

| color | meaning |
|---|---|
| black | given objects, the "before" |
| cardinal red | **your prediction** and the ? ghost |
| blue (desaturated) | the truth, as revealed |
| silver | the fixed world: grids, ground, base frame |
| x / y / z | red-orange / green / blue axes (muted) |
| amber | hints |

Emoji, where used, are thin black-and-white line glyphs.

We use the palette and typographic style only. There is no institution name, logo or
branding anywhere, and nothing implies an affiliation.

## 9. Architecture

**Single-page, static, client-only app, desktop-first.**
- No server, so it is robust, cheap and fast. Data lives locally in the browser (IndexedDB).
- Sync can be added later behind the storage interface without touching the rest.

```
crucible/                      pnpm workspace, TypeScript strict everywhere
├─ packages/
│  ├─ math/        @crucible/math     pure functions: arithmetic → linear algebra → SO(3)/SE(3),
│  │                                  exp/log, PoE, Jacobians, dynamics, ODE integrators.
│  │                                  Zero deps. Unit + property tests (fast-check).
│  ├─ content/     @crucible/content  concept graph, probes, hint ladders, book page map.
│  │                                  Validated by zod schemas + graph-invariant tests.
│  ├─ engine/      @crucible/engine   the loop: probe runtime, judging, hint selection,
│  │                                  misconception routing, mastery, FSRS scheduling,
│  │                                  session planner. Pure TS, UI-agnostic, fully tested.
│  ├─ widgets/     @crucible/widgets  prediction widgets (React + SVG; three.js for 3D).
│  └─ store/       @crucible/store    Dexie (IndexedDB): append-only attempt log + derived
│                                     state, versioned migrations; export/import JSON.
└─ apps/
   └─ web/                            React 19 + Vite app: desktop gate, map, stage,
                                      progress, settings. Code-split by layer/chapter.
```

| concern | choice | why |
|---|---|---|
| language | TypeScript 7 (strict) | types across content, engine and UI catch whole classes of bugs |
| UI | React 19 + Vite 8 | most widely supported, stable, fast builds, code splitting |
| 2D stage | SVG via React | crisp, precise hit-testing, easy to animate, accessible |
| 3D stage | three.js + react-three-fiber + drei | the standard for WebGL; orbit/gizmo widgets built in |
| state | Zustand | small, predictable, no boilerplate |
| storage | Dexie over IndexedDB | robust, transactional, schema-versioned |
| scheduling | ts-fsrs | proven spaced-repetition algorithm, maintained |
| validation | zod | content schemas checked at build/test time |
| tests | Vitest + fast-check + Playwright | unit, property-based math, end-to-end + visual regression |
| quality | ESLint, Prettier, CI on every push | the main branch is always green |
| hosting | GitHub Pages (static) | free, CDN, zero ops |

**Data model in IndexedDB:**
- **`attempts`:** append-only `{id, probe, concept, seed, prediction, error, correct, hintsSeen[], revealed, ms, at}`.
- **`cards`:** FSRS state per (concept, probe).
- **`mastery`:** derived per concept, rebuildable from `attempts`.
- **`settings`:** self-limits, theme.
- **Export and import:** one JSON file, so progress is never trapped.

**Performance:**
- The graph layout is precomputed at build time.
- Probe modules load lazily per layer.
- 3D is used only where the concept is 3D.
- Target: 60 fps on the stage, under 2 s to first map paint.

## 10. Roadmap

| milestone | delivers | done when |
|---|---|---|
| **M0 · Graph for Ch 2–4** | pass A on Ch 2–4 pages + pass B/C down to addition; reviewed with you as a visual map | invariants green; you sign off the map |
| **M1 · Platform** | repo scaffold, math core, engine loop, store, 4 core widgets, desktop gate, theme | tests + e2e green |
| **M2 · Vertical slice** | addition → … → composing rigid transforms (base → tool → object), fully playable | a full chain playable end to end, hints + reveal log working |
| **M3 · Chapter 2** | all of rigid-body motion: rotations, exp coords, SE(3), twists, screws, velocities, wrenches | every Ch 2 concept mastered-able |
| **M4 · Chapter 3** | forward/inverse kinematics, Paden–Kahan, Jacobians, singularities, redundant & parallel | same |
| **M5 · Chapter 4** | Lagrangian dynamics, Lyapunov stability, computed torque, PD, constrained control | same |
| **M6 · Ch 1, 5–9, App. A–B** | page sweep of the rest + grasping, contact, constraints, nonholonomic, Lie groups | whole book covered; page-coverage test over all pages |

## 11. Open questions

1. **What "restricted" means for Show answer.** §3.2 proposes self-limits that are all off by default. Confirm or adjust.
2. **Review of the concept map at M0.** Review in the app (an interactive graph), or also as a document?
3. **Mastery threshold.** Is "3 probes × 2 unaided successes on 2 different days" right, or should it be stricter?
