# Crucible: design

**Goal.** Starting from addition, a learner can master every concept in *A Mathematical
Introduction to Robotic Manipulation* (Murray, Li, Sastry, 1994; "MLS"). They do it by
**predicting**, not reading. A high-school student should be able to walk the whole path.

**Status.** Design v2: book-first. The whole book is mapped and probed; the app opens on the book's
chapters, and a learner can start anywhere in a chapter (§6.1, §7).

---

## 1. Principles

1. **Predict before you see.** Every step asks you to commit a prediction first, made with your hands on a graph. Only then does the truth appear.
2. **Graphs, not paragraphs.** All understanding happens in interactive graphics, and text is a label, never a lesson.
3. **No ambiguity.** At every moment exactly one thing is asked: the prompt names it and the stage highlights it.
4. **First principles, no gaps.** Every concept traces back through prerequisites to addition and subtraction, and a test proves it.
5. **Real math.** Every truth shown is computed by a tested math core, never hand-drawn.
6. **Never forget.** A concept is *learned* after unaided correct predictions on fresh cases, *mastered* when they hold on a second day, and kept alive by spaced review.
7. **Answers are allowed, never the habit.** "Show answer" always exists. Every use is logged, shown back to you, and can be limited by you.

## 2. Text policy

| allowed | limit | example |
|---|---|---|
| prompt (the one question on screen) | ≤ 8 words | "Where does the dot land?" |
| labels (axes, frames, buttons) | ≤ 3 words | "Base frame", "Commit", "Hint" |
| math symbols and numbers | as needed | θ, ω, g_st, 0.5, R ∈ SO(3) |
| the idea (concept gist, 1–2 sentences in our own words) | only after the answer (correct or shown), on the Shelf, and in the concept's side panel | "Undoing the adjoint is the adjoint of the inverse pose …" |
| a chapter's goal, a section's name | one line (≤ 80 chars), names ≤ 28 chars, our own words (`content/meta/chapters.json`) | "Find where an arm's tool is, and how fast it moves." |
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
- **Self-limits** (Settings, your choice):
  - Show answer only after *k* hints, with *k* = 0–4 (default 0).
  - Daily reveal budget, *n* per day (default none).
  - Lock reveals during reviews, so reviews must be honest (default off).
  - Press and hold to reveal (default on), so a reveal is never an accidental click.
  - Any concept with ≥ 3 reveals is flagged; a reveal rates the card *Again*, so it comes back soon.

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
4. Every concept has at least 2 probes (3 where its entry sketches 3), and every probe has a full hint ladder (H1–H4) and a tolerance.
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
- **Two levels per concept** (`packages/engine/src/learner.ts`):
  - **Learned:** each of min(3, number of probes) probes solved unaided once, on a fresh instance.
    A solve straight after a hinted, wrong or shown try at the same probe only counts after a cooldown (3 other tasks, or an hour).
  - **Mastered:** each of those solved unaided on 2 different days.
  - **Slipping:** a probe once solved is failed or shown again. The concept drops back to learned until that probe is solved again.
  - Until a concept is mastered, a probe short of its second day (or slipping) is due again the day after its last try, whatever its card says.
  - **Soon:** a concept whose probes are not written yet. It never blocks the path and is never served.
- **Unlocking:** a concept opens (becomes *frontier*) when all its prerequisites are learned (or known, §6.1). A learner who starts from 1 + 1 starts at addition.
- **Order of new material:** book order. A concept comes up at the earliest book page that needs it,
  deepest prerequisites first, so the path walks the book from page 1 while always standing on addition.
- **Retention:**
  - Each (concept × probe) is a card in **FSRS** (via `ts-fsrs`), the current best open spaced-repetition scheduler.
  - The rating depends on how you got it: unaided in under 8 s = Easy, unaided = Good, needed hints or a second try = Hard, revealed or wrong = Again.
  - Each session opens with the reviews that are due (`dueReviews`: due cards of learned or mastered concepts, the same count Home shows).
  - A due card of a concept with a probe never tried brings that probe instead, so reviews rotate through every probe.
- **Decay propagation:** if a review fails, one card of each direct dependent comes due at once, for an early check (unless that dependent was checked in the last day). If a prerequisite slips, the system notices before you build on it.
- **Session shape:** a queue you can stop at any time, with a soft goal of 20 tasks. At the goal (or on *End session*) a recap shows the ideas learned this session, reviews done, answers shown and tomorrow's reviews; *Keep going* sets the next goal 20 tasks on, back on the task left open (its tries and hints kept). Leaving a task partway (exit, end of day, another page, closing the tab) records its wrong tries and hints as an unsolved attempt, so a later solve of it is not counted as first-try. When nothing is due yet, Home and the session say when the next review is ready.
  *Practise* on one concept (from the Map or the Shelf) opens with a short run on its probes (each twice, 2–8 tasks: unsolved first, then in rotation), then the planner takes over. A locked concept is never practised by URL: it shows what it needs and where to start.
  After the opening reviews, reviews are interleaved with new learning in book order: one every 3 new tasks while fewer than 5 are due, every 2 up to 9, every task up to 19, and from 20 due new material pauses until the backlog is down.
  The probe just tried never comes straight back.
- **Warm-up (H5):** the detour goes to the weakest prerequisite (slipping, then learned, then mastered), the first listed on a tie.
- **Days** are the learner's local calendar days (`dayOf`), so "a second day" means after their own midnight.

### 6.1 Starting anywhere

Most readers of MLS already know much of what lies beneath a chapter, so a learner can start anywhere.

- **Chapters.** A chapter *owns* the concepts that cite it (their book references); its *closure* is those plus
  everything beneath them, down to addition (`apps/web/src/chapters.ts`).
- **Start here.** Starting at a concept (or at a station, or at a page of the book) takes everything beneath it
  as **known** (`assumed`), and nothing else. The start itself is still to learn.
- **Known** is its own status: passable for unlocking like learned, but never served as new material, never
  counted as learned or mastered, never on the Shelf, and without review cards. Solving it for real makes it
  learned. Known is self-declared: there is no placement test. The H5 warm-up still detours into a known
  prerequisite when the learner is stuck, and "Not yet" on any concept makes it to-learn again.
- **The route scopes the planner.** New material then comes only from that chapter, in this order: the start,
  then what is built on it in the chapter (with whatever else that needs), then the rest of the chapter, each
  in book order computed over just those concepts (`book/scope.ts`). Without a scope, a jump would unlock side
  branches that the global book order serves first. Reviews are never scoped.
- **Undo.** Every jump is logged with exactly what it took as known, so the last one can be undone.
- Known concepts, the active route and the jump log live in `meta` (part of every backup).

## 7. Screens

1. **Desktop gate.**
   - Viewports narrower than 1100 px, or touch-only devices, get one screen: "Crucible needs a desktop or laptop."
   - There is no mobile layout.
2. **The Book** (home). Every chapter (1–9, App. A–B) as a card: pages, a one-line goal, progress
   (known / learned / mastered of its own ideas) and how many ideas it rests on. *Continue* where you left off,
   and **"I'm on page N"**, which opens that page's chapter with the page's ideas picked out.
   Nav: **Book · Learn · You** (You = Shelf, Progress, Settings, Atlas).
3. **Chapter route** (`#/book/<ch>[/<concept> | st:<station> | p<page>]`). The chapter's closure as ~20
   **stations** on one vertical line, from 1 + 1 down to the chapter: foundation subjects (arithmetic … groups),
   then the earlier chapters it builds on, then its own sections. Stations are a grouping for the eye: the few
   prerequisite links that point to a later station show as "also needs". Open a station to see its ideas
   (status-coloured); pick one to see its side panel with **Start here** (and how many ideas that skips),
   *Practise*, *I know this* / *Not yet*, its book pages, what it needs and what it leads to. Picking an idea
   rings its prerequisites; *you are here* marks the next idea of the active route.
4. **Atlas** (was the Map): all 1,126 concepts as one layered graph, kept for overview.
   - **Layout:** layered bottom-up by subject (computed in the browser), from Arithmetic up to Lie groups.
   - **Node states:** locked (faint), frontier (cardinal outline), learned (grey), mastered (cardinal fill), known (dashed), revealed ≥ 3 times (flag).
5. **Probe stage**, the main screen.
   - **Above:** the chapter being worked through and how much is left (a link back to its route), and *Step back*
     to practise what the current idea needs.
   - **Top:** the prompt (≤ 8 words) and a progress strip.
   - **Center:** the stage (2D SVG or 3D WebGL).
   - **Bottom bar:** ⟲ Replay · Commit · Show answer, with a reveal count beside the button.
   - **Hints** appear on the stage itself, never as text.
6. **Progress.**
   - Mastery per book chapter and per subject.
   - The reviews forecast.
   - The reveal log, flagged concepts, and the self-limits settings.
7. **Shelf.** Every learned concept's idea, grouped by book chapter (foundations first) and searchable, with links to the map and to practice. This is the reward and the learner's own reference: nothing outside Crucible is needed.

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
│  ├─ content/     @crucible/content  concept graph + book page map (every page → concepts).
│  │                                  Validated by zod schemas + graph-invariant tests.
│  ├─ engine/      @crucible/engine   probe/scene/widget types, judging, attempt runner
│  │                                  (hint ladder, reveal), learner model, FSRS, planner.
│  │                                  Pure TS, UI-agnostic, fully tested.
│  └─ probes/      @crucible/probes   every probe, one file per batch under src/layers/,
│                                     plus the authoring kit and the quality gate
│                                     (docs/PROBES.md).
└─ apps/
   └─ web/                            React 19 + Vite app: desktop gate, home, session,
                                      2D (SVG) and 3D (three.js) stages, DOM widgets,
                                      map, progress, settings. Dexie store in src/store/.
```

| concern | choice | why |
|---|---|---|
| language | TypeScript 5.9 (strict) | types across content, engine and UI catch whole classes of bugs |
| UI | React 19 + Vite 8 | most widely supported, stable, fast builds, code splitting |
| 2D stage | SVG via React | crisp, precise hit-testing, easy to animate, accessible |
| 3D stage | three.js + react-three-fiber + drei | the standard for WebGL; orbit/gizmo widgets built in |
| state | a small `useSyncExternalStore` store | no dependency, predictable |
| storage | Dexie over IndexedDB | robust, transactional, schema-versioned |
| scheduling | ts-fsrs | proven spaced-repetition algorithm, maintained |
| validation | zod | content schemas checked at build/test time |
| tests | Vitest + fast-check + Playwright | unit, property-based math, the probe quality gate, end-to-end |
| quality | ESLint, Prettier, CI on every push | the main branch is always green |
| hosting | GitHub Pages (static) | free, CDN, zero ops |

**Data model in IndexedDB:**
- **`attempts`:** append-only `{id, probe, concept, seed, prediction, error, correct, hintsSeen[], revealed, ms, at}`.
- **`cards`:** FSRS state per probe.
- **`meta`:** settings (self-limits) and onboarding state.
- Learned/mastered status is derived from `attempts`, never stored.
- **Export and import:** one JSON file, so progress is never trapped.

**Performance:**
- The Atlas layout is computed in the browser on first open; chapter routes are built once per chapter.
- The 3D stage (three.js) loads only when a 3D probe is on screen.
- 3D is used only where the concept is 3D.
- Target: 60 fps on the stage, under 2 s to first map paint.

## 10. Roadmap

| milestone | delivers | state |
|---|---|---|
| **M0 · Graph** | every book page mapped to concepts; every concept reaches addition | ✅ all 474 pages |
| **M1 · Platform** | math core, engine loop, store, all widgets (2D + 3D), desktop gate, theme, home, session, map, progress, settings | ✅ |
| **M2 · Probes** | ≥ 2 probes per concept (3 where sketched), each passing the quality gate | ✅ 3,131 probes |
| **M3 · Whole book** | page-coverage test over all pages; automated play-through of every probe right and wrong in the browser | ✅ |
| **M4 · Book-first** | chapters as routes, start anywhere, "I'm on page N", chapter-scoped planner | ✅ |
| **M5 · Reach** | fast first load (probes loaded per subject), shareable deep links, pilot with real readers | next |

## 11. Open questions

1. **Mastery threshold.** Learned = each probe once unaided; mastered = again on a second day. Stricter (e.g. three days) is a one-line change in `learner.ts` if retention data says so.
2. **Shelf.** Built: the idea appears under the prompt after each answer and collects on the Shelf once a concept is learned.
