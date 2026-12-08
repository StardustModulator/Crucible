# Writing probes

A **probe** is one kind of prediction task for one concept. The learner sees a picture,
moves the **?** to where they think the answer is, presses **Check**, and gets visual
hints until they get it right. Every concept in the book needs at least **2** probes,
and 3 when its concept entry sketches 3.

> The goal: any high-school student can master the whole book with this. Every probe
> must be predictable from the concepts beneath it, unambiguous, and visual.

## Rules (enforced by `packages/probes/test/probes.test.ts`)

| Rule | Why |
|---|---|
| A probe may add `live(i, p)`: elements that follow the learner's current answer while predicting (before the first touch, the widget's start value) (the arm turns as the angle is dragged; the 3D picture updates with a slider). Never role 'truth'. |  |
| Prompt ≤ 8 words, math free (a probe may add `promptFor(i)` to vary it per instance, e.g. fewest/most; `prompt` stays the listing text). Each `text`/`label` (scene, hints, reveal, cards, tiles) ≤ 3 words; a wrong-answer note ≤ 5. Math (`7 + 2 = 9`, `θ`, `Rᵀ`, `R_ab`, `e^(ξ̂θ)`) is free. `_`/`^` render as sub/superscripts (`_{a b}` for groups; an unbraced `_` stops at modifier letters, so `J_hᵀ` works; groups may nest one level, e.g. `Ad_((g1 g2)⁻¹)`, `e^(ε(A+B))`; write `L_{M}³` to keep ³ outside the subscript; `F_*` subscripts the star; an unbraced digit subscript takes digits only, so `q_1u_2` works; a nested `_x`/`^x` inside a group becomes Unicode ₓ/ˣ characters, e.g. `Ad_{g_1}`). | No paragraphs. The picture teaches. |
| `truth` is reachable with the widget and judged right. A clearly wrong answer is judged wrong. | No ambiguity, no unfair tolerance. |
| The untouched widget is almost never already right (≤ 3 of 30 seeds). | Pressing Check without thinking must fail. |
| 4 hint levels, each non-empty with at least one `role: 'hint'` element. | The hint ladder never runs dry. |
| `reveal` has a `role: 'truth'` element. | Show answer always shows something. |
| `generate` is deterministic in the seed; every number in the scene is finite. | Reproducible, no blank stages. |
| id is `<concept-id>/<kebab-name>`; concept exists in the graph. | Registry and planner. |

Run the gate for your layer while you work:

```sh
PROBES=rigid npx vitest run packages/probes        # just ids starting with "rigid"
npx tsc -p packages/probes/tsconfig.json            # types
```

## Anatomy

```ts
import { defineProbe, lineScene, ring, nudge, bracket, hops, truthPoint } from '../kit.ts';

export const probes = [
  defineProbe<{ a: number; b: number }, number>({
    id: 'arith.add/hop', concept: 'arith.add', pattern: 'place-point',
    prompt: 'Where does the hop land?', difficulty: 1,
    generate: (r) => ({ a: r.int(1, 9), b: r.int(2, 9) }),        // seeded: r.int, r.uniform, r.pick, r.sign, r.shuffle
    scene: ({ a, b }) => lineScene(0, 20, …),                       // WHAT is shown (t ∈ [0,1] if `cause` animates)
    widget: ({ a }) => ({ k: 'value', min: 0, max: 20, step: 1, start: a, display: 'numberline' }),
    truth: ({ a, b }) => a + b,
    reveal: ({ a, b }) => [truthPoint([a + b, 0], String(a + b))],
    hints: ({ a, b }) => [ [H1 focus], [H2 direction], [H3 bracket], [H4 sub-step] ],
    misconceptions: [{ test: (p, i) => p === i.a - i.b, hint: (i) => [note(…, '+ goes right')] }],
  }),
];
```

### The hint ladder (cumulative — later levels add to earlier ones)
1. **H1 focus** — ring the thing that matters (`ring`, `ring3`; `box` around text or a formula).
2. **H2 direction** — which way / which sign / which axis (`nudge`, `nudge3`, a short `note`).
3. **H3 bracket** — narrow the answer (`bracket` on a line, a shaded region, "between 7 and 9").
4. **H4 sub-step** — show the first step of the work (unit hops, the intermediate frame, the partial product).
   After H4 the learner gets a warm-up detour to a prerequisite automatically.

Hints **never** state the answer outright. H4 may get very close.

### Misconceptions
Add a `misconceptions` entry for each common wrong answer you can recognise (sign flip, wrong
order of composition, body vs spatial frame, transposed matrix, degrees vs radians …). Its hint is
shown first and is targeted at that exact mistake.

## Picking a widget

| Widget | Use for | Notes |
|---|---|---|
| `value` `display:'numberline'` | a number that lives on a line in the scene | handle sits on y = 0 of the scene |
| `value` `display:'slider'` | a magnitude (length, area, det, torque, eigenvalue) | set `step`; `tolerance` if continuous |
| `point` / `vector` | 2D positions, arrows, results of maps | `snap` 0.1 or 0.5; truth inside the view. `point` with `through: anchor` draws the whole line from the anchor through the dragged point: use it to aim a line, axis or contact normal (judge the direction with a custom `judge`). |
| `frame` | a planar pose (x, y, θ) | origin handle + rotate handle |
| `angle` | an angle at a centre | radians; default tolerance 8° |
| `point3` | a 3D point | drag arrows, snaps 0.05 |
| `frame3` | a 3D pose | buttons turn ±15° about fixed x/y/z; arrows translate. **Truth rotations must be reachable**: products of fixed-axis turns that are multiples of 15° |
| `count` | small integers (0–20) | ± stepper |
| `choice` | pick one of 2–4 *pictures* | each option is a small scene; use when the answer is a shape/behaviour. `tall: true` gives taller cards for tall pictures (arm poses, polygons with cones) |
| `pick` | pick **every** picture that fits (2–8 cards) | truth = sorted indices, at least one; judged exact |
| `order` | order 3–5 steps or quantities | tiles ≤ 3 words/symbols; truth = tile indices in correct order |
| `interval` | where something is true on a line | two handles |
| `sketch` | the shape of a curve over time | 20–40 samples; judged by RMS (12% of y-span) |

Prefer seeing over computing: predict where a frame lands, how a curve bends, which way a torque
spins — then use `set-value` for the number once the picture is understood.

## Scenes

- 2D: `scene2(view, …els)`, `lineScene(from, to, …)`, `gridScene(r, …)`. World units, y up.
  `{ k: 'grid', labels: 2 }` numbers every 2nd grid line on the axes. `field` takes `scale` (arrow length
  per unit speed, so speed shows), `region` (draw arrows only inside [x0, y0, x1, y1]) and `ticks: true`
  (short headless slope marks, direction only). A closed `polyline` takes `holes` (cut-outs: an annulus,
  the outside of a level set); `circle` and `arc` take `width`.
  Elements: grid, numberline, point, dots, segment, arrow, polyline (closed/fill), circle, arc, frame,
  body (shape in its own pose), arm (planar robot; `base: false` for part of a chain), curve `f(x)`, param `f(s)`, field, bar, interval,
  text, matrix. See `packages/engine/src/scene.ts`.
- 3D: `scene3([...els], { distance, target, yaw, pitch })`, z up; yaw/pitch in radians; `point3.size` is in world units. floor, point3, segment3, arrow3,
  path3, frame3 (4×4), box3, axis3, plane3, sphere3, arm3, text3 (`size` px, default 13; spaces are kept, so you can lay out a row of matrix entries). `arm3` honours `opacity` (ghost arms); `path3`/`axis3` take `width` (px); `axis3` is dashed unless `solid: true`; `sphere3` defaults to opacity 0.2, so pass `opacity: 1` for a solid ball.
- Roles carry meaning everywhere: `given` black · `fixed` silver · `accent` violet (highlighted given things — forces, rates; never the learner's red) · `hint` amber ·
  `truth` blue · `x`/`y`/`z` axis colours. Never use `truth` before the reveal.
- Math helpers: `@crucible/math` (vectors, matrices, `expSO3`, `expTwist`, `adjoint`, `poe`,
  `spatialJacobian`, `twoLinkM`, `simulate`, …). Use them for truths so they are right.

## Content

- Follow the concept's `gist` and `probes` sketches in `packages/content/graph/*.json`.
- Use the concept's prerequisites, not later ideas. A probe for "Rotation matrix" can use frames
  and vectors, not twists.
- Never copy sentences from the book. Never mention any university, school or course.

## Checking it by eye

Start a dev server on your own port and open a probe at a fixed seed:

```sh
cd apps/web && npx vite --port 52xx --strictPort &
# http://localhost:52xx/#/probe/<concept-id>/<name>/<seed>
```

In dev builds `window.__probe` exposes `{ truth, widget, set(value), phase }` for scripted checks.
