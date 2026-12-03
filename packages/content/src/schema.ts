// The content contract: concepts (nodes), the prerequisite graph (edges), and the
// book page map. Everything the learner meets is validated against this.
import { z } from 'zod';

// Layers run bottom → top. A concept's prerequisites may sit in its own layer or any layer below it.
export const LAYERS = [
  'arith', 'algebra', 'geometry', 'trig', 'vectors', 'linalg', 'calculus', 'ode', 'physics',
  'groups', 'rigid', 'kinematics', 'jacobian', 'dynamics', 'stability', 'control',
  'grasp', 'contact', 'constraints', 'nonholonomic', 'lie',
] as const;
export type Layer = (typeof LAYERS)[number];

export const LAYER_TITLES: Record<Layer, string> = {
  arith: 'Arithmetic', algebra: 'Algebra', geometry: 'Geometry', trig: 'Trigonometry',
  vectors: 'Vectors', linalg: 'Linear algebra', calculus: 'Calculus', ode: 'Differential equations',
  physics: 'Mechanics', groups: 'Groups', rigid: 'Rigid motion', kinematics: 'Kinematics',
  jacobian: 'Jacobians', dynamics: 'Dynamics', stability: 'Stability', control: 'Control',
  grasp: 'Grasping', contact: 'Contact', constraints: 'Constraints', nonholonomic: 'Nonholonomy', lie: 'Lie groups',
};

/** The only concepts with no prerequisites. Everything must reach one of these. */
export const ROOTS = ['arith.add', 'arith.subtract'] as const;

const ID = /^[a-z]+\.[a-z0-9]+(-[a-z0-9]+)*$/;

export const BookRef = z.object({
  ch: z.number().int().min(1).max(9).or(z.enum(['A', 'B'])),
  sec: z.string().min(1),                 // e.g. "2.2.1", "2.8 Ex 5"
  pages: z.array(z.number().int().min(1).max(456)).min(1), // printed book page numbers
});

export const Concept = z.object({
  id: z.string().regex(ID, 'id must look like layer.kebab-name'),
  title: z.string().min(2).max(40),
  layer: z.enum(LAYERS),
  prereqs: z.array(z.string().regex(ID)),
  book: z.array(BookRef).default([]),
  /** What is learned, for authors only (never shown to learners). One sentence. */
  gist: z.string().min(10).max(300),
  /** Prediction-task sketches: proof that the idea can be learned by predicting on a graph. */
  probes: z.array(z.string().min(10).max(300)).min(1),
});
export type Concept = z.infer<typeof Concept>;

export const LayerFile = z.object({ concepts: z.array(Concept) });

export const PageKind = z.enum(['content', 'exercises', 'summary', 'references', 'blank', 'front', 'index']);
export const Page = z.object({
  pdf: z.number().int().min(1).max(474),
  book: z.number().int().min(1).max(456).nullable(),
  ch: z.number().int().min(0).max(9).or(z.enum(['A', 'B'])),
  sec: z.string(),
  kind: PageKind,
  /** Every concept this page introduces or relies on. */
  concepts: z.array(z.string().regex(ID)),
});
export type Page = z.infer<typeof Page>;
/** One file per chapter; `range` is the PDF page span it must cover completely. */
export const PageFile = z.object({ range: z.tuple([z.number().int(), z.number().int()]), pages: z.array(Page) });
