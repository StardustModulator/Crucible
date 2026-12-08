// Load the concept graph + page map and check every invariant from docs/DESIGN.md §4.1.
import { readFileSync, readdirSync, existsSync } from 'node:fs';
import { LAYERS, ROOTS, LayerFile, PageFile, type Concept, type Page } from './schema.ts';

const here = new URL('..', import.meta.url);

export interface Loaded { concepts: Concept[]; byId: Map<string, Concept>; pages: Page[]; files: string[]; ranges: [number, number][] }

export function load(): Loaded {
  const dir = new URL('graph/', here);
  const files = readdirSync(dir).filter((f) => f.endsWith('.json')).sort();
  const concepts: Concept[] = [];
  for (const f of files) concepts.push(...LayerFile.parse(JSON.parse(readFileSync(new URL(f, dir), 'utf8'))).concepts);
  const byId = new Map(concepts.map((c) => [c.id, c]));
  const pages: Page[] = [], ranges: [number, number][] = [];
  const bookDir = new URL('book/', here);
  if (existsSync(bookDir)) for (const f of readdirSync(bookDir).filter((x) => x.endsWith('.json')).sort()) {
    const pf = PageFile.parse(JSON.parse(readFileSync(new URL(f, bookDir), 'utf8')));
    pages.push(...pf.pages); ranges.push(pf.range);
  }
  return { concepts, byId, pages, files, ranges };
}

export interface Report { errors: string[]; warnings: string[]; stats: Record<string, number> }

export function check(g: Loaded, { pdfRange }: { pdfRange?: [number, number] } = {}): Report {
  const errors: string[] = [], warnings: string[] = [];
  const { concepts, byId } = g;
  const layerIndex = new Map(LAYERS.map((l, i) => [l, i]));

  // 1. unique ids & titles, id prefix matches layer
  const seen = new Set<string>(), titles = new Map<string, string>();
  for (const c of concepts) {
    if (seen.has(c.id)) errors.push(`duplicate id ${c.id}`);
    seen.add(c.id);
    const t = c.title.toLowerCase();
    if (titles.has(t)) errors.push(`duplicate title "${c.title}" (${c.id}, ${titles.get(t)})`);
    titles.set(t, c.id);
    if (!c.id.startsWith(c.layer + '.')) errors.push(`${c.id}: id must start with its layer "${c.layer}."`);
  }
  // 2. prerequisites exist, roots are the only parentless nodes, no upward edges
  for (const c of concepts) {
    const isRoot = (ROOTS as readonly string[]).includes(c.id);
    if (isRoot && c.prereqs.length) errors.push(`${c.id}: roots have no prerequisites`);
    if (!isRoot && !c.prereqs.length) errors.push(`${c.id}: needs at least one prerequisite (only ${ROOTS.join(', ')} are roots)`);
    for (const p of c.prereqs) {
      const pc = byId.get(p);
      if (!pc) { errors.push(`${c.id}: unknown prerequisite ${p}`); continue; }
      if (p === c.id) errors.push(`${c.id}: lists itself`);
      if (layerIndex.get(pc.layer)! > layerIndex.get(c.layer)!) errors.push(`${c.id} (${c.layer}) depends on higher layer ${p} (${pc.layer})`);
    }
    if (new Set(c.prereqs).size !== c.prereqs.length) errors.push(`${c.id}: repeated prerequisite`);
  }
  for (const r of ROOTS) if (!byId.has(r)) errors.push(`missing root ${r}`);
  // 3. acyclic (DFS with colors)
  const color = new Map<string, 0 | 1 | 2>();
  const stack: string[] = [];
  const visit = (id: string): void => {
    const st = color.get(id) ?? 0;
    if (st === 2) return;
    if (st === 1) { errors.push(`cycle: ${[...stack.slice(stack.indexOf(id)), id].join(' → ')}`); return; }
    color.set(id, 1); stack.push(id);
    for (const p of byId.get(id)?.prereqs ?? []) if (byId.has(p)) visit(p);
    stack.pop(); color.set(id, 2);
  };
  for (const c of concepts) visit(c.id);
  // 4. everything reaches a root
  const reaches = new Map<string, boolean>();
  const reach = (id: string, guard = new Set<string>()): boolean => {
    if (reaches.has(id)) return reaches.get(id)!;
    if ((ROOTS as readonly string[]).includes(id)) return true;
    if (guard.has(id)) return false;
    guard.add(id);
    const r = (byId.get(id)?.prereqs ?? []).some((p) => reach(p, guard));
    reaches.set(id, r);
    return r;
  };
  for (const c of concepts) if (!reach(c.id)) errors.push(`${c.id}: does not reach addition/subtraction`);
  // 5. page map: every page in range present once, every concept on a page exists, book refs agree
  const pdfs = new Map<number, number>();
  for (const p of g.pages) {
    pdfs.set(p.pdf, (pdfs.get(p.pdf) ?? 0) + 1);
    if (p.book !== null && p.book !== p.pdf - 18) errors.push(`page pdf ${p.pdf}: book page should be ${p.pdf - 18}`);
    if (p.kind === 'content' && !p.concepts.length) errors.push(`page ${p.book ?? 'pdf ' + p.pdf}: content page lists no concepts`);
    for (const id of p.concepts) if (!byId.has(id)) errors.push(`page ${p.book ?? 'pdf ' + p.pdf}: unknown concept ${id}`);
  }
  for (const [pdf, n] of pdfs) if (n > 1) errors.push(`pdf page ${pdf} listed ${n} times`);
  for (const [a, b] of [...g.ranges, ...(pdfRange ? [pdfRange] : [])])
    for (let p = a; p <= b; p++) if (!pdfs.has(p)) errors.push(`pdf page ${p} (book ${p - 18}) is not in the page map`);
  // 6. book concepts: every concept with a book ref appears on one of those pages
  const onPage = new Map<string, Set<number>>();
  for (const p of g.pages) for (const id of p.concepts) if (p.book) (onPage.get(id) ?? onPage.set(id, new Set()).get(id)!).add(p.book);
  for (const c of concepts) for (const r of c.book) if (!r.pages.some((n) => onPage.get(c.id)?.has(n))) warnings.push(`${c.id}: cites book p${r.pages.join(',')} but no page-map entry lists it there`);
  // 7. titles show above every probe: a numeric tuple or a verdict word in a title can give an answer away
  for (const c of concepts) {
    if (/\(\s*\d+\s*,/.test(c.title)) warnings.push(`${c.id}: title "${c.title}" shows a number tuple (probes may ask for it)`);
    if (/\b(fails?|suffices?|vanish(es)?)\b/i.test(c.title)) warnings.push(`${c.id}: title "${c.title}" states a verdict (probes may ask for it)`);
  }

  // depth = longest prerequisite chain from a root
  const depth = new Map<string, number>();
  const d = (id: string): number => {
    if (depth.has(id)) return depth.get(id)!;
    depth.set(id, 0);
    const v = Math.max(0, ...(byId.get(id)?.prereqs ?? []).filter((p) => byId.has(p)).map((p) => d(p) + 1));
    depth.set(id, v);
    return v;
  };
  concepts.forEach((c) => d(c.id));
  return {
    errors, warnings,
    stats: {
      concepts: concepts.length, edges: concepts.reduce((s, c) => s + c.prereqs.length, 0),
      bookConcepts: concepts.filter((c) => c.book.length).length, pages: g.pages.length,
      maxDepth: Math.max(0, ...depth.values()),
    },
  };
}

export function depths(g: Loaded): Map<string, number> {
  const depth = new Map<string, number>();
  const d = (id: string): number => {
    if (depth.has(id)) return depth.get(id)!;
    depth.set(id, 0);
    const v = Math.max(0, ...(g.byId.get(id)?.prereqs ?? []).filter((p) => g.byId.has(p)).map((p) => d(p) + 1));
    depth.set(id, v);
    return v;
  };
  g.concepts.forEach((c) => d(c.id));
  return depth;
}
