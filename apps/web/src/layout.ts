// Layered layout for the concept map: layers are horizontal bands (arithmetic at the bottom),
// rows inside a band follow prerequisite depth, and each node sits under the average
// position of its prerequisites (barycenter) so edges stay short.
import { concepts, depth, usedLayers, byId } from './data.ts';

export const NODE_W = 168, NODE_H = 30, COL_W = 184, ROW_H = 64, BAND_GAP = 56, MAX_PER_ROW = 14;

export interface NodePos { id: string; x: number; y: number }
export interface Band { layer: string; top: number; bottom: number }
export interface Layout { nodes: Map<string, NodePos>; bands: Band[]; width: number; height: number; minX: number }

export function computeLayout(): Layout {
  const nodes = new Map<string, NodePos>();
  const bands: Band[] = [];
  let y = 0; // grows upward as negative numbers; flipped at the end
  for (const layer of usedLayers) {
    const members = concepts.filter((c) => c.layer === layer);
    const depths = [...new Set(members.map((c) => depth.get(c.id) ?? 0))].sort((a, b) => a - b);
    const bandBottom = y;
    for (const dd of depths) {
      const atDepth = members.filter((c) => (depth.get(c.id) ?? 0) === dd);
      // barycenter of already-placed prerequisites
      const bary = (id: string) => {
        const xs = (byId.get(id)?.prereqs ?? []).map((p) => nodes.get(p)?.x).filter((v): v is number => v !== undefined);
        return xs.length ? xs.reduce((a, b) => a + b, 0) / xs.length : 0;
      };
      const sorted = atDepth.map((c) => ({ id: c.id, b: bary(c.id) })).sort((a, b) => a.b - b.b);
      for (let i = 0; i < sorted.length; i += MAX_PER_ROW) {
        const row = sorted.slice(i, i + MAX_PER_ROW);
        const center = row.reduce((s, r) => s + r.b, 0) / row.length;
        row.forEach((r, k) => nodes.set(r.id, { id: r.id, x: center * 0.35 + (k - (row.length - 1) / 2) * COL_W, y }));
        y -= ROW_H;
      }
    }
    bands.push({ layer, top: y + ROW_H - NODE_H, bottom: bandBottom + NODE_H });
    y -= BAND_GAP;
  }
  // resolve overlaps inside each row after the barycenter pull
  const rows = new Map<number, NodePos[]>();
  for (const n of nodes.values()) (rows.get(n.y) ?? rows.set(n.y, []).get(n.y)!).push(n);
  for (const row of rows.values()) {
    row.sort((a, b) => a.x - b.x);
    for (let i = 1; i < row.length; i++) if (row[i]!.x - row[i - 1]!.x < COL_W) row[i]!.x = row[i - 1]!.x + COL_W;
    const shift = (row[0]!.x + row[row.length - 1]!.x) / 2;
    const target = row.reduce((s, n) => s + n.x, 0) / row.length;
    for (const n of row) n.x -= (shift - target) * 0.5;
  }
  const xs = [...nodes.values()].map((n) => n.x), ys = [...nodes.values()].map((n) => n.y);
  const minX = Math.min(...xs) - COL_W, maxX = Math.max(...xs) + COL_W, minY = Math.min(...ys) - ROW_H;
  for (const n of nodes.values()) n.y -= minY;
  for (const b of bands) { b.top -= minY; b.bottom -= minY; }
  return { nodes, bands, width: maxX - minX, height: -minY + ROW_H, minX };
}
