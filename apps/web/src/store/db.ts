// Local-first persistence (IndexedDB via Dexie). Everything stays on this device.
import Dexie, { type Table } from 'dexie';
import type { Attempt, ReviewCard } from '@crucible/engine';

export interface Settings {
  /** Show answer stays disabled until this many hints have been shown (0 = always available). */
  revealAfterHints: number;
  /** Reveals allowed per day (null = no limit). */
  dailyRevealBudget: number | null;
  /** No "Show answer" during spaced reviews. */
  lockOnReviews: boolean;
  /** Show answer needs a press-and-hold, so it is never a reflex. */
  holdToReveal: boolean;
}
export const DEFAULT_SETTINGS: Settings = { revealAfterHints: 0, dailyRevealBudget: null, lockOnReviews: false, holdToReveal: true };

export interface StoredAttempt extends Attempt { id?: number }
export interface StoredCard { probe: string; card: ReviewCard }
export interface Meta { key: string; value: unknown }

class CrucibleDB extends Dexie {
  attempts!: Table<StoredAttempt, number>;
  cards!: Table<StoredCard, string>;
  meta!: Table<Meta, string>;
  constructor() {
    super('crucible');
    this.version(1).stores({ attempts: '++id, probe, concept, at', cards: 'probe', meta: 'key' });
  }
}
export const db = new CrucibleDB();

export interface Backup { app: 'crucible'; version: 1; exported: string; attempts: StoredAttempt[]; cards: StoredCard[]; meta: Meta[] }

export async function exportAll(): Promise<Backup> {
  const [attempts, cards, meta] = await Promise.all([db.attempts.toArray(), db.cards.toArray(), db.meta.toArray()]);
  return { app: 'crucible', version: 1, exported: new Date().toISOString(), attempts, cards, meta };
}
export async function importAll(b: Backup): Promise<void> {
  if (b?.app !== 'crucible' || b.version !== 1 || !Array.isArray(b.attempts)) throw new Error('Not a Crucible backup');
  await db.transaction('rw', db.attempts, db.cards, db.meta, async () => {
    await Promise.all([db.attempts.clear(), db.cards.clear(), db.meta.clear()]);
    await db.attempts.bulkAdd(b.attempts.map(({ id: _id, ...a }) => a));
    await db.cards.bulkPut(b.cards.map((c) => ({ ...c, card: { ...c.card, due: new Date(c.card.due), last_review: c.card.last_review ? new Date(c.card.last_review) : undefined } as ReviewCard })));
    await db.meta.bulkPut(b.meta);
  });
}
export async function resetAll(): Promise<void> {
  await db.transaction('rw', db.attempts, db.cards, db.meta, () => Promise.all([db.attempts.clear(), db.cards.clear(), db.meta.clear()]));
}
