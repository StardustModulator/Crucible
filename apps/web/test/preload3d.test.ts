// The 3D stage chunk is fetched ahead of time; a failed fetch must not stick.
import { describe, it, expect } from 'vitest';
import { preload3D } from '../src/stage/Stage.tsx';

describe('preload3D', () => {
  it('forgets a failed fetch, then shares one successful load', async () => {
    const mod = {} as Awaited<ReturnType<typeof preload3D>>;
    await expect(preload3D(() => Promise.reject(new Error('offline')))).rejects.toThrow('offline');
    let calls = 0;
    const ok = () => { calls++; return Promise.resolve(mod); };
    expect(await preload3D(ok)).toBe(mod);              // retried after the failure
    expect(await preload3D(ok)).toBe(mod);              // then cached: one fetch only
    expect(calls).toBe(1);
  });
});
