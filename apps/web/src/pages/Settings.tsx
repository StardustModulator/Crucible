// Settings: self-limits on "Show answer", plus backup / restore / reset of local progress.
import { useRef, useState } from 'react';
import { useLearner, saveSettings, loadLearner, clearOutbox } from '../store/learner.ts';
import { exportAll, importAll, resetAll, type Backup } from '../store/db.ts';

export function Settings() {
  const L = useLearner();
  const s = L.settings;
  const file = useRef<HTMLInputElement>(null);
  const [msg, setMsg] = useState<string | null>(null);

  const download = async () => {
    const b = await exportAll();
    const url = URL.createObjectURL(new Blob([JSON.stringify(b)], { type: 'application/json' }));
    const a = document.createElement('a'); a.href = url; a.download = `crucible-progress-${b.exported.slice(0, 10)}.json`; a.click();
    URL.revokeObjectURL(url); setMsg('Saved a backup file.');
  };
  const upload = async (f: File) => {
    try { await importAll(JSON.parse(await f.text()) as Backup); clearOutbox(); await loadLearner(); setMsg('Progress restored.'); }
    catch (e) { setMsg(`Could not restore: ${(e as Error).message}`); }
  };
  const reset = async () => {
    if (!confirm('Erase all progress on this device? This cannot be undone.')) return;
    await resetAll(); clearOutbox(); await loadLearner(); setMsg('All progress erased.');
  };

  // never show defaults or "0 predictions stored" while the store loads: it looks like lost progress
  if (!L.ready) return <div className="center-note eyebrow">Loading…</div>;
  return (
    <div className="settings-page">
      <section>
        <div className="eyebrow">Show answer · your own limits</div>
        <label className="row">
          <span><b>Only after hints</b><em>Answer stays hidden until you have seen this many hints.</em></span>
          <select value={s.revealAfterHints} onChange={(e) => saveSettings({ ...s, revealAfterHints: Number(e.target.value) })}>
            {[0, 1, 2, 3, 4].map((k) => <option key={k} value={k}>{k === 0 ? 'Any time' : `${k} hint${k > 1 ? 's' : ''}`}</option>)}
          </select>
        </label>
        <label className="row">
          <span><b>Daily limit</b><em>How many answers you may see per day.</em></span>
          <select value={s.dailyRevealBudget ?? -1} onChange={(e) => { const v = Number(e.target.value); saveSettings({ ...s, dailyRevealBudget: v < 0 ? null : v }); }}>
            {[-1, 0, 1, 3, 5, 10, 20].map((k) => <option key={k} value={k}>{k < 0 ? 'No limit' : k}</option>)}
          </select>
        </label>
        <label className="row">
          <span><b>No answers in reviews</b><em>Reviews test memory: work it out.</em></span>
          <input type="checkbox" checked={s.lockOnReviews} onChange={(e) => saveSettings({ ...s, lockOnReviews: e.target.checked })} />
        </label>
        <label className="row">
          <span><b>Press and hold</b><em>Hold the button for a second to see the answer.</em></span>
          <input type="checkbox" checked={s.holdToReveal} onChange={(e) => saveSettings({ ...s, holdToReveal: e.target.checked })} />
        </label>
      </section>
      <section>
        <div className="eyebrow">Your progress lives on this device</div>
        <div className="btn-row">
          <button className="secondary" onClick={download}>Download backup</button>
          <button className="secondary" onClick={() => file.current?.click()}>Restore backup</button>
          <input ref={file} type="file" accept="application/json" hidden onChange={(e) => { const f = e.target.files?.[0]; if (f) void upload(f); e.target.value = ''; }} />
          <button className="danger" onClick={reset}>Erase everything</button>
        </div>
        <p className="muted small">{L.attempts.length} predictions stored.</p>
        {msg && <p className="flash-msg" role="status">{msg}</p>}
      </section>
    </div>
  );
}
