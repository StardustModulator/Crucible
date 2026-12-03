// Print canonical numbered lines of book pages (needs the local PDF at .local/mls.pdf).
//   node tools/book-text.mjs 27 [30]      book pages 27–30   (book page p = PDF page p + 18)
//   node tools/book-text.mjs --pdf 5 [9]  PDF pages
import { execFileSync } from 'node:child_process';
import { existsSync } from 'node:fs';
const PDF = new URL('../../../.local/mls.pdf', import.meta.url).pathname;
if (!existsSync(PDF)) { console.error(`Missing ${PDF} (gitignored; put your copy of the book there).`); process.exit(1); }
const args = process.argv.slice(2), pdfMode = args[0] === '--pdf';
const [a, b = a] = args.filter((x) => !x.startsWith('--')).map(Number);
for (let p = a; p <= b; p++) {
  const pdf = pdfMode ? p : p + 18;
  const lines = execFileSync('pdftotext', ['-layout', '-f', String(pdf), '-l', String(pdf), PDF, '-'], { encoding: 'utf8' })
    .split('\n').map((l) => l.replace(/\s+$/, '')).filter((l) => l.trim());
  console.log(`\n════ ${pdfMode ? '' : `book ${p} · `}pdf ${pdf} · ${lines.length} lines ════`);
  lines.forEach((l, i) => console.log(String(i + 1).padStart(3), '│', l));
}
