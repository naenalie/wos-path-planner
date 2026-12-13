// Benchmark: Walk on Spheres (with ablations) vs grid A* and RRT-Connect.
// Usage: node scripts/bench.mjs [--quick]
// Writes results/bench.json and results/bench.md.
import { writeFileSync, mkdirSync } from 'node:fs';
import { makeProblem } from '../core/problems.js';
import { scenes } from '../core/scenes.js';
import { planWosSync, walk, makeScratch, defaults } from '../core/wos.js';
import { buildGuide } from '../core/guide.js';
import { planAstar } from '../core/grid-astar.js';
import { planRrt } from '../core/rrt.js';
import { summarize } from '../core/metrics.js';
import { makeRng } from '../core/rng.js';

const quick = process.argv.includes('--quick');
const seeds = quick ? [1, 2] : [1, 2, 3, 4, 5];
const base = {
  'lengan-2': { walks: 200, stepMax: 0.08, horizon: 0.8 },
  'lengan-3': { walks: 300, stepMax: 0.08, horizon: 0.8 },
  'rumah-sakit': { walks: 300, stepMax: 0.4, horizon: 4 },
};

const methods = [
  { id: 'wos', label: 'WoS + guide (ours)', run: (p, s, id, g) => planWosSync(p, makeRng(s), { ...base[id], guide: g, maxIters: 3000 }) },
  { id: 'wos-raw', label: 'WoS + guide, no stratified dirs / smoothing', ablation: true, run: (p, s, id, g) => planWosSync(p, makeRng(s), { ...base[id], guide: g, maxIters: 3000, stratified: false, smoothing: 0 }) },
  { id: 'wos-global', label: 'WoS + guide, global Lipschitz bound (paper)', ablation: true, global: true, run: (p, s, id, g) => planWosSync(p, makeRng(s), { ...base[id], guide: g, maxIters: 3000 }) },
  { id: 'wos-plain', label: 'WoS, no guide (paper method)', ablation: true, run: (p, s, id) => planWosSync(p, makeRng(s), { ...base[id], maxIters: 3000, retries: 2 }) },
  { id: 'astar', label: 'Grid A*', deterministic: true, run: (p) => planAstar(p) },
  { id: 'rrt', label: 'RRT-Connect', run: (p, s) => planRrt(p, makeRng(s)) },
  { id: 'rrt-sc', label: 'RRT-Connect + shortcut', run: (p, s) => planRrt(p, makeRng(s), { shortcut: true }) },
];

const mean = (a) => (a.length ? a.reduce((x, y) => x + y, 0) / a.length : NaN);
const out = { date: new Date().toISOString(), node: process.version, quick, seeds, scenes: {} };

for (const id of Object.keys(scenes)) {
  const p = makeProblem(scenes[id]);
  const pg = makeProblem({ ...scenes[id], lipschitz: 'global' });
  const t0 = performance.now();
  const guide = buildGuide(p), guideG = buildGuide(pg);
  const guideMs = performance.now() - t0;
  out.scenes[id] = { title: scenes[id].title, guideMs: guideMs / 2, methods: {} };
  // How often a plain walk from the start reaches the goal (why the paper's method stalls here).
  const N = quick ? 2000 : 20000, rng = makeRng(9), sc = makeScratch(p.dim);
  let hits = 0;
  for (let i = 0; i < N; i++) hits += walk(p, p.start, rng, { ...defaults }, sc).hit;
  out.scenes[id].plainHitRate = { walks: N, hits };
  for (const m of methods) {
    if (quick && m.ablation) continue;
    const runs = [];
    for (const s of m.deterministic ? [1] : seeds) {
      const prob = m.global ? pg : p;
      const r = await m.run(prob, s, id, m.global ? guideG : guide);
      const sum = summarize(prob, r);
      runs.push({ seed: s, ...sum, walks: r.walksUsed, iters: r.iters });
      process.stderr.write(`${id} ${m.id} seed ${s}: ${sum.ok ? 'ok' : r.reason} ${sum.ms.toFixed(0)} ms\n`);
    }
    const okRuns = runs.filter((r) => r.ok && r.free);
    out.scenes[id].methods[m.id] = {
      label: m.label, runs: runs.length, success: okRuns.length,
      length: mean(okRuns.map((r) => r.length)), turnTotal: mean(okRuns.map((r) => r.turnTotal)),
      turnMax: mean(okRuns.map((r) => r.turnMax)), clearance: mean(okRuns.map((r) => r.clearance)),
      ms: mean(runs.map((r) => r.ms)), raw: runs,
    };
  }
}

mkdirSync(new URL('../results/', import.meta.url), { recursive: true });
writeFileSync(new URL('../results/bench.json', import.meta.url), JSON.stringify(out, null, 1));
const f = (v, d = 2) => (Number.isFinite(v) ? v.toFixed(d) : '-');
let md = `# Benchmark results\n\n${quick ? 'Quick run' : 'Full run'}, ${seeds.length} seeds per random method, Node ${process.version}, ${out.date.slice(0, 10)}.\n` +
  'Length is in configuration space (radians for arms, metres for the floor plan). Turning is measured after resampling the path every 0.05. Clearance is the smallest distance in the workspace between the robot and an obstacle along the path. Means are over successful runs.\n';
for (const [id, sc] of Object.entries(out.scenes)) {
  md += `\n## ${sc.title} (\`${id}\`)\n\nPlain walks from the start that ever reach the goal: ${sc.plainHitRate.hits} of ${sc.plainHitRate.walks}. Coarse guide build: ${f(sc.guideMs, 0)} ms.\n\n`;
  md += '| Method | Success | Length | Total turning (rad) | Sharpest turn (rad) | Min clearance | Time (ms) |\n|---|---|---|---|---|---|---|\n';
  for (const m of Object.values(sc.methods)) md += `| ${m.label} | ${m.success}/${m.runs} | ${f(m.length)} | ${f(m.turnTotal, 1)} | ${f(m.turnMax)} | ${f(m.clearance, 3)} | ${f(m.ms, 0)} |\n`;
}
writeFileSync(new URL('../results/bench.md', import.meta.url), md);
console.log(md);
