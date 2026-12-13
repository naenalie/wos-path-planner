// Worker: rebuilds the planning problem from its JSON spec and runs walks or a
// baseline planner on request, so the page stays responsive.
import { makeProblem } from '../core/problems.js';
import { estimateGradient } from '../core/wos.js';
import { planAstar } from '../core/grid-astar.js';
import { planRrt } from '../core/rrt.js';
import { makeRng } from '../core/rng.js';

let prob = null;
const plain = (r) => ({ ...r, path: r.path ? r.path.map((q) => Array.from(q)) : [] });

self.onmessage = (e) => {
  const m = e.data;
  try {
    if (m.type === 'init') { prob = makeProblem(m.spec); return; }
    if (m.type === 'ping') { self.postMessage({ id: m.id, result: 'pong' }); return; }
    if (m.type === 'grad') {
      const g = estimateGradient(prob, Float64Array.from(m.x), m.walks, makeRng(m.seed), { c: m.c, target: Float64Array.from(m.target) });
      self.postMessage({ id: m.id, result: { sum: Array.from(g.sum), count: g.count, steps: g.steps, hits: g.hits, R: g.R } });
      return;
    }
    if (m.type === 'astar') { self.postMessage({ id: m.id, result: plain(planAstar(prob)) }); return; }
    if (m.type === 'rrt') { self.postMessage({ id: m.id, result: plain(planRrt(prob, makeRng(m.seed), { shortcut: true })) }); return; }
  } catch (err) {
    self.postMessage({ id: m.id, error: String(err && err.message || err) });
  }
};
