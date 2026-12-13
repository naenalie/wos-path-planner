// A* on a regular grid over configuration space (baseline planner).
// Every edge between two cells is checked by sampling, so the path it returns
// is collision-free, not only its cell centres.
import { segmentFree } from './rrt.js';
export function planAstar(prob, opts = {}) {
  const t0 = now();
  const n = prob.dim;
  const res = opts.resolution ?? (n === 2 ? 128 : 48);
  const lo = prob.lower, hi = prob.upper;
  const h = lo.map((l, i) => (hi[i] - l) / res);
  const total = res ** n;
  const free = new Int8Array(total).fill(-1); // -1 unknown, 0 blocked, 1 free
  const strides = []; let s = 1;
  for (let i = 0; i < n; i++) { strides.push(s); s *= res; }
  const center = (idx, out) => { for (let i = 0; i < n; i++) { const c = Math.floor(idx / strides[i]) % res; out[i] = lo[i] + (c + 0.5) * h[i]; } return out; };
  const cell = (q) => { let idx = 0; for (let i = 0; i < n; i++) { let c = Math.floor((q[i] - lo[i]) / h[i]); c = Math.max(0, Math.min(res - 1, c)); idx += c * strides[i]; } return idx; };
  const tmp = new Float64Array(n);
  let checks = 0;
  const isFree = (idx) => { if (free[idx] < 0) { checks++; free[idx] = prob.collides(center(idx, tmp)) ? 0 : 1; } return free[idx] === 1; };
  const offsets = [];
  const rec = (d, arr) => { if (d === n) { if (arr.some((v) => v)) offsets.push(arr.slice()); return; } for (const v of [-1, 0, 1]) { arr[d] = v; rec(d + 1, arr); } };
  rec(0, new Array(n));
  const edgeStep = opts.edgeStep ?? Math.min(...h) / 4;
  const ca = new Float64Array(n), cb = new Float64Array(n);
  let edgeChecks = 0;
  const edgeFree = (a, b) => { edgeChecks++; return segmentFree(prob, center(a, ca), center(b, cb), edgeStep); };
  const offCost = offsets.map((o) => Math.sqrt(o.reduce((a, v, i) => a + (v * h[i]) ** 2, 0)));
  const sIdx = cell(prob.start), gIdx = cell(prob.goal);
  if (!isFree(sIdx) || !isFree(gIdx)) return { ok: false, reason: 'awal/tujuan di sel terhalang', path: [], ms: now() - t0, checks };
  const gc = center(gIdx, new Float64Array(n));
  const heur = (idx) => { const c = center(idx, tmp); let d = 0; for (let i = 0; i < n; i++) d += (c[i] - gc[i]) ** 2; return Math.sqrt(d); };
  const g = new Float64Array(total).fill(Infinity);
  const parent = new Int32Array(total).fill(-1);
  const closed = new Uint8Array(total);
  const heap = new Heap();
  g[sIdx] = 0; heap.push(sIdx, heur(sIdx));
  const coords = new Int32Array(n);
  let expanded = 0;
  while (heap.size) {
    const cur = heap.pop();
    if (closed[cur]) continue;
    closed[cur] = 1; expanded++;
    if (cur === gIdx) break;
    for (let i = 0; i < n; i++) coords[i] = Math.floor(cur / strides[i]) % res;
    for (let k = 0; k < offsets.length; k++) {
      let nb = 0, ok = true;
      for (let i = 0; i < n; i++) { const c = coords[i] + offsets[k][i]; if (c < 0 || c >= res) { ok = false; break; } nb += c * strides[i]; }
      if (!ok || closed[nb] || !isFree(nb)) continue;
      const ng = g[cur] + offCost[k];
      if (ng < g[nb] && edgeFree(cur, nb)) { g[nb] = ng; parent[nb] = cur; heap.push(nb, ng + heur(nb)); }
    }
  }
  if (!closed[gIdx]) return { ok: false, reason: 'tidak ada jalur di grid', path: [], ms: now() - t0, checks, expanded, edgeChecks };
  const cells = [];
  for (let c = gIdx; c !== -1; c = parent[c]) cells.push(c);
  cells.reverse();
  // Join start and goal to the nearest cell centres on the route that they can
  // reach in a straight free line.
  const centres = cells.map((c) => center(c, new Float64Array(n)));
  let a = 0; while (a < centres.length - 1 && segmentFree(prob, prob.start, centres[a + 1], edgeStep)) a++;
  if (!segmentFree(prob, prob.start, centres[a], edgeStep)) return { ok: false, reason: 'awal tidak terhubung ke grid', path: [], ms: now() - t0, checks, expanded, edgeChecks };
  let b = centres.length - 1; while (b > a && segmentFree(prob, centres[b - 1], prob.goal, edgeStep)) b--;
  if (!segmentFree(prob, centres[b], prob.goal, edgeStep)) return { ok: false, reason: 'tujuan tidak terhubung ke grid', path: [], ms: now() - t0, checks, expanded, edgeChecks };
  const path = [Float64Array.from(prob.start), ...centres.slice(a, b + 1), Float64Array.from(prob.goal)];
  return { ok: true, reason: 'sampai', path, ms: now() - t0, checks, expanded, edgeChecks };
}

class Heap {
  constructor() { this.k = []; this.p = []; }
  get size() { return this.k.length; }
  push(key, pri) {
    const k = this.k, p = this.p; let i = k.length; k.push(key); p.push(pri);
    while (i > 0) { const j = (i - 1) >> 1; if (p[j] <= pri) break; k[i] = k[j]; p[i] = p[j]; i = j; }
    k[i] = key; p[i] = pri;
  }
  pop() {
    const k = this.k, p = this.p; const top = k[0];
    const lk = k.pop(), lp = p.pop();
    if (k.length) {
      let i = 0; const n = k.length;
      for (;;) { let c = 2 * i + 1; if (c >= n) break; if (c + 1 < n && p[c + 1] < p[c]) c++; if (p[c] >= lp) break; k[i] = k[c]; p[i] = p[c]; i = c; }
      k[i] = lk; p[i] = lp;
    }
    return top;
  }
}
const now = () => (typeof performance !== 'undefined' ? performance.now() : Date.now());
