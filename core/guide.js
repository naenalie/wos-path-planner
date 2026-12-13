// Coarse "which way is the goal" map (global guide).
//
// Plain Walk on Spheres fails in cluttered spaces: the potential decays so fast
// through doorways and narrow gaps that no random walk from the start ever
// reaches the goal (we measured 0 of 20 000 in every scene). So the planner
// keeps WoS for the local, smooth field and uses this coarse map only to pick a
// moving subgoal a short distance ahead along the shortest coarse route.
export function buildGuide(prob, opts = {}) {
  const n = prob.dim;
  const res = opts.resolution ?? (n === 2 ? 64 : 32);
  const lo = prob.lower, hi = prob.upper;
  const h = lo.map((l, i) => (hi[i] - l) / res);
  const strides = []; let s = 1;
  for (let i = 0; i < n; i++) { strides.push(s); s *= res; }
  const total = s;
  const blocked = new Uint8Array(total);
  const clear = new Float64Array(total);
  const q = new Float64Array(n);
  for (let idx = 0; idx < total; idx++) {
    for (let i = 0; i < n; i++) q[i] = lo[i] + ((Math.floor(idx / strides[i]) % res) + 0.5) * h[i];
    clear[idx] = prob.obstacleDist(q);
    blocked[idx] = clear[idx] <= 0 ? 1 : 0;
  }
  // Edges through cells close to obstacles cost more, so the route keeps to the
  // middle of gaps. Random walks can only "find" a subgoal that has room around it.
  const cellSz = Math.min(...h);
  const penalty = (idx) => 1 + (opts.clearanceWeight ?? 4) * cellSz / Math.max(clear[idx], 1e-3);
  const cellOf = (x) => { let idx = 0; for (let i = 0; i < n; i++) { let c = Math.floor((x[i] - lo[i]) / h[i]); if (c < 0) c = 0; else if (c >= res) c = res - 1; idx += c * strides[i]; } return idx; };
  const offsets = [];
  const rec = (d, a) => { if (d === n) { if (a.some((v) => v)) offsets.push(a.slice()); return; } for (const v of [-1, 0, 1]) { a[d] = v; rec(d + 1, a); } };
  rec(0, new Array(n));
  const cost = offsets.map((o) => Math.sqrt(o.reduce((acc, v, i) => acc + (v * h[i]) ** 2, 0)));
  const dist = new Float64Array(total).fill(Infinity);
  const next = new Int32Array(total).fill(-1);
  // Dijkstra from the goal cell (a goal cell marked blocked by the coarse test is still the source)
  const g = cellOf(prob.goal);
  dist[g] = 0;
  const heap = [[0, g]];
  const push = (d, i) => { heap.push([d, i]); let k = heap.length - 1; while (k > 0) { const p = (k - 1) >> 1; if (heap[p][0] <= heap[k][0]) break; [heap[p], heap[k]] = [heap[k], heap[p]]; k = p; } };
  const pop = () => { const top = heap[0]; const last = heap.pop(); if (heap.length) { heap[0] = last; let k = 0; for (;;) { let c = 2 * k + 1; if (c >= heap.length) break; if (c + 1 < heap.length && heap[c + 1][0] < heap[c][0]) c++; if (heap[c][0] >= heap[k][0]) break; [heap[c], heap[k]] = [heap[k], heap[c]]; k = c; } } return top; };
  const co = new Int32Array(n);
  while (heap.length) {
    const [d, cur] = pop();
    if (d > dist[cur]) continue;
    for (let i = 0; i < n; i++) co[i] = Math.floor(cur / strides[i]) % res;
    for (let k = 0; k < offsets.length; k++) {
      let nb = 0, ok = true;
      for (let i = 0; i < n; i++) { const c = co[i] + offsets[k][i]; if (c < 0 || c >= res) { ok = false; break; } nb += c * strides[i]; }
      if (!ok || blocked[nb]) continue;
      const nd = d + cost[k] * penalty(nb);
      if (nd < dist[nb]) { dist[nb] = nd; next[nb] = cur; push(nd, nb); }
    }
  }
  // Cells the coarse test calls blocked or cut off get a large finite distance,
  // so the guide never gives a region zero chance (that would bias the estimate).
  let max = 0;
  for (let i = 0; i < total; i++) if (dist[i] < Infinity && dist[i] > max) max = dist[i];
  for (let i = 0; i < total; i++) if (dist[i] === Infinity) dist[i] = max + Math.max(...h);
  const center = (idx) => { const c = new Float64Array(n); for (let i = 0; i < n; i++) c[i] = lo[i] + ((Math.floor(idx / strides[i]) % res) + 0.5) * h[i]; return c; };
  // Next cell toward the goal; for a cell the coarse test called blocked, the best free neighbour.
  const step = (idx) => {
    if (next[idx] >= 0 || idx === g) return next[idx];
    let best = -1, bd = Infinity;
    for (let i = 0; i < n; i++) co[i] = Math.floor(idx / strides[i]) % res;
    for (let k = 0; k < offsets.length; k++) {
      let nb = 0, ok = true;
      for (let i = 0; i < n; i++) { const c = co[i] + offsets[k][i]; if (c < 0 || c >= res) { ok = false; break; } nb += c * strides[i]; }
      if (ok && !blocked[nb] && dist[nb] < bd) { bd = dist[nb]; best = nb; }
    }
    return best;
  };
  // Point exactly `horizon` ahead of x, measured along the coarse route
  // (the goal itself when it is closer).
  const subgoal = (x, horizon) => {
    let idx = cellOf(x), acc = 0, prev = Float64Array.from(x);
    for (let guard = 0; guard < total; guard++) {
      let c;
      if (idx === g) c = Float64Array.from(prob.goal);
      else { const nx = step(idx); if (nx < 0) c = Float64Array.from(prob.goal); else { idx = nx; c = center(idx); } }
      let d = 0; for (let i = 0; i < n; i++) d += (c[i] - prev[i]) ** 2;
      d = Math.sqrt(d);
      if (acc + d >= horizon && d > 0) {
        const t = (horizon - acc) / d, out = new Float64Array(n);
        for (let i = 0; i < n; i++) out[i] = prev[i] + t * (c[i] - prev[i]);
        return out;
      }
      acc += d; prev = c;
      if (c[0] === prob.goal[0] && dist2(c, prob.goal) === 0) return c;
    }
    return Float64Array.from(prob.goal);
  };
  const dist2 = (a, b) => { let d = 0; for (let i = 0; i < n; i++) d += (a[i] - b[i]) ** 2; return d; };
  const route = (x) => { const pts = [Float64Array.from(x)]; let idx = cellOf(x); for (let k = 0; k < total && idx !== g; k++) { idx = step(idx); if (idx < 0) break; pts.push(center(idx)); } pts.push(Float64Array.from(prob.goal)); return pts; };
  return { res, dist, blocked, lookup: (x) => dist[cellOf(x)], cellSize: Math.min(...h), max, subgoal, route, reachable: (x) => dist[cellOf(x)] <= max };
}
