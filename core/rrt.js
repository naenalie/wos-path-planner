// RRT-Connect (Kuffner & LaValle 2000) as a sampling baseline, with optional
// shortcut smoothing so the comparison is fair to RRT.
export function segmentFree(prob, a, b, step) {
  const n = a.length; let L = 0;
  for (let i = 0; i < n; i++) L += (b[i] - a[i]) ** 2;
  L = Math.sqrt(L);
  const k = Math.max(1, Math.ceil(L / step));
  const q = new Float64Array(n);
  for (let s = 1; s <= k; s++) {
    const t = s / k;
    for (let i = 0; i < n; i++) q[i] = a[i] + t * (b[i] - a[i]);
    if (prob.collides(q)) return false;
  }
  return true;
}

export function planRrt(prob, rng, opts = {}) {
  const t0 = now();
  const n = prob.dim;
  const eta = opts.eta ?? 0.15, check = opts.check ?? 0.02, maxSamples = opts.maxSamples ?? 20000;
  const S = { nodes: [Float64Array.from(prob.start)], parent: [-1] };
  const G = { nodes: [Float64Array.from(prob.goal)], parent: [-1] };
  const sample = () => { const q = new Float64Array(n); for (let i = 0; i < n; i++) q[i] = prob.lower[i] + rng.next() * (prob.upper[i] - prob.lower[i]); return q; };
  const nearest = (T, q) => { let bi = 0, bd = Infinity; for (let i = 0; i < T.nodes.length; i++) { let d = 0; const p = T.nodes[i]; for (let j = 0; j < n; j++) d += (p[j] - q[j]) ** 2; if (d < bd) { bd = d; bi = i; } } return bi; };
  const steer = (a, b) => { let d = 0; for (let j = 0; j < n; j++) d += (b[j] - a[j]) ** 2; d = Math.sqrt(d); if (d <= eta) return { q: Float64Array.from(b), reached: true }; const q = new Float64Array(n); for (let j = 0; j < n; j++) q[j] = a[j] + (eta * (b[j] - a[j])) / d; return { q, reached: false }; };
  const extend = (T, q) => { const i = nearest(T, q); const s = steer(T.nodes[i], q); if (prob.collides(s.q) || !segmentFree(prob, T.nodes[i], s.q, check)) return { status: 'trapped' }; T.nodes.push(s.q); T.parent.push(i); return { status: s.reached ? 'reached' : 'advanced', idx: T.nodes.length - 1 }; };
  const connect = (T, q) => { let r; do { r = extend(T, q); } while (r.status === 'advanced'); return r; };
  let Ta = S, Tb = G, samples = 0;
  for (; samples < maxSamples; samples++) {
    const r = extend(Ta, sample());
    if (r.status !== 'trapped') {
      const c = connect(Tb, Ta.nodes[r.idx]);
      if (c.status === 'reached') {
        const ia = Ta === S ? r.idx : c.idx, ib = Ta === S ? c.idx : r.idx;
        let path = trace(S, ia).reverse().concat(trace(G, ib).slice(1));
        const rawLen = path.length;
        if (opts.shortcut) path = shortcut(prob, path, rng, opts.shortcutTries ?? 200, check);
        return { ok: true, reason: 'sampai', path, samples, nodes: S.nodes.length + G.nodes.length, rawLen, ms: now() - t0 };
      }
    }
    [Ta, Tb] = [Tb, Ta];
  }
  return { ok: false, reason: 'batas sampel', path: [], samples, ms: now() - t0 };
}

function trace(T, i) { const out = []; while (i !== -1) { out.push(T.nodes[i]); i = T.parent[i]; } return out; }

export function shortcut(prob, path, rng, tries, check) {
  let p = path.slice();
  for (let t = 0; t < tries && p.length > 2; t++) {
    const i = Math.floor(rng.next() * p.length), j = Math.floor(rng.next() * p.length);
    const a = Math.min(i, j), b = Math.max(i, j);
    if (b - a < 2) continue;
    if (segmentFree(prob, p[a], p[b], check)) p = p.slice(0, a + 1).concat(p.slice(b));
  }
  return p;
}

function dist(a, b) { let s = 0; for (let i = 0; i < a.length; i++) s += (a[i] - b[i]) ** 2; return Math.sqrt(s); }
const now = () => (typeof performance !== 'undefined' ? performance.now() : Date.now());
