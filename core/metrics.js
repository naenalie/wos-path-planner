// Path quality measures used in the comparison.
export function pathLength(path) {
  let L = 0;
  for (let i = 1; i < path.length; i++) L += d(path[i - 1], path[i]);
  return L;
}

// Resample a polyline at a fixed arc-length spacing.
export function resample(path, spacing) {
  if (path.length < 2) return path.slice();
  const out = [Float64Array.from(path[0])];
  let carry = 0;
  for (let i = 1; i < path.length; i++) {
    const a = path[i - 1], b = path[i], L = d(a, b);
    let t = spacing - carry;
    while (t <= L) {
      const q = new Float64Array(a.length);
      for (let k = 0; k < a.length; k++) q[k] = a[k] + ((b[k] - a[k]) * t) / L;
      out.push(q); t += spacing;
    }
    carry = L - (t - spacing);
  }
  out.push(Float64Array.from(path[path.length - 1]));
  return out;
}

// Total turning: sum of angles between consecutive segments after resampling,
// so a path made of many tiny wiggles and one with a few sharp corners both count.
export function turning(path, spacing = 0.05) {
  const p = resample(path, spacing);
  let total = 0, max = 0;
  for (let i = 2; i < p.length; i++) {
    const u = sub(p[i - 1], p[i - 2]), v = sub(p[i], p[i - 1]);
    const nu = Math.hypot(...u), nv = Math.hypot(...v);
    if (nu < 1e-12 || nv < 1e-12) continue;
    let c = dot(u, v) / (nu * nv);
    c = Math.max(-1, Math.min(1, c));
    const a = Math.acos(c);
    total += a; if (a > max) max = a;
  }
  return { total, max };
}

export function minClearance(prob, path, spacing = 0.01) {
  let m = Infinity;
  for (const q of resample(path, spacing)) m = Math.min(m, prob.clearance(q));
  return m;
}

export function collisionFree(prob, path, spacing = 0.005) {
  for (const q of resample(path, spacing)) if (prob.collides(q)) return false;
  return true;
}

export function summarize(prob, res) {
  if (!res.ok) return { ok: false, reason: res.reason, ms: res.ms };
  const t = turning(res.path);
  return {
    ok: true, ms: res.ms, length: pathLength(res.path), turnTotal: t.total, turnMax: t.max,
    clearance: minClearance(prob, res.path), free: collisionFree(prob, res.path),
  };
}

function d(a, b) { let s = 0; for (let i = 0; i < a.length; i++) s += (a[i] - b[i]) ** 2; return Math.sqrt(s); }
function sub(a, b) { const o = []; for (let i = 0; i < a.length; i++) o.push(a[i] - b[i]); return o; }
function dot(a, b) { let s = 0; for (let i = 0; i < a.length; i++) s += a[i] * b[i]; return s; }
