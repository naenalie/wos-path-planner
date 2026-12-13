// Walk on Spheres for planning (after Cabral Muchacho & Pokorny, arXiv:2406.01713).
//
// The potential u solves the screened Poisson equation
//     Δu - c·u = -δ(q - goal)
// in free configuration space, with u = 0 on obstacles and joint limits.
// u is the Green's function of the free space: it peaks at the goal and has no
// other local maximum, so following ∇u reaches the goal. Nothing is
// discretised: every value comes from random walks that jump across the largest
// free ball around the current point. Each time the goal lies inside the
// walker's ball, the walk collects that ball's Green's function at the goal.
import { randomDirection, stratifiedDirections } from './rng.js';

// Radial solution of Δφ = c·φ with φ(0) = 1 in n dimensions:
// φ(R) = Σ_k z^k / (k! (n/2)_k),  z = c·R²/4   (I0 in 2D, sinh(x)/x in 3D).
// The mean of u over the sphere of radius R equals u(centre)·φ(R),
// so each jump multiplies the walk's weight by 1/φ(R).
export function screenFactor(n, c, R) {
  if (c <= 0) return 1;
  const z = (c * R * R) / 4;
  let term = 1, sum = 1;
  const a = n / 2;
  for (let k = 1; k < 400; k++) {
    term *= z / (k * (a + k - 1));
    sum += term;
    if (term < sum * 1e-15) break;
  }
  return 1 / sum;
}

// Green's function of a ball of radius R (centre x), evaluated at distance r
// from the centre, for Δ - c in n dimensions, with zero value on the sphere.
export function ballGreen(n, c, r, R) {
  if (r >= R) return 0;
  r = Math.max(r, 1e-9);
  if (c <= 0) {
    if (n === 2) return Math.log(R / r) / (2 * Math.PI);
    const area = (2 * Math.PI ** (n / 2)) / gamma(n / 2);
    return (r ** (2 - n) - R ** (2 - n)) / ((n - 2) * area);
  }
  const k = Math.sqrt(c);
  if (n === 2) return (besselK0(k * r) - (besselK0(k * R) * besselI0(k * r)) / besselI0(k * R)) / (2 * Math.PI);
  if (n === 3) return Math.sinh(k * (R - r)) / (4 * Math.PI * r * Math.sinh(k * R));
  // Higher dimensions: drop the screening inside the ball (weights still screen).
  return ballGreen(n, 0, r, R);
}

// One random walk from x0. Returns its estimate of u(x0), the number of jumps
// and whether the target ever lay inside one of its balls.
// opt.target replaces the goal (used for the moving subgoal).
export function walk(prob, x0, rng, opt, scratch) {
  const n = prob.dim, g = opt.target ?? prob.goal;
  const x = scratch.x, dir = scratch.dir;
  for (let i = 0; i < n; i++) x[i] = x0[i];
  let w = 1, value = 0, hit = 0;
  const eps = opt.eps, c = opt.c, maxSteps = opt.maxSteps;
  for (let s = 0; s < maxSteps; s++) {
    const R = prob.obstacleDist(x);
    if (R <= eps) return { value, steps: s, hit };
    let dg = 0;
    for (let i = 0; i < n; i++) dg += (x[i] - g[i]) ** 2;
    dg = Math.sqrt(dg);
    if (dg < R) { value += w * ballGreen(n, c, dg, R); hit = 1; }
    if (c > 0) {
      w *= screenFactor(n, c, R);
      if (w < 1e-12) return { value, steps: s, hit };
    }
    randomDirection(rng, n, dir);
    for (let i = 0; i < n; i++) x[i] += R * dir[i];
  }
  return { value, steps: maxSteps, hit };
}

function gamma(z) { // Lanczos approximation
  const g = 7, p = [0.99999999999980993, 676.5203681218851, -1259.1392167224028, 771.32342877765313, -176.61502916214059, 12.507343278686905, -0.13857109526572012, 9.9843695780195716e-6, 1.5056327351493116e-7];
  if (z < 0.5) return Math.PI / (Math.sin(Math.PI * z) * gamma(1 - z));
  z -= 1; let x = p[0];
  for (let i = 1; i < g + 2; i++) x += p[i] / (z + i);
  const t = z + g + 0.5;
  return Math.sqrt(2 * Math.PI) * t ** (z + 0.5) * Math.exp(-t) * x;
}
// Modified Bessel functions (Abramowitz & Stegun 9.8.1-9.8.6).
export function besselI0(x) {
  const ax = Math.abs(x);
  if (ax < 3.75) { const y = (x / 3.75) ** 2; return 1 + y * (3.5156229 + y * (3.0899424 + y * (1.2067492 + y * (0.2659732 + y * (0.0360768 + y * 0.0045813))))); }
  const y = 3.75 / ax;
  return (Math.exp(ax) / Math.sqrt(ax)) * (0.39894228 + y * (0.01328592 + y * (0.00225319 + y * (-0.00157565 + y * (0.00916281 + y * (-0.02057706 + y * (0.02635537 + y * (-0.01647633 + y * 0.00392377))))))));
}
export function besselK0(x) {
  if (x <= 2) { const y = (x * x) / 4; return -Math.log(x / 2) * besselI0(x) + (-0.57721566 + y * (0.4227842 + y * (0.23069756 + y * (0.0348859 + y * (0.00262698 + y * (0.0001075 + y * 0.0000074)))))); }
  const y = 2 / x;
  return (Math.exp(-x) / Math.sqrt(x)) * (1.25331414 + y * (-0.07832358 + y * (0.02189568 + y * (-0.01062446 + y * (0.00587872 + y * (-0.0025154 + y * 0.00053208))))));
}

export function makeScratch(n) {
  return { x: new Float64Array(n), dir: new Float64Array(n), y: new Float64Array(n), nu: new Float64Array(n) };
}

export const defaults = { c: 0, eps: 1e-3, maxSteps: 2000, antithetic: true, stratified: true };

// Estimate the direction of ∇u at x0 from `walks` walks started on the sphere of
// radius R = free radius around x0 (mean value property for the gradient).
// With antithetic=true each direction ν is paired with -ν and the pair gives
// (u(x0+Rν) - u(x0-Rν))·ν, which cancels the shared part of the noise.
// The positive scale factor is dropped: only the direction is used.
export function estimateGradient(prob, x0, walks, rng, options = {}) {
  const opt = { ...defaults };
  for (const k in options) if (options[k] !== undefined) opt[k] = options[k];
  const n = prob.dim;
  const R = prob.obstacleDist(x0);
  const sum = new Float64Array(n);
  const sc = makeScratch(n);
  let steps = 0, hits = 0;
  if (!(R > 0)) return { sum, count: 0, steps, hits, R };
  const pairs = opt.antithetic ? Math.floor(walks / 2) : walks;
  const dirs = opt.stratified && opt.antithetic ? stratifiedDirections(rng, n, pairs) : null;
  for (let k = 0; k < pairs; k++) {
    if (dirs) sc.nu.set(dirs[k]); else randomDirection(rng, n, sc.nu);
    for (let i = 0; i < n; i++) sc.y[i] = x0[i] + R * sc.nu[i];
    const a = walk(prob, sc.y, rng, opt, sc);
    steps += a.steps; hits += a.hit;
    let v = a.value;
    if (opt.antithetic) {
      for (let i = 0; i < n; i++) sc.y[i] = x0[i] - R * sc.nu[i];
      const b = walk(prob, sc.y, rng, opt, sc);
      steps += b.steps; hits += b.hit;
      v -= b.value;
    }
    for (let i = 0; i < n; i++) sum[i] += v * sc.nu[i];
  }
  return { sum, count: pairs, steps, hits, R };
}

// Merge partial sums coming from several workers.
export function mergeGradients(parts) {
  const n = parts[0].sum.length;
  const sum = new Float64Array(n);
  let count = 0, steps = 0, hits = 0;
  for (const p of parts) {
    for (let i = 0; i < n; i++) sum[i] += p.sum[i];
    count += p.count; steps += p.steps; hits += p.hits;
  }
  return { sum, count, steps, hits, R: parts[0].R };
}

export function dist(a, b) {
  let s = 0;
  for (let i = 0; i < a.length; i++) s += (a[i] - b[i]) ** 2;
  return Math.sqrt(s);
}

// Follow the estimated gradient from start to goal. The step is
// min(stepMax, 0.5·free radius), so every step stays inside a free ball.
// With o.guide, the walks aim at a subgoal o.horizon ahead on the coarse route
// instead of the far goal. gradient(x, walks, target) may be async (Workers).
export async function planWos(prob, opts = {}) {
  const o = { walks: 1000, stepMax: 0.1, maxIters: 800, retries: 4, horizon: 0.6, horizonScale: 3, horizonMin: 0, smoothing: 0.6, ...opts };
  const x = Float64Array.from(prob.start);
  const path = [Float64Array.from(x)];
  const targets = [];
  let walksUsed = 0, jumps = 0, iters = 0, hits = 0, straight = 0, prevDir = null;
  const t0 = now();
  for (; iters < o.maxIters; iters++) {
    const dob = prob.obstacleDist(x);
    if (dob <= 1e-6) return result(false, 'terjepit di dekat rintangan');
    // The goal lies inside the free ball: the straight segment is free.
    if (dist(x, prob.goal) < dob) { path.push(Float64Array.from(prob.goal)); return result(true, 'sampai'); }
    const dir = new Float64Array(x.length);
    // Aim at the subgoal; if no walk reaches it (it sits behind a corner),
    // aim at a nearer one, then try more walks.
    let target = prob.goal, found = false;
    // the subgoal sits a few free-ball radii ahead, never more than o.horizon
    let H = Math.min(o.horizon, Math.max(o.horizonScale * dob, o.horizonMin));
    for (let r = 0; r <= o.retries && !found; r++) {
      target = o.guide ? o.guide.subgoal(x, H) : prob.goal;
      if (dist(x, target) < dob) {
        // target inside the free ball: its source term dominates, head straight to it
        for (let i = 0; i < x.length; i++) dir[i] = target[i] - x[i];
        straight++; found = true; break;
      }
      const g = await o.gradient(x, o.walks * (o.guide ? 1 + (r % 2) : 2 ** r), target);
      walksUsed += g.count * (o.antithetic === false ? 1 : 2);
      jumps += g.steps; hits += g.hits;
      if (norm(g.sum) > 0) { dir.set(g.sum); found = true; if (o.onGradient) o.onGradient(x, g, target); }
      else if (o.guide && r % 2 === 1) H /= 2;
    }
    targets.push(target);
    if (!found) return result(false, 'tidak ada walk yang sampai');
    // Low-pass the heading: the true field turns slowly, the noise does not.
    // Any heading is safe because the step stays inside the free ball.
    let dn = norm(dir);
    if (prevDir && o.smoothing > 0) {
      for (let i = 0; i < x.length; i++) dir[i] = o.smoothing * prevDir[i] + (1 - o.smoothing) * dir[i] / dn;
      dn = norm(dir);
    }
    prevDir = new Float64Array(x.length);
    for (let i = 0; i < x.length; i++) prevDir[i] = dir[i] / dn;
    const step = Math.min(o.stepMax, 0.5 * dob);
    for (let i = 0; i < x.length; i++) x[i] += (step * dir[i]) / dn;
    path.push(Float64Array.from(x));
    if (o.onStep) await o.onStep(path, target);
    if (o.shouldStop && o.shouldStop()) return result(false, 'dihentikan');
  }
  return result(false, 'batas iterasi');

  function result(ok, reason) {
    return { ok, reason, path, iters, walksUsed, jumps, hits, straight, targets, ms: now() - t0 };
  }
}

export function norm(v) { let s = 0; for (const a of v) s += a * a; return Math.sqrt(s); }
const now = () => (typeof performance !== 'undefined' ? performance.now() : Date.now());

// Single-thread planner (tests, benchmark, fallback without Workers).
export function planWosSync(prob, rng, opts = {}) {
  const gradient = (x, w, target) => estimateGradient(prob, x, w, rng, { c: opts.c, eps: opts.eps, maxSteps: opts.maxSteps, antithetic: opts.antithetic, stratified: opts.stratified, target });
  return planWos(prob, { ...opts, gradient });
}
