// Seeded random numbers (mulberry32) so every run and test can be repeated.
export function makeRng(seed = 1) {
  let a = seed >>> 0;
  const next = () => {
    a = (a + 0x6d2b79f5) >>> 0;
    let t = a;
    t = Math.imul(t ^ (t >>> 15), t | 1);
    t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
    return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
  };
  let spare = null;
  const gauss = () => {
    if (spare !== null) { const s = spare; spare = null; return s; }
    let u = 0, v = 0;
    while (u === 0) u = next();
    v = next();
    const m = Math.sqrt(-2 * Math.log(u));
    spare = m * Math.sin(2 * Math.PI * v);
    return m * Math.cos(2 * Math.PI * v);
  };
  return { next, gauss };
}

// Uniform direction on the unit sphere in n dimensions, written into out.
export function randomDirection(rng, n, out = new Float64Array(n)) {
  let s = 0;
  for (let i = 0; i < n; i++) { const g = rng.gauss(); out[i] = g; s += g * g; }
  s = Math.sqrt(s) || 1;
  for (let i = 0; i < n; i++) out[i] /= s;
  return out;
}

// m directions spread evenly over a half-sphere, then turned by one random
// rotation (stratified sampling). Paired with their opposites they cover the
// whole sphere evenly, which cuts the noise of the gradient estimate.
export function stratifiedDirections(rng, n, m) {
  const out = [];
  if (n === 2) {
    const t0 = rng.next() * Math.PI;
    for (let k = 0; k < m; k++) { const t = t0 + (Math.PI * (k + rng.next())) / m; out.push(Float64Array.of(Math.cos(t), Math.sin(t))); }
    return out;
  }
  if (n === 3) {
    // Fibonacci points on the upper half-sphere
    const golden = Math.PI * (3 - Math.sqrt(5));
    const Rm = randomRotation3(rng);
    for (let k = 0; k < m; k++) {
      const z = 1 - (k + 0.5) / m; // (0,1]
      const r = Math.sqrt(1 - z * z), phi = k * golden;
      const v = [r * Math.cos(phi), r * Math.sin(phi), z];
      out.push(Float64Array.of(
        Rm[0] * v[0] + Rm[1] * v[1] + Rm[2] * v[2],
        Rm[3] * v[0] + Rm[4] * v[1] + Rm[5] * v[2],
        Rm[6] * v[0] + Rm[7] * v[1] + Rm[8] * v[2]));
    }
    return out;
  }
  for (let k = 0; k < m; k++) out.push(randomDirection(rng, n));
  return out;
}

// Uniform random 3D rotation from a random unit quaternion.
function randomRotation3(rng) {
  let a = rng.gauss(), b = rng.gauss(), c = rng.gauss(), d = rng.gauss();
  const s = Math.hypot(a, b, c, d); a /= s; b /= s; c /= s; d /= s;
  return [
    1 - 2 * (c * c + d * d), 2 * (b * c - a * d), 2 * (b * d + a * c),
    2 * (b * c + a * d), 1 - 2 * (b * b + d * d), 2 * (c * d - a * b),
    2 * (b * d - a * c), 2 * (c * d + a * b), 1 - 2 * (b * b + c * c),
  ];
}
