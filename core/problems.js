// A planning problem is built from a plain JSON spec so the same problem can be
// rebuilt inside Web Workers. Every problem gives the planners:
//   dim, lower, upper, start, goal, goalR
//   obstacleDist(q)  conservative distance in configuration space to the nearest
//                    obstacle or joint limit (a ball of this radius around q is free)
//   collides(q)      exact collision test
//   clearance(q)     exact distance in the workspace to the nearest obstacle
import { pointDist, segDist } from './geometry.js';

export function makeProblem(spec) {
  if (spec.kind === 'arm') return makeArmProblem(spec);
  if (spec.kind === 'point') return makePointProblem(spec);
  throw new Error('jenis masalah tidak dikenal: ' + spec.kind);
}

function limitDist(q, lower, upper) {
  let d = Infinity;
  for (let i = 0; i < q.length; i++) d = Math.min(d, q[i] - lower[i], upper[i] - q[i]);
  return d;
}

// Joint positions of a planar serial arm. Angles are relative to the previous link.
export function forwardKinematics(spec, q) {
  const pts = [[spec.base[0], spec.base[1]]];
  let x = spec.base[0], y = spec.base[1], a = 0;
  for (let i = 0; i < spec.lengths.length; i++) {
    a += q[i];
    x += spec.lengths[i] * Math.cos(a);
    y += spec.lengths[i] * Math.sin(a);
    pts.push([x, y]);
  }
  return pts;
}

// Lipschitz constants that turn a workspace distance into a safe radius in joint space.
// global: the bound used in the paper, K = sqrt(sum_n (lever of joint n to the tip)^2).
// perLink: link j only moves with joints 1..j, and joint i moves it by at most the
// chain length from joint i to the end of link j, so K_j only sums those levers.
export function lipschitz(lengths) {
  const N = lengths.length;
  const perLink = [];
  for (let j = 0; j < N; j++) {
    let s = 0;
    for (let i = 0; i <= j; i++) {
      let lever = 0;
      for (let k = i; k <= j; k++) lever += lengths[k];
      s += lever * lever;
    }
    perLink.push(Math.sqrt(s));
  }
  return { global: perLink[N - 1], perLink };
}

function makeArmProblem(spec) {
  const N = spec.lengths.length;
  const th = spec.thickness ?? 0;
  const K = lipschitz(spec.lengths);
  const mode = spec.lipschitz ?? 'link';
  const obs = spec.obstacles;
  const linkClear = (q, out = new Float64Array(N)) => {
    const p = forwardKinematics(spec, q);
    for (let j = 0; j < N; j++) {
      let d = Infinity;
      for (const o of obs) d = Math.min(d, segDist(p[j][0], p[j][1], p[j + 1][0], p[j + 1][1], o));
      out[j] = d - th;
    }
    return out;
  };
  const tmp = new Float64Array(N);
  return {
    spec, dim: N, lower: spec.lower, upper: spec.upper,
    start: Float64Array.from(spec.start), goal: Float64Array.from(spec.goal),
    goalR: spec.goalR ?? 0.05,
    obstacleDist(q) {
      linkClear(q, tmp);
      let r = Infinity;
      if (mode === 'global') {
        let m = Infinity;
        for (let j = 0; j < N; j++) m = Math.min(m, tmp[j]);
        r = m / K.global;
      } else {
        for (let j = 0; j < N; j++) r = Math.min(r, tmp[j] / K.perLink[j]);
      }
      return Math.min(r, limitDist(q, spec.lower, spec.upper));
    },
    collides(q) {
      if (limitDist(q, spec.lower, spec.upper) < 0) return true;
      linkClear(q, tmp);
      for (let j = 0; j < N; j++) if (tmp[j] <= 0) return true;
      return false;
    },
    clearance(q) {
      linkClear(q, tmp);
      let m = Infinity;
      for (let j = 0; j < N; j++) m = Math.min(m, tmp[j]);
      return m;
    },
    fk: (q) => forwardKinematics(spec, q),
  };
}

// A round robot moving on a floor plan: configuration space is the floor itself,
// shrunk by the robot's radius.
function makePointProblem(spec) {
  const r = spec.radius ?? 0;
  const b = spec.bounds;
  const lower = [b.x0, b.y0], upper = [b.x1, b.y1];
  const wallDist = (q) => {
    let d = Infinity;
    for (const o of spec.obstacles) d = Math.min(d, pointDist(q[0], q[1], o));
    return d - r;
  };
  return {
    spec, dim: 2, lower, upper,
    start: Float64Array.from(spec.start), goal: Float64Array.from(spec.goal),
    goalR: spec.goalR ?? 0.3,
    obstacleDist(q) { return Math.min(wallDist(q), limitDist(q, lower, upper) - r); },
    collides(q) { return this.obstacleDist(q) <= 0; },
    clearance(q) { return wallDist(q); },
  };
}
