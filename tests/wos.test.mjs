import { test } from 'node:test';
import assert from 'node:assert/strict';
import { ballGreen, screenFactor, besselI0, besselK0, walk, makeScratch, defaults, estimateGradient } from '../core/wos.js';
import { makeRng, stratifiedDirections } from '../core/rng.js';

const close = (a, b, tol, msg) => assert.ok(Math.abs(a - b) <= tol, `${msg ?? ''} ${a} vs ${b}`);

// A disk or ball of radius 1 with the source at its centre. Its Green's function
// is known in closed form, so the walk estimate can be checked against it.
const ball = (n) => ({
  dim: n, goal: new Float64Array(n),
  obstacleDist: (q) => { let s = 0; for (const v of q) s += v * v; return 1 - Math.sqrt(s); },
});

test('Bessel functions match tabulated values', () => {
  close(besselI0(1), 1.2660658, 1e-6);
  close(besselI0(5), 27.239872, 1e-4);
  close(besselK0(1), 0.4210244, 1e-6);
  close(besselK0(3), 0.0347395, 1e-6);
});

test('screen factor is 1/I0 in 2D and x/sinh(x) in 3D', () => {
  assert.equal(screenFactor(2, 0, 1), 1);
  close(screenFactor(2, 4, 1), 1 / besselI0(2), 1e-6);
  close(screenFactor(3, 9, 0.5), 1.5 / Math.sinh(1.5), 1e-12);
});

test('ball Green\'s functions vanish on the sphere and match closed forms', () => {
  for (const n of [2, 3, 4]) for (const c of [0, 2]) assert.equal(ballGreen(n, c, 1, 1), 0);
  close(ballGreen(2, 0, 0.5, 1), Math.log(2) / (2 * Math.PI), 1e-12);
  close(ballGreen(3, 0, 0.5, 1), (2 - 1) / (4 * Math.PI), 1e-12);
  const k = 2;
  close(ballGreen(3, 4, 0.5, 1), Math.sinh(k * 0.5) / (4 * Math.PI * 0.5 * Math.sinh(k)), 1e-12);
});

test('walk estimate matches the exact solution in a disk (Laplace)', () => {
  const p = ball(2), rng = makeRng(7), sc = makeScratch(2);
  const x0 = Float64Array.of(0.5, 0);
  let s = 0; const N = 20000;
  for (let i = 0; i < N; i++) s += walk(p, x0, rng, { ...defaults }, sc).value;
  close(s / N, Math.log(2) / (2 * Math.PI), 0.004, 'u(0.5)');
});

test('walk estimate matches the exact solution in a 3D ball (screened Poisson)', () => {
  const p = ball(3), rng = makeRng(3), sc = makeScratch(3);
  const x0 = Float64Array.of(0, 0.5, 0), c = 4, k = 2;
  let s = 0; const N = 20000;
  for (let i = 0; i < N; i++) s += walk(p, x0, rng, { ...defaults, c }, sc).value;
  const exact = Math.sinh(k * 0.5) / (4 * Math.PI * 0.5 * Math.sinh(k));
  close(s / N, exact, 0.08 * exact, 'u(0.5)');
});

test('gradient estimate points toward the source', () => {
  const p = ball(2);
  for (const stratified of [false, true]) {
    const g = estimateGradient(p, Float64Array.of(0.5, 0.1), 2000, makeRng(1), { stratified });
    const nrm = Math.hypot(g.sum[0], g.sum[1]);
    const dir = [-0.5, -0.1].map((v) => v / Math.hypot(0.5, 0.1));
    assert.ok((g.sum[0] * dir[0] + g.sum[1] * dir[1]) / nrm > 0.95);
  }
});

test('stratified directions are unit vectors', () => {
  const rng = makeRng(2);
  for (const n of [2, 3]) for (const v of stratifiedDirections(rng, n, 50)) close(Math.hypot(...v), 1, 1e-9);
});
