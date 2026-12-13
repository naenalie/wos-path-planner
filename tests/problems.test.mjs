import { test } from 'node:test';
import assert from 'node:assert/strict';
import { makeProblem, forwardKinematics, lipschitz } from '../core/problems.js';
import { scenes } from '../core/scenes.js';
import { makeRng, randomDirection } from '../core/rng.js';

test('forward kinematics of a planar arm', () => {
  const p = forwardKinematics({ base: [0, 0], lengths: [1, 1] }, [0, Math.PI / 2]);
  assert.ok(Math.abs(p[2][0] - 1) < 1e-12 && Math.abs(p[2][1] - 1) < 1e-12);
});

test('per-link Lipschitz constants never exceed the global one', () => {
  const K = lipschitz([0.9, 0.7, 0.5]);
  for (const k of K.perLink) assert.ok(k <= K.global + 1e-12);
  assert.ok(Math.abs(K.global - Math.hypot(2.1, 1.2, 0.5)) < 1e-12);
});

test('every scene has a free start and goal', () => {
  for (const id of Object.keys(scenes)) {
    const p = makeProblem(scenes[id]);
    assert.ok(!p.collides(p.start), id + ' start');
    assert.ok(!p.collides(p.goal), id + ' goal');
  }
});

// The safe ball is what makes Walk on Spheres correct: any configuration
// within obstacleDist(q) of q must be collision-free.
for (const mode of ['link', 'global']) for (const id of ['lengan-2', 'lengan-3']) {
  test(`safe ball holds (${id}, ${mode} bound)`, () => {
    const p = makeProblem({ ...scenes[id], lipschitz: mode });
    const rng = makeRng(11);
    const q = new Float64Array(p.dim), dq = new Float64Array(p.dim), y = new Float64Array(p.dim);
    let tested = 0;
    while (tested < 3000) {
      for (let i = 0; i < p.dim; i++) q[i] = p.lower[i] + rng.next() * (p.upper[i] - p.lower[i]);
      const r = p.obstacleDist(q);
      if (!(r > 0)) continue;
      randomDirection(rng, p.dim, dq);
      const s = r * Math.cbrt(rng.next()) * 0.999;
      for (let i = 0; i < p.dim; i++) y[i] = q[i] + s * dq[i];
      assert.ok(!p.collides(y), `violation at ${q} -> ${y}`);
      tested++;
    }
  });
}

test('per-link bound gives a larger safe ball than the global bound', () => {
  const a = makeProblem(scenes['lengan-3']), b = makeProblem({ ...scenes['lengan-3'], lipschitz: 'global' });
  const rng = makeRng(5); const q = new Float64Array(3);
  let bigger = 0, n = 0;
  for (let k = 0; k < 2000; k++) {
    for (let i = 0; i < 3; i++) q[i] = a.lower[i] + rng.next() * (a.upper[i] - a.lower[i]);
    const ra = a.obstacleDist(q), rb = b.obstacleDist(q);
    if (rb <= 0) continue;
    assert.ok(ra >= rb - 1e-12); n++; if (ra > rb * 1.01) bigger++;
  }
  assert.ok(bigger / n > 0.3);
});
