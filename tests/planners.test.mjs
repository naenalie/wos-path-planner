import { test } from 'node:test';
import assert from 'node:assert/strict';
import { makeProblem } from '../core/problems.js';
import { scenes } from '../core/scenes.js';
import { planWosSync } from '../core/wos.js';
import { buildGuide } from '../core/guide.js';
import { planAstar } from '../core/grid-astar.js';
import { planRrt } from '../core/rrt.js';
import { collisionFree, pathLength } from '../core/metrics.js';
import { makeRng } from '../core/rng.js';

const settings = {
  'lengan-2': { walks: 200, stepMax: 0.08, horizon: 0.8 },
  'lengan-3': { walks: 300, stepMax: 0.08, horizon: 0.8 },
  'rumah-sakit': { walks: 300, stepMax: 0.4, horizon: 4 },
};

for (const id of Object.keys(scenes)) {
  const p = makeProblem(scenes[id]);
  const ends = (path) => {
    assert.deepEqual(Array.from(path[0]), Array.from(p.start));
    assert.deepEqual(Array.from(path[path.length - 1]), Array.from(p.goal));
  };
  test(`A* finds a collision-free path (${id})`, () => {
    const r = planAstar(p); assert.ok(r.ok, r.reason); ends(r.path); assert.ok(collisionFree(p, r.path));
  });
  test(`RRT-Connect + shortcut finds a collision-free path (${id})`, () => {
    const r = planRrt(p, makeRng(1), { shortcut: true }); assert.ok(r.ok, r.reason); ends(r.path); assert.ok(collisionFree(p, r.path));
  });
  test(`guided Walk on Spheres reaches the goal (${id})`, async () => {
    const r = await planWosSync(p, makeRng(1), { ...settings[id], guide: buildGuide(p), maxIters: 3000 });
    assert.ok(r.ok, r.reason); ends(r.path); assert.ok(collisionFree(p, r.path));
    assert.ok(pathLength(r.path) < 3 * pathLength(planAstar(p).path));
  });
}

test('the guide subgoal lies at most H ahead and on free cells', () => {
  const p = makeProblem(scenes['rumah-sakit']);
  const g = buildGuide(p);
  for (const H of [0.5, 2, 5]) {
    const s = g.subgoal(p.start, H);
    const d = Math.hypot(s[0] - p.start[0], s[1] - p.start[1]);
    assert.ok(d <= H + 1e-9);
    assert.ok(!p.collides(s));
  }
  const near = Float64Array.of(p.goal[0] - 0.1, p.goal[1]);
  assert.deepEqual(Array.from(g.subgoal(near, 5)), Array.from(p.goal));
});
