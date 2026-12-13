# wos-path-planner

Walk on Spheres path planning for robot arms and a hospital delivery robot, running in the browser.

**Live demo:** https://naenalie.github.io/wos-path-planner/ (interface in Bahasa Indonesia)

[![CI](https://github.com/naenalie/wos-path-planner/actions/workflows/ci.yml/badge.svg)](https://github.com/naenalie/wos-path-planner/actions/workflows/ci.yml)

This is an open implementation of the planner proposed by Cabral Muchacho and Pokorny in *Walk on Spheres for PDE-based Path Planning* (KTH, [arXiv:2406.01713](https://arxiv.org/abs/2406.01713), 2024). The paper released no code. Everything here is written from scratch in plain JavaScript, with no dependencies. It runs the random walks in parallel Web Workers and compares the result with grid A* and RRT-Connect on three scenes:

- **Lengan 2 sendi:** a two-joint arm that has to swing around a ball. This is close to the paper's own test.
- **Lengan 3 sendi ke rak obat:** a three-joint arm reaching into a medicine shelf past an IV pole. The configuration space is 3D.
- **Robot pengantar obat:** a 30 cm round robot carrying medicine from the pharmacy to a ward through 1.2 m doors.

In the demo you can drag obstacles, move the start or goal, switch the coarse guide off to watch the plain method stall, and replay each planner's motion.

## Results

Full benchmark: 5 seeds per random method, one CPU core, Node 22. Numbers are means over successful runs. The full table, including ablations, is in [`results/bench.md`](results/bench.md), and you can rerun it with `npm run bench`.

| Scene | Method | Success | Path length | Sharpest turn (rad) | Min. clearance (m) | Time (s) |
|---|---|---|---|---|---|---|
| 2-joint arm | **WoS + guide (this repo)** | 5/5 | 6.33 | **0.62** | **0.131** | 1.53 |
| | WoS, plain (paper) | 0/5 | – | – | – | – |
| | Grid A* | 1/1 | **4.33** | 0.77 | 0.001 | 0.03 |
| | RRT-Connect + shortcut | 5/5 | 5.40 | 1.21 | 0.042 | **0.003** |
| 3-joint arm | **WoS + guide (this repo)** | 5/5 | 6.96 | **0.68** | **0.088** | 8.82 |
| | WoS, plain (paper) | 0/5 | – | – | – | – |
| | Grid A* | 1/1 | **4.91** | 0.85 | 0.001 | 0.52 |
| | RRT-Connect + shortcut | 5/5 | 5.57 | 1.20 | 0.016 | **0.017** |
| Hospital floor | **WoS + guide (this repo)** | 5/5 | 36.95 | **0.65** | **0.114** | 0.66 |
| | WoS, plain (paper) | 0/5 | – | – | – | – |
| | Grid A* | 1/1 | **32.22** | 0.97 | 0.011 | 0.06 |
| | RRT-Connect + shortcut | 5/5 | 34.40 | 2.04 | 0.005 | 0.07 |

What this shows:

- **Clearance:** the WoS paths keep 3 to over 100 times more distance from obstacles than A* or RRT. That follows from the method: the potential is zero on every obstacle, so its gradient points away from them.
- **Corners:** the WoS paths have the gentlest sharpest turn in every scene.
- **Cost:** they are 15 to 46% longer than A* and much slower. The 3-joint arm takes about 9 s on one core, and the demo splits the walks across workers.
- **Plain method:** the paper's method does not reach the goal in any of these scenes. See the next section.

Ablations, also in `results/bench.md`:

- **Stratified directions plus heading smoothing** cut total turning by 3 to 4 times (lengan-3: 130 → 31 rad) and shorten the path by 6 to 25%.
- **The per-link Lipschitz bound** gives a larger safe ball than the paper's global bound (tested on random configurations), but in these scenes the planner's path barely changes. I report it as a safe refinement, not a win.

## Research notes

### Background

Classic planners either discretise the space (A*, potential fields on grids) or sample it (RRT, PRM). The harmonic-function approach (Connolly & Grupen, 1993) instead solves Laplace's equation with the goal as a source and obstacles as sinks. The solution has no local minima, so gradient ascent always reaches the goal. The drawback is that solving a PDE on a grid grows exponentially with the number of joints.

Walk on Spheres (Muller, 1956; brought into graphics by Sawhney & Crane, 2020) estimates a PDE solution at a single point with random walks that jump across the largest empty ball. It needs no grid and no mesh, only a distance to the nearest obstacle. Cabral Muchacho and Pokorny combine the two ideas: they solve the screened Poisson equation

```
Δu − c·u = −δ(q − goal)   in free configuration space,   u = 0 on obstacles and joint limits
```

pointwise with WoS, and follow ∇u. For a robot arm, the distance in joint space comes from the workspace distance of each link divided by a Lipschitz constant of forward kinematics.

### What already exists, and how this differs

I searched before building:

- **GitHub:** repositories and code for "walk on spheres path planning", "walk on spheres robot", "WoS laplace planner" and similar.
- **Web:** general search, YouTube and Reddit.
- **Papers:** arXiv and PubMed Central.
- **Indonesian campus repositories:** `site:ac.id`.
- **Other languages:** Chinese and Japanese queries.

Here is what turned up:

| Found | What it is | Difference |
|---|---|---|
| The paper (arXiv:2406.01713) | Python and NumPy, 2-joint arm, qualitative results | No code released. No baseline comparison. |
| Generic WoS solvers (zombie, wosx, small browser demos) | Solve PDEs on geometry | Not path planners. |
| idiap/diffused_fields | WoS diffusion on point clouds for manipulation | No configuration-space path planning. |
| PMC12390310 (2025) | Harmonic fields with WoS for mobile-robot exploration | MATLAB, no code. |

I found no open, runnable implementation of WoS path planning. This repository adds four things:

- the planner in the browser, with parallel workers;
- a 3-joint arm and a floor-plan robot, besides the paper's 2-joint case;
- a quantitative comparison with A* and RRT-Connect;
- a fix for the failure described next.

### The narrow-passage failure

Following the paper exactly, I ran 20,000 walks from the start of each scene. **Not one ever came close enough to the goal to collect any value**, in all three scenes. The estimate of u at the start is about 10⁻⁷ of its peak for the 2-joint arm. For the hospital, the walk has to pass several 0.6 m-wide doors (once the robot's radius is subtracted), and a back-of-envelope estimate puts u near 10⁻⁷⁶. With every walk returning zero, the gradient is zero and the robot cannot move. The paper itself lists narrow passages as an open problem.

I tried two unbiased variance-reduction schemes before settling on a guide:

| Scheme | 2-joint arm | 3-joint arm | Hospital |
|---|---|---|---|
| Importance splitting along coarse geodesic distance | 98/2000 hits | 0 | 0 |
| Guided sphere sampling (resampled importance sampling with a defensive mix) | up to 1436/2000 hits, about 10 s per step | 0 | 20/2000 |

Neither was usable, and both were removed.

### Method used here

```mermaid
flowchart LR
    S[Scene JSON] --> P[Problem: FK, collision, safe radius]
    P --> G[Coarse guide: Dijkstra on a small grid, clearance-weighted]
    G -->|subgoal H ahead| W
    P --> W[WoS gradient at q]
    W -->|split walks| K1[Worker 1]
    W --> K2[Worker 2]
    W --> K3[Worker n]
    K1 & K2 & K3 -->|partial sums| M[Merge]
    M --> D[Smoothed heading]
    D --> Q[Step inside the free ball]
    Q -->|repeat| G
    Q --> R[Path, metrics, drawing]
```

1. **Safe radius.** For the arm, each link's workspace clearance is divided by its own Lipschitz constant K_j = sqrt(Σ_{i≤j} (chain length from joint i to the end of link j)²). The paper uses one global constant for the whole arm. Since K_j ≤ K_global, the free ball is never smaller. A property test checks 3,000 random configurations per scene and bound, and finds no collision inside the ball.
2. **Coarse guide.** Dijkstra from the goal on a 64² grid (2D) or a 32³ grid (3D). Edge costs grow as clearance shrinks, so the route stays in the middle of gaps. The guide only proposes a moving subgoal placed exactly H along the coarse route, where H is about 3 free-ball radii. It never sets the path itself.
3. **Local WoS field.** The source moves to that subgoal. The gradient is estimated with the mean-value property on the free sphere around q, using antithetic pairs (ν and −ν). The directions are stratified: evenly spaced on a circle in 2D, a randomly rotated Fibonacci half-sphere in 3D. If no walk reaches the subgoal, the planner alternates between doubling the walks and halving H.
4. **Step.** The heading is low-pass filtered (0.6 old + 0.4 new). Any heading is safe because the step, min(step_max, ½·radius), stays inside the free ball. When the goal is inside the ball, the robot moves straight to it.
5. **Baselines.** Grid A* uses 3ⁿ−1 neighbours and checks every edge by sampling. This matters: without edge checks, A* cut corners through the shelf and through walls. RRT-Connect has an optional shortcut pass.

### Evaluation

Metrics are computed in `core/metrics.js`:

- **Length:** in configuration space.
- **Turning:** total and sharpest, after resampling every 0.05.
- **Clearance:** the smallest workspace distance from the robot to an obstacle along the path.
- **Collision check:** sampled every 0.005.
- **Time:** wall-clock.

Tests (`npm test`, 25 cases) cover:

- Bessel functions, ball Green's functions and screening factors against closed forms;
- the WoS estimate against the exact solution in a disk (Laplace) and in a 3D ball (screened Poisson);
- gradient direction;
- the safe-ball property for both Lipschitz bounds;
- each planner on each scene, which must return a collision-free path from start to goal.

### Limits

- **Simplified world:** the arms are planar and the obstacles are circles and boxes. The planner core only needs `obstacleDist` and `collides`, so other robots can be plugged in.
- **Slow:** much slower than sampling planners. It is a study of the method, not a replacement for RRT on a real robot.
- **Untested in the browser:** speed has not been measured across browsers, and the worker split is not part of the benchmark.

## Run it

```bash
npm test            # 25 tests, about 15 s
npm run bench       # full benchmark, about 2 minutes, writes results/
npm run serve       # then open http://localhost:8080
```

There is no build step and no dependencies. You need Node 20 or newer for the tests, and a browser with module workers for the demo.

## Layout

```
core/         planner code, shared by Node and the browser
  wos.js        walks, Green's functions, gradient, planner loop
  guide.js      coarse Dijkstra guide and subgoal
  problems.js   arm and floor-plan problems, Lipschitz bounds
  scenes.js     the three scenes
  grid-astar.js, rrt.js, metrics.js, geometry.js, rng.js
web/          page script, worker pool, styles
tests/        node:test suites
scripts/      benchmark
results/      benchmark output
```

## Credit

The method is by J. A. Cabral Muchacho and F. T. Pokorny, *Walk on Spheres for PDE-based Path Planning*, arXiv:2406.01713 (2024). This code is an independent implementation, not affiliated with the authors. It is released under the MIT license.
