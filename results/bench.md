# Benchmark results

Full run, 5 seeds per random method, Node v22.23.5, 2026-12-13.
Length is in configuration space (radians for arms, metres for the floor plan). Turning is measured after resampling the path every 0.05. Clearance is the smallest distance in the workspace between the robot and an obstacle along the path. Means are over successful runs.

## Lengan 2 sendi (`lengan-2`)

Plain walks from the start that ever reach the goal: 0 of 20000. Coarse guide build: 22 ms.

| Method | Success | Length | Total turning (rad) | Sharpest turn (rad) | Min clearance | Time (ms) |
|---|---|---|---|---|---|---|
| WoS + guide (ours) | 5/5 | 6.33 | 14.1 | 0.62 | 0.131 | 1530 |
| WoS + guide, no stratified dirs / smoothing | 5/5 | 7.20 | 61.9 | 2.66 | 0.131 | 1945 |
| WoS + guide, global Lipschitz bound (paper) | 5/5 | 6.23 | 15.0 | 0.65 | 0.131 | 1503 |
| WoS, no guide (paper method) | 0/5 | - | - | - | - | 62 |
| Grid A* | 1/1 | 4.33 | 4.6 | 0.77 | 0.001 | 26 |
| RRT-Connect | 5/5 | 6.70 | 25.1 | 1.51 | 0.008 | 2 |
| RRT-Connect + shortcut | 5/5 | 5.40 | 2.8 | 1.21 | 0.042 | 3 |

## Lengan 3 sendi ke rak obat (`lengan-3`)

Plain walks from the start that ever reach the goal: 0 of 20000. Coarse guide build: 118 ms.

| Method | Success | Length | Total turning (rad) | Sharpest turn (rad) | Min clearance | Time (ms) |
|---|---|---|---|---|---|---|
| WoS + guide (ours) | 5/5 | 6.96 | 31.2 | 0.68 | 0.088 | 8819 |
| WoS + guide, no stratified dirs / smoothing | 5/5 | 9.24 | 130.3 | 2.80 | 0.083 | 12482 |
| WoS + guide, global Lipschitz bound (paper) | 5/5 | 7.71 | 35.6 | 0.78 | 0.141 | 9598 |
| WoS, no guide (paper method) | 0/5 | - | - | - | - | 344 |
| Grid A* | 1/1 | 4.91 | 4.5 | 0.85 | 0.001 | 516 |
| RRT-Connect | 5/5 | 7.96 | 37.3 | 1.81 | 0.003 | 7 |
| RRT-Connect + shortcut | 5/5 | 5.57 | 3.7 | 1.20 | 0.016 | 17 |

## Robot pengantar obat di denah rumah sakit (`rumah-sakit`)

Plain walks from the start that ever reach the goal: 0 of 20000. Coarse guide build: 12 ms.

| Method | Success | Length | Total turning (rad) | Sharpest turn (rad) | Min clearance | Time (ms) |
|---|---|---|---|---|---|---|
| WoS + guide (ours) | 5/5 | 36.95 | 33.2 | 0.65 | 0.114 | 663 |
| WoS + guide, no stratified dirs / smoothing | 5/5 | 39.51 | 96.8 | 2.82 | 0.083 | 723 |
| WoS + guide, global Lipschitz bound (paper) | 5/5 | 36.95 | 33.2 | 0.65 | 0.114 | 650 |
| WoS, no guide (paper method) | 0/5 | - | - | - | - | 23 |
| Grid A* | 1/1 | 32.22 | 22.9 | 0.97 | 0.011 | 62 |
| RRT-Connect | 5/5 | 40.05 | 98.0 | 1.51 | 0.001 | 50 |
| RRT-Connect + shortcut | 5/5 | 34.40 | 14.3 | 2.04 | 0.005 | 69 |
