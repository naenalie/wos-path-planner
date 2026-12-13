// 2D shapes used as obstacles in the robot's workspace.
// circle: {type:'circle', x, y, r}
// box:    {type:'box', x, y, w, h}   (x, y = lower-left corner, axis aligned)

export function pointDist(px, py, o) {
  if (o.type === 'circle') return Math.hypot(px - o.x, py - o.y) - o.r;
  // signed distance to an axis-aligned box
  const cx = o.x + o.w / 2, cy = o.y + o.h / 2;
  const dx = Math.abs(px - cx) - o.w / 2, dy = Math.abs(py - cy) - o.h / 2;
  const ox = Math.max(dx, 0), oy = Math.max(dy, 0);
  return Math.hypot(ox, oy) + Math.min(Math.max(dx, dy), 0);
}

function pointSegDist(px, py, ax, ay, bx, by) {
  const vx = bx - ax, vy = by - ay;
  const L = vx * vx + vy * vy;
  let t = L > 0 ? ((px - ax) * vx + (py - ay) * vy) / L : 0;
  t = t < 0 ? 0 : t > 1 ? 1 : t;
  return Math.hypot(px - (ax + t * vx), py - (ay + t * vy));
}

// Does segment a-b touch the box? (Liang-Barsky clipping)
function segHitsBox(ax, ay, bx, by, o) {
  let t0 = 0, t1 = 1;
  const dx = bx - ax, dy = by - ay;
  const p = [-dx, dx, -dy, dy];
  const q = [ax - o.x, o.x + o.w - ax, ay - o.y, o.y + o.h - ay];
  for (let i = 0; i < 4; i++) {
    if (p[i] === 0) { if (q[i] < 0) return false; continue; }
    const r = q[i] / p[i];
    if (p[i] < 0) { if (r > t1) return false; if (r > t0) t0 = r; }
    else { if (r < t0) return false; if (r < t1) t1 = r; }
  }
  return true;
}

// Distance from segment a-b to an obstacle (0 or less when they touch).
export function segDist(ax, ay, bx, by, o) {
  if (o.type === 'circle') return pointSegDist(o.x, o.y, ax, ay, bx, by) - o.r;
  if (segHitsBox(ax, ay, bx, by, o)) {
    return Math.min(pointDist(ax, ay, o), pointDist(bx, by, o), 0);
  }
  let d = Math.min(pointDist(ax, ay, o), pointDist(bx, by, o));
  const xs = [o.x, o.x + o.w], ys = [o.y, o.y + o.h];
  for (const x of xs) for (const y of ys) d = Math.min(d, pointSegDist(x, y, ax, ay, bx, by));
  return d;
}
