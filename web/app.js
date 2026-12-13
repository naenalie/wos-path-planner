// Page logic: draws the scenes, runs the planners and fills the result table.
import { makeProblem } from '../core/problems.js';
import { scenes, cloneScene } from '../core/scenes.js';
import { planWos, estimateGradient, mergeGradients } from '../core/wos.js';
import { buildGuide } from '../core/guide.js';
import { planAstar } from '../core/grid-astar.js';
import { planRrt } from '../core/rrt.js';
import { summarize, resample } from '../core/metrics.js';
import { makeRng, randomDirection } from '../core/rng.js';

const $ = (id) => document.getElementById(id);
const css = (v) => getComputedStyle(document.documentElement).getPropertyValue(v).trim();
const COLORS = { wos: css('--wos'), astar: css('--astar'), rrt: css('--rrt'), ink: css('--ink'), soft: css('--soft') };
const NAMES = { wos: 'Walk on Spheres', astar: 'A* grid', rrt: 'RRT-Connect + pemangkasan' };

// Per-scene planner settings (same as the benchmark).
const BASE = {
  'lengan-2': { walks: 200, stepMax: 0.08, horizon: 0.8 },
  'lengan-3': { walks: 300, stepMax: 0.08, horizon: 0.8 },
  'rumah-sakit': { walks: 300, stepMax: 0.4, horizon: 4 },
};
const NOTES = {
  'lengan-2': 'Lengan dua sendi harus memutar melewati bola di atasnya untuk sampai ke pose tujuan (garis putus-putus). Ini adegan yang mirip dengan uji di makalah. Kanan: peta sudut kedua sendi, hitam berarti bertabrakan. Klik peta untuk memindahkan tujuan, atau seret bola di kiri.',
  'lengan-3': 'Lengan tiga sendi mengambil obat dari rak, melewati tiang infus dan menghindari meja. Ruang konfigurasinya tiga dimensi, jadi panel kanan menampilkan irisan pada sudut sendi ketiga.',
  'rumah-sakit': 'Robot bundar (jari-jari 30 cm) membawa obat dari farmasi ke ruang rawat 4. Pintunya hanya selebar 1,2 m. Kanan: jarak menuju tujuan menurut peta kasar. Klik denah untuk memindahkan tujuan.',
};

const state = {
  sceneId: 'lengan-2', spec: cloneScene('lengan-2'), prob: null, guide: null,
  paths: {}, stats: {}, cur: null, target: null, walkTrace: null,
  running: false, stop: false, edit: 'goal', dragging: null, cimg: null, cimgSlice: null,
  play: 1, playWho: 'wos', playing: false,
};

// ---------- worker pool ----------
const pool = { workers: [], pending: new Map(), seq: 1 };
async function startPool() {
  const n = Math.max(1, Math.min(8, (navigator.hardwareConcurrency || 4) - 1));
  try {
    for (let i = 0; i < n; i++) {
      const w = new Worker(new URL('./worker.js', import.meta.url), { type: 'module' });
      w.onmessage = (e) => {
        const p = pool.pending.get(e.data.id); if (!p) return;
        pool.pending.delete(e.data.id);
        e.data.error ? p.reject(new Error(e.data.error)) : p.resolve(e.data.result);
      };
      pool.workers.push(w);
    }
    const ok = await Promise.race([call(0, { type: 'ping' }), new Promise((r) => setTimeout(() => r(null), 4000))]);
    if (ok !== 'pong') throw new Error('worker tidak menjawab');
  } catch {
    pool.workers.forEach((w) => w.terminate()); pool.workers = [];
  }
  initWorkers();
}
function call(i, msg) {
  const id = pool.seq++;
  return new Promise((resolve, reject) => { pool.pending.set(id, { resolve, reject }); pool.workers[i].postMessage({ ...msg, id }); });
}
function initWorkers() { for (const w of pool.workers) w.postMessage({ type: 'init', spec: state.spec }); }

// ---------- scene ----------
function loadScene(id, keepSpec = false) {
  state.sceneId = id;
  if (!keepSpec) state.spec = cloneScene(id);
  state.prob = makeProblem(state.spec);
  state.guide = null; state.paths = {}; state.stats = {}; state.cur = null; state.target = null; state.walkTrace = null;
  state.cimg = null; state.play = 1; $('play').value = 1000;
  document.querySelectorAll('[data-scene]').forEach((b) => b.setAttribute('aria-pressed', String(b.dataset.scene === id)));
  $('sceneNote').textContent = NOTES[id];
  const arm = state.spec.kind === 'arm';
  for (const cv of [work, cs]) cv.style.aspectRatio = arm ? '5 / 4.6' : '30 / 16';
  $('sliceRow').hidden = state.prob.dim !== 3;
  $('editRow').hidden = id === 'lengan-3';
  $('editHint').textContent = arm ? 'Seret bola merah untuk memindahkannya.' : '';
  $('workCap').textContent = arm ? 'Ruang kerja: lengan, rintangan, dan jejak ujung lengan' : 'Denah rumah sakit: jalur tiap metode dan satu contoh walk';
  $('cspaceCap').textContent = id === 'lengan-2' ? 'Ruang konfigurasi (sudut sendi 1 dan 2) dengan bola bebas dan satu contoh walk'
    : id === 'lengan-3' ? 'Irisan ruang konfigurasi pada sudut sendi 3' : 'Jarak ke tujuan menurut peta kasar (makin oranye makin jauh), garis putus-putus: rute kasar';
  if (state.prob.dim === 3) { state.slice = state.prob.start[2]; $('slice').value = state.slice; $('sliceOut').textContent = state.slice.toFixed(2); }
  initWorkers();
  renderTable(); draw();
  setStatus('Siap. Tekan Jalankan.');
}
function setStatus(t) { $('status').textContent = t; }

// ---------- planning ----------
let seedCounter = 1;
async function gradient(x, walks, target) {
  const c = +$('c').value;
  if (!pool.workers.length) return estimateGradient(state.prob, x, walks, makeRng(seedCounter++), { c, target });
  const P = pool.workers.length, per = Math.max(2, 2 * Math.ceil(walks / (2 * P)));
  const parts = await Promise.all(pool.workers.map((_, i) => call(i, { type: 'grad', x: Array.from(x), walks: per, target: Array.from(target), seed: seedCounter++, c })));
  return mergeGradients(parts.map((p) => ({ ...p, sum: Float64Array.from(p.sum) })));
}

async function run() {
  if (state.running) return;
  state.running = true; state.stop = false; setBusy(true);
  state.paths = {}; state.stats = {}; state.walkTrace = null; renderTable();
  const prob = state.prob;
  const useGuide = $('guide').checked;
  const t0 = performance.now();
  if (useGuide) { setStatus('Membuat peta kasar…'); await frame(); state.guide = buildGuide(prob); } else state.guide = null;
  const guideMs = performance.now() - t0;
  const rng = makeRng(77);
  let lastDraw = 0;
  setStatus('Walk on Spheres berjalan…');
  const res = await planWos(prob, {
    ...BASE[state.sceneId], walks: +$('walks').value, c: +$('c').value, guide: state.guide, maxIters: 3000,
    retries: useGuide ? 4 : 2, gradient,
    onStep: async (path, target) => {
      state.paths.wos = path; state.cur = path[path.length - 1]; state.target = target;
      const now = performance.now();
      if (now - lastDraw > 30) {
        state.walkTrace = traceWalk(prob, state.cur, target, rng);
        if ($('follow').checked && prob.dim === 3) setSlice(state.cur[2]);
        state.play = 1; draw(); lastDraw = now; await frame();
      }
    },
    shouldStop: () => state.stop,
  });
  res.ms += useGuide ? guideMs : 0;
  state.paths.wos = res.path; state.stats.wos = { ...summarize(prob, res), reason: res.reason, walks: res.walksUsed };
  state.cur = null; state.walkTrace = null;
  renderTable(); draw();
  const walkTxt = `${res.walksUsed.toLocaleString('id-ID')} walk`;
  setStatus(res.ok ? `WoS sampai dalam ${(res.ms / 1000).toFixed(1)} detik, ${walkTxt}${pool.workers.length ? `, dibagi ke ${pool.workers.length} worker` : ''}.`
    : `WoS berhenti: ${res.reason} (${walkTxt}).${useGuide ? '' : ' Coba nyalakan pemandu kasar.'}`);

  if ($('compare').checked && !state.stop) {
    for (const [key, type] of [['astar', 'astar'], ['rrt', 'rrt']]) {
      setStatus(`${NAMES[key]} berjalan…`); await frame();
      let r;
      if (pool.workers.length) { r = await call(0, { type, seed: 1 }); r.path = r.path.map((q) => Float64Array.from(q)); }
      else r = type === 'astar' ? planAstar(prob) : planRrt(prob, makeRng(1), { shortcut: true });
      state.paths[key] = r.path; state.stats[key] = { ...summarize(prob, r), reason: r.reason };
      renderTable(); draw();
    }
    setStatus(`${state.stats.wos.ok ? 'Selesai' : 'WoS gagal, pembanding selesai'}. Tekan Putar untuk melihat geraknya.`);
  }
  state.running = false; setBusy(false);
}
function setBusy(b) {
  $('run').disabled = b; $('stop').disabled = !b; $('reset').disabled = b;
  document.querySelectorAll('[data-scene], [data-edit]').forEach((x) => (x.disabled = b));
}
const frame = () => new Promise((r) => requestAnimationFrame(() => r()));

// One walk from x, recorded for drawing: the chain of free balls it jumps across.
function traceWalk(prob, x0, target, rng) {
  const n = prob.dim, x = Float64Array.from(x0), dir = new Float64Array(n), balls = [];
  for (let s = 0; s < 60; s++) {
    const R = prob.obstacleDist(x);
    balls.push({ x: Float64Array.from(x), R });
    if (R < 1e-3) break;
    let d = 0; for (let i = 0; i < n; i++) d += (x[i] - target[i]) ** 2;
    if (Math.sqrt(d) < R) { balls[balls.length - 1].hit = true; break; }
    randomDirection(rng, n, dir);
    for (let i = 0; i < n; i++) x[i] += R * dir[i];
  }
  return balls;
}

// ---------- drawing ----------
const work = $('work'), cs = $('cspace');
function fit(cv) {
  const r = cv.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
  const w = Math.round(r.width * dpr), h = Math.round(r.height * dpr);
  if (cv.width !== w || cv.height !== h) { cv.width = w; cv.height = h; }
  const ctx = cv.getContext('2d'); ctx.setTransform(1, 0, 0, 1, 0, 0);
  return { ctx, w, h, dpr };
}
// world box -> canvas transform keeping aspect
function view(box, w, h, pad = 12) {
  const sx = (w - 2 * pad) / (box[2] - box[0]), sy = (h - 2 * pad) / (box[3] - box[1]), s = Math.min(sx, sy);
  const ox = pad + (w - 2 * pad - s * (box[2] - box[0])) / 2, oy = pad + (h - 2 * pad - s * (box[3] - box[1])) / 2;
  return { s, X: (x) => ox + (x - box[0]) * s, Y: (y) => h - oy - (y - box[1]) * s, inv: (px, py) => [box[0] + (px - ox) / s, box[1] + (h - oy - py) / s] };
}
const workBox = () => state.spec.kind === 'arm' ? [-2.3, -2.3, 2.7, 2.3] : [state.spec.bounds.x0, state.spec.bounds.y0, state.spec.bounds.x1, state.spec.bounds.y1];
const cBox = () => [state.prob.lower[0], state.prob.lower[1], state.prob.upper[0], state.prob.upper[1]];

function shownPath(key) {
  const p = state.paths[key]; if (!p || p.length < 2) return p;
  if (state.play >= 1 || key !== state.playWho) return p;
  const rs = resample(p, state.spec.kind === 'arm' ? 0.01 : 0.05);
  return rs.slice(0, Math.max(1, Math.round(state.play * (rs.length - 1)) + 1));
}
function robotPose() {
  if (state.cur) return state.cur;
  const p = shownPath(state.playWho);
  if (p && p.length) return p[p.length - 1];
  return state.prob.start;
}

function drawObstacles(ctx, V, obs, dpr) {
  ctx.fillStyle = COLORS.ink;
  for (const o of obs) {
    if (o.type === 'circle') {
      ctx.beginPath(); ctx.arc(V.X(o.x), V.Y(o.y), o.r * V.s, 0, 2 * Math.PI);
      ctx.fillStyle = o.r < 0.7 && state.spec.kind === 'arm' ? '#c92a2a' : COLORS.ink; ctx.fill(); ctx.fillStyle = COLORS.ink;
    } else ctx.fillRect(V.X(o.x), V.Y(o.y + o.h), o.w * V.s, o.h * V.s);
  }
}
function polyline(ctx, pts, color, width, dash) {
  if (!pts || pts.length < 2) return;
  ctx.strokeStyle = color; ctx.lineWidth = width; ctx.setLineDash(dash || []); ctx.lineJoin = 'round'; ctx.lineCap = 'round';
  ctx.beginPath(); ctx.moveTo(pts[0][0], pts[0][1]); for (let i = 1; i < pts.length; i++) ctx.lineTo(pts[i][0], pts[i][1]); ctx.stroke(); ctx.setLineDash([]);
}
function drawArm(ctx, V, q, color, width, dash, dpr) {
  const p = state.prob.fk(q).map(([x, y]) => [V.X(x), V.Y(y)]);
  polyline(ctx, p, color, width, dash);
  if (!dash) { ctx.fillStyle = color; for (const [x, y] of p) { ctx.beginPath(); ctx.arc(x, y, 3.2 * dpr, 0, 2 * Math.PI); ctx.fill(); } }
}
function draw() {
  drawWork(); drawCspace();
}
function drawWork() {
  const { ctx, w, h, dpr } = fit(work);
  ctx.clearRect(0, 0, w, h);
  const V = view(workBox(), w, h, 10 * dpr);
  const sp = state.spec;
  if (sp.kind === 'arm') {
    drawObstacles(ctx, V, sp.obstacles, dpr);
    // end-effector traces
    for (const key of ['astar', 'rrt', 'wos']) {
      const p = shownPath(key); if (!p) continue;
      const tip = (q) => { const f = state.prob.fk(q); return [V.X(f[f.length - 1][0]), V.Y(f[f.length - 1][1])]; };
      const pts = resample(p, 0.02).map(tip);
      polyline(ctx, pts, COLORS[key], (key === 'wos' ? 2.5 : 1.6) * dpr);
    }
    drawArm(ctx, V, state.prob.goal, COLORS.wos, 2 * dpr, [6 * dpr, 5 * dpr], dpr);
    drawArm(ctx, V, state.prob.start, COLORS.soft, 1.2 * dpr, [2 * dpr, 4 * dpr], dpr);
    drawArm(ctx, V, robotPose(), COLORS.ink, 6 * dpr, null, dpr);
    ctx.fillStyle = COLORS.ink; ctx.fillRect(V.X(-0.12), V.Y(0), 0.24 * V.s, 0.12 * V.s);
  } else {
    ctx.font = `${12 * dpr}px system-ui, sans-serif`; ctx.fillStyle = COLORS.soft; ctx.textAlign = 'center';
    for (const l of sp.labels || []) ctx.fillText(l.t, V.X(l.x), V.Y(l.y));
    drawObstacles(ctx, V, sp.obstacles, dpr);
    if (state.walkTrace) drawBalls(ctx, V, state.walkTrace, dpr);
    for (const key of ['astar', 'rrt', 'wos']) {
      const p = shownPath(key); if (!p) continue;
      polyline(ctx, p.map((q) => [V.X(q[0]), V.Y(q[1])]), COLORS[key], (key === 'wos' ? 3 : 2) * dpr);
    }
    const r = sp.radius;
    const disk = (q, fill, stroke) => { ctx.beginPath(); ctx.arc(V.X(q[0]), V.Y(q[1]), r * V.s, 0, 2 * Math.PI); if (fill) { ctx.fillStyle = fill; ctx.fill(); } if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = 2 * dpr; ctx.stroke(); } };
    disk(state.prob.goal, null, COLORS.wos);
    disk(state.prob.start, null, COLORS.soft);
    disk(robotPose(), COLORS.ink, null);
    if (state.target && state.cur) mark(ctx, V.X(state.target[0]), V.Y(state.target[1]), dpr);
  }
}
function drawBalls(ctx, V, balls, dpr) {
  ctx.lineWidth = 1 * dpr;
  for (let i = 0; i < balls.length; i++) {
    const b = balls[i];
    ctx.strokeStyle = b.hit ? COLORS.wos : 'rgba(31,29,26,0.45)';
    ctx.beginPath(); ctx.arc(V.X(b.x[0]), V.Y(b.x[1]), Math.max(b.R * V.s, 0.5), 0, 2 * Math.PI); ctx.stroke();
  }
  polyline(ctx, balls.map((b) => [V.X(b.x[0]), V.Y(b.x[1])]), 'rgba(31,29,26,0.6)', 1 * dpr);
}
function mark(ctx, x, y, dpr) {
  ctx.strokeStyle = COLORS.wos; ctx.lineWidth = 2 * dpr; const s = 6 * dpr;
  ctx.beginPath(); ctx.moveTo(x - s, y); ctx.lineTo(x + s, y); ctx.moveTo(x, y - s); ctx.lineTo(x, y + s); ctx.stroke();
}

// collision image of the configuration space (or a slice of it)
function cImage(res) {
  const prob = state.prob, n = prob.dim;
  const key = n === 3 ? Math.round(state.slice * 20) / 20 : 0; // redraw the slice every 0.05 rad
  if (state.cimg && state.cimgSlice === key) return state.cimg;
  const off = document.createElement('canvas'); off.width = off.height = res;
  const g = off.getContext('2d'), img = g.createImageData(res, res);
  const q = new Float64Array(n); if (n === 3) q[2] = key;
  for (let j = 0; j < res; j++) for (let i = 0; i < res; i++) {
    q[0] = prob.lower[0] + ((i + 0.5) / res) * (prob.upper[0] - prob.lower[0]);
    q[1] = prob.upper[1] - ((j + 0.5) / res) * (prob.upper[1] - prob.lower[1]);
    const k = 4 * (j * res + i), hit = prob.collides(q);
    img.data[k] = hit ? 31 : 255; img.data[k + 1] = hit ? 29 : 255; img.data[k + 2] = hit ? 26 : 255; img.data[k + 3] = 255;
  }
  g.putImageData(img, 0, 0);
  state.cimg = off; state.cimgSlice = key;
  return off;
}
function guideImage() {
  const G = state.guide; if (!G) return null;
  const res = G.res, off = document.createElement('canvas'); off.width = off.height = res;
  const g = off.getContext('2d'), img = g.createImageData(res, res);
  let max = 0; for (let i = 0; i < G.dist.length; i++) if (!G.blocked[i] && Number.isFinite(G.dist[i])) max = Math.max(max, G.dist[i]);
  for (let j = 0; j < res; j++) for (let i = 0; i < res; i++) {
    const idx = (res - 1 - j) * res + i, k = 4 * (j * res + i);
    if (G.blocked[idx]) { img.data[k] = 31; img.data[k + 1] = 29; img.data[k + 2] = 26; }
    else { // 8 bands from white to the WoS orange
      const a = (Math.floor((G.dist[idx] / max) * 8) / 8) * 0.7;
      img.data[k] = 255 - a * (255 - 217); img.data[k + 1] = 255 - a * (255 - 72); img.data[k + 2] = 255 - a * (255 - 15);
    }
    img.data[k + 3] = 255;
  }
  g.putImageData(img, 0, 0);
  return off;
}
function drawCspace() {
  const { ctx, w, h, dpr } = fit(cs);
  ctx.clearRect(0, 0, w, h);
  const prob = state.prob;
  if (state.spec.kind === 'point') {
    const V = view(workBox(), w, h, 10 * dpr);
    const im = guideImage();
    if (!im) {
      ctx.fillStyle = COLORS.soft; ctx.font = `${14 * dpr}px system-ui, sans-serif`; ctx.textAlign = 'center';
      ctx.fillText($('guide').checked ? 'Peta kasar muncul setelah Jalankan.' : 'Pemandu kasar dimatikan.', w / 2, h / 2);
      return;
    }
    ctx.imageSmoothingEnabled = false;
    ctx.drawImage(im, V.X(prob.lower[0]), V.Y(prob.upper[1]), (prob.upper[0] - prob.lower[0]) * V.s, (prob.upper[1] - prob.lower[1]) * V.s);
    if (state.paths.wos) polyline(ctx, state.paths.wos.map((q) => [V.X(q[0]), V.Y(q[1])]), COLORS.wos, 2.5 * dpr);
    if (state.cur && state.guide) {
      const route = state.guide.route(state.cur);
      polyline(ctx, route.map((q) => [V.X(q[0]), V.Y(q[1])]), COLORS.ink, 1.5 * dpr, [4 * dpr, 4 * dpr]);
    }
    return;
  }
  const V = view(cBox(), w, h, 10 * dpr);
  ctx.imageSmoothingEnabled = false;
  ctx.drawImage(cImage(200), V.X(prob.lower[0]), V.Y(prob.upper[1]), (prob.upper[0] - prob.lower[0]) * V.s, (prob.upper[1] - prob.lower[1]) * V.s);
  if (state.walkTrace) drawBalls(ctx, V, state.walkTrace, dpr);
  for (const key of ['astar', 'rrt', 'wos']) {
    const p = shownPath(key); if (!p) continue;
    polyline(ctx, p.map((q) => [V.X(q[0]), V.Y(q[1])]), COLORS[key], (key === 'wos' ? 2.5 : 1.6) * dpr);
  }
  const dot = (q, color, r) => { ctx.fillStyle = color; ctx.beginPath(); ctx.arc(V.X(q[0]), V.Y(q[1]), r * dpr, 0, 2 * Math.PI); ctx.fill(); };
  dot(prob.start, COLORS.soft, 5); dot(prob.goal, COLORS.wos, 6);
  const q = robotPose();
  if (state.cur) {
    const R = prob.obstacleDist(q);
    ctx.strokeStyle = COLORS.ink; ctx.lineWidth = 2 * dpr;
    ctx.beginPath(); ctx.arc(V.X(q[0]), V.Y(q[1]), R * V.s, 0, 2 * Math.PI); ctx.stroke();
    if (state.target) mark(ctx, V.X(state.target[0]), V.Y(state.target[1]), dpr);
  }
  dot(q, COLORS.ink, 4.5);
  ctx.fillStyle = COLORS.soft; ctx.font = `${12 * dpr}px system-ui, sans-serif`; ctx.textAlign = 'left';
  ctx.fillText('sendi 1 →', 14 * dpr, h - 16 * dpr);
  ctx.save(); ctx.translate(18 * dpr, h - 30 * dpr); ctx.rotate(-Math.PI / 2); ctx.fillText('sendi 2 →', 0, 0); ctx.restore();
}

// ---------- table ----------
function renderTable() {
  const tb = $('table').querySelector('tbody'); tb.innerHTML = '';
  for (const key of ['wos', 'astar', 'rrt']) {
    const s = state.stats[key]; if (!s) continue;
    const tr = document.createElement('tr');
    const f = (v, d = 2) => (Number.isFinite(v) ? v.toFixed(d).replace('.', ',') : '–');
    const ok = s.ok && s.free;
    tr.innerHTML = `<td><span class="sw" style="background:${COLORS[key]}"></span>${NAMES[key]}</td>` +
      `<td>${ok ? 'sampai' : s.reason}</td><td>${ok ? f(s.length) : '–'}</td><td>${ok ? f(s.turnTotal, 1) : '–'}</td>` +
      `<td>${ok ? f(s.turnMax) : '–'}</td><td>${ok ? f(s.clearance, 3) : '–'}</td><td>${f(s.ms / 1000, 2)} dtk</td>`;
    tb.appendChild(tr);
  }
  if (!tb.children.length) tb.innerHTML = '<tr><td colspan="7" class="small">Belum ada hasil.</td></tr>';
}

// ---------- benchmark section ----------
async function loadBench() {
  try {
    const b = await (await fetch('results/bench.json')).json();
    const label = { wos: 'WoS + pemandu (kode ini)', 'wos-raw': 'WoS + pemandu, tanpa perataan arah', 'wos-global': 'WoS + pemandu, batas Lipschitz global', 'wos-plain': 'WoS murni (metode makalah)', astar: 'A* grid', rrt: 'RRT-Connect', 'rrt-sc': 'RRT-Connect + pemangkasan' };
    const f = (v, d = 2) => (Number.isFinite(v) ? v.toFixed(d).replace('.', ',') : '–');
    let html = '';
    for (const [id, sc] of Object.entries(b.scenes)) {
      html += `<h3>${scenes[id] ? scenes[id].title : id}</h3><table><thead><tr><th>Metode</th><th>Sampai</th><th>Panjang</th><th>Belokan tertajam</th><th>Jarak aman</th><th>Waktu</th></tr></thead><tbody>`;
      for (const [k, m] of Object.entries(sc.methods)) html += `<tr><td>${label[k] || k}</td><td>${m.success}/${m.runs}</td><td>${f(m.length)}</td><td>${f(m.turnMax)}</td><td>${f(m.clearance, 3)}</td><td>${f(m.ms / 1000, 2)} dtk</td></tr>`;
      html += '</tbody></table>';
    }
    $('bench').innerHTML = html;
    $('benchNote').textContent = `Rata-rata ${b.seeds.length} kali jalan per metode acak, diukur dengan Node ${b.node} pada satu inti CPU, tanggal ${b.date.slice(0, 10)}. Jalur WoS murni dihitung gagal karena tidak ada walk yang sampai.`;
  } catch { $('benchNote').textContent = 'Hasil uji belum tersedia.'; }
}

// ---------- interaction ----------
function setSlice(v) {
  state.slice = v; $('slice').value = v; $('sliceOut').textContent = (+v).toFixed(2);
}
function pointer(cv, e) { const r = cv.getBoundingClientRect(), dpr = window.devicePixelRatio || 1; return [(e.clientX - r.left) * dpr, (e.clientY - r.top) * dpr]; }
function setEnd(q) {
  if (state.prob.collides(q)) { setStatus('Titik itu bertabrakan dengan rintangan. Pilih tempat lain.'); return; }
  state.spec[state.edit] = Array.from(q); afterEdit();
}
function afterEdit() { loadScene(state.sceneId, true); }

work.addEventListener('pointerdown', (e) => {
  if (state.running) return;
  const { w, h } = fit(work), V = view(workBox(), w, h, 10 * (window.devicePixelRatio || 1));
  const [x, y] = V.inv(...pointer(work, e));
  if (state.spec.kind === 'arm') {
    const i = state.spec.obstacles.findIndex((o) => o.type === 'circle' && Math.hypot(o.x - x, o.y - y) < o.r + 0.1);
    if (i >= 0) { state.dragging = { i, dx: state.spec.obstacles[i].x - x, dy: state.spec.obstacles[i].y - y }; work.setPointerCapture(e.pointerId); }
  } else if (state.sceneId !== 'lengan-3') setEnd(Float64Array.of(x, y));
});
work.addEventListener('pointermove', (e) => {
  if (!state.dragging) return;
  const { w, h } = fit(work), V = view(workBox(), w, h, 10 * (window.devicePixelRatio || 1));
  const [x, y] = V.inv(...pointer(work, e));
  const o = state.spec.obstacles[state.dragging.i]; o.x = x + state.dragging.dx; o.y = y + state.dragging.dy;
  state.prob = makeProblem(state.spec); state.cimg = null; state.paths = {}; state.stats = {}; drawWork();
});
work.addEventListener('pointerup', () => {
  if (!state.dragging) return; state.dragging = null;
  const p = makeProblem(state.spec);
  if (p.collides(p.start) || p.collides(p.goal)) setStatus('Bola itu menabrak pose awal atau tujuan. Geser lagi, atau atur ulang adegan.');
  afterEdit();
});
cs.addEventListener('pointerdown', (e) => {
  if (state.running || state.sceneId !== 'lengan-2') return;
  const { w, h } = fit(cs), V = view(cBox(), w, h, 10 * (window.devicePixelRatio || 1));
  setEnd(Float64Array.from(V.inv(...pointer(cs, e))));
});

document.querySelectorAll('[data-scene]').forEach((b) => b.addEventListener('click', () => loadScene(b.dataset.scene)));
document.querySelectorAll('[data-edit]').forEach((b) => b.addEventListener('click', () => {
  state.edit = b.dataset.edit;
  document.querySelectorAll('[data-edit]').forEach((x) => x.setAttribute('aria-pressed', String(x === b)));
}));
$('run').addEventListener('click', run);
$('stop').addEventListener('click', () => { state.stop = true; });
$('reset').addEventListener('click', () => loadScene(state.sceneId));
$('walks').addEventListener('input', () => ($('walksOut').textContent = $('walks').value));
$('c').addEventListener('input', () => ($('cOut').textContent = $('c').value));
$('guide').addEventListener('change', () => { if (!state.running) drawCspace(); });
$('slice').addEventListener('input', () => { setSlice(+$('slice').value); $('follow').checked = false; drawCspace(); });
$('play').addEventListener('input', () => { state.play = $('play').value / 1000; draw(); });
$('playWho').addEventListener('change', () => { state.playWho = $('playWho').value; draw(); });
$('playBtn').addEventListener('click', async () => {
  if (state.playing) { state.playing = false; return; }
  if (!state.paths[state.playWho] || state.running) return;
  state.playing = true; $('playBtn').textContent = 'Jeda';
  const t0 = performance.now(), dur = 4000;
  while (state.playing) {
    const t = Math.min(1, (performance.now() - t0) / dur);
    state.play = t; $('play').value = Math.round(t * 1000);
    if (state.prob.dim === 3 && $('follow').checked) { const p = shownPath(state.playWho); setSlice(p[p.length - 1][2]); }
    draw(); if (t >= 1) break; await frame();
  }
  state.playing = false; $('playBtn').textContent = 'Putar';
});
let rz; window.addEventListener('resize', () => { clearTimeout(rz); rz = setTimeout(draw, 80); });

loadScene('lengan-2');
startPool();
loadBench();
