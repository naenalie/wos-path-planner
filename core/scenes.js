// Ready-made scenes. Units: metres for lengths, radians for joint angles.
const L = 2.9; // joint limit (rad); the arm cannot fold fully back on itself

export const scenes = {
  // The setting of the paper's validation: two-joint (RR) arm, obstacle in the way.
  'lengan-2': {
    title: 'Lengan 2 sendi',
    kind: 'arm', base: [0, 0], lengths: [1, 1], thickness: 0.04,
    obstacles: [{ type: 'circle', x: 1.1, y: 0.9, r: 0.25 }, { type: 'box', x: -2.2, y: -2.2, w: 4.4, h: 0.3 }],
    lower: [-L, -L], upper: [L, L],
    start: [0.1, 0.3], goal: [2.1, -0.6], goalR: 0.05,
  },
  // Three-joint arm reaching into a medicine shelf around a tray.
  'lengan-3': {
    title: 'Lengan 3 sendi ke rak obat',
    kind: 'arm', base: [0, 0], lengths: [0.9, 0.7, 0.5], thickness: 0.04,
    obstacles: [
      { type: 'box', x: 1.3, y: 0.75, w: 1.2, h: 0.08 },   // rak atas
      { type: 'box', x: 1.3, y: -0.3, w: 1.2, h: 0.08 },   // rak bawah
      { type: 'box', x: 2.42, y: -0.3, w: 0.08, h: 1.13 }, // dinding belakang rak
      { type: 'circle', x: 0.2, y: 1.45, r: 0.25 },         // tiang infus
      { type: 'box', x: -2.2, y: -0.9, w: 4.4, h: 0.2 },    // meja
    ],
    lower: [-L, -L, -L], upper: [L, L, L],
    start: [2.2, 0.6, 0.4], goal: [0.25, -0.2, -0.15], goalR: 0.05,
  },
  // A delivery robot (radius 0.3 m) carrying medicine from the pharmacy to a ward.
  'rumah-sakit': {
    title: 'Robot pengantar obat di denah rumah sakit',
    kind: 'point', radius: 0.3, goalR: 0.3,
    bounds: { x0: 0, y0: 0, x1: 30, y1: 16 },
    obstacles: hospitalWalls(),
    start: [3, 3], goal: [26.5, 13],
    labels: [
      { x: 3, y: 1.2, t: 'Farmasi' }, { x: 9, y: 1.2, t: 'Lab' }, { x: 15, y: 1.2, t: 'Radiologi' },
      { x: 23, y: 1.2, t: 'IGD' }, { x: 4, y: 14.6, t: 'Rawat 1' }, { x: 11, y: 14.6, t: 'Rawat 2' },
      { x: 18, y: 14.6, t: 'Rawat 3' }, { x: 26, y: 14.6, t: 'Rawat 4' }, { x: 10, y: 7.8, t: 'Lorong' },
    ],
  },
};

function hospitalWalls() {
  const t = 0.2, W = [];
  const wallH = (x0, x1, y) => W.push({ type: 'box', x: x0, y: y - t / 2, w: x1 - x0, h: t });
  const wallV = (x, y0, y1) => W.push({ type: 'box', x: x - t / 2, y: y0, w: t, h: y1 - y0 });
  // lower wing: rooms 0..6 m tall, doors (1.2 m) into the corridor at y = 6
  const lowerRooms = [[0, 6], [6, 12], [12, 19], [19, 30]];
  for (const [a, b] of lowerRooms) {
    const door = (a + b) / 2;
    wallH(a, door - 0.6, 6); wallH(door + 0.6, b, 6);
    if (a > 0) wallV(a, 0, 6);
  }
  // upper wing: rooms 10..16 m, doors at y = 10, offset so the path has to turn
  const upperRooms = [[0, 8], [8, 15], [15, 22], [22, 30]];
  for (const [a, b] of upperRooms) {
    const door = a + 1.5;
    wallH(a, door - 0.6, 10); wallH(door + 0.6, b, 10);
    if (a > 0) wallV(a, 10, 16);
  }
  // furniture: beds in wards, counters in the pharmacy, a cart in the corridor
  W.push({ type: 'box', x: 1, y: 4.2, w: 3.8, h: 0.8 });       // meja farmasi
  W.push({ type: 'box', x: 24, y: 13.5, w: 2, h: 1.6 });       // ranjang
  W.push({ type: 'box', x: 27.8, y: 11, w: 1.6, h: 2.2 });     // ranjang
  W.push({ type: 'box', x: 23, y: 11.2, w: 1.2, h: 1.0 });     // lemari
  W.push({ type: 'circle', x: 14, y: 8, r: 0.6 });             // troli di lorong
  W.push({ type: 'circle', x: 20.5, y: 7.4, r: 0.4 });         // kursi roda
  return W;
}

export function cloneScene(id) { return JSON.parse(JSON.stringify(scenes[id])); }
