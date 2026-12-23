// The car's skeleton: about 270 masses joined by springs that yield, stay bent and snap.
export const WHEEL_R = 0.33;
export function buildCarDef(S) {
  const { front, rear, af, ar, W, track } = S, hx = W / 2;
  const nodes = [], beams = [], quads = [], byName = {}, seen = new Set();
  const N = (name, x, y, z, m, part, coll = true) => {
    byName[name] = nodes.length;
    nodes.push({ name, x, y, z, m, part, coll });
    return nodes.length - 1;
  };
  const id = n => typeof n === 'number' ? n : byName[n];
  // o: k stiffness, c damping, y yield force, b break force (tension), e max elongation, t type, s support onset, attach
  const B = (p, q, o) => {
    const a = id(p), b = id(q);
    if (a === undefined || b === undefined || a === b) return -1;
    const key = a < b ? a * 4096 + b : b * 4096 + a;
    if (seen.has(key)) return -1;
    if (Math.hypot(nodes[a].x - nodes[b].x, nodes[a].y - nodes[b].y, nodes[a].z - nodes[b].z) < 0.025) return -1;
    seen.add(key);
    beams.push({ a, b, k: 5e5, c: 90, y: 8e3, br: 1e9, e: 0.35, t: 0, s: 1, attach: '', ...o });
    return beams.length - 1;
  };
  const Q = (a, b, c, d) => { const q = [a, b, c, d].map(id); if (q.every(v => v !== undefined)) quads.push(q); };

  // ---- chassis lattice: stations i (front to back), lateral j (-2..2), level k (floor, rail, belt, roof)
  const c0 = af - 0.41, c1 = ar + 0.41, zs = [front - 0.17, af + 0.41, af, c0, c0 + (c1 - c0) * 0.27, c0 + (c1 - c0) * 0.52, c0 + (c1 - c0) * 0.77, c1, ar, ar - 0.41, rear + 0.15];
  if (zs[0] - zs[1] < 0.16) zs[1] = zs[0] - 0.16; if (zs[9] - zs[10] < 0.14) zs[9] = zs[10] + 0.14;
  const beltY = S.beltY, beltX = S.beltX;
  const g = (i, j, k) => `c${i},${j},${k}`;
  for (let i = 0; i < 11; i++) for (let j = -2; j <= 2; j++) {
    const s = Math.sign(j), aj = Math.abs(j), z = zs[i], axle = i === 2 || i === 8, cabin = i >= 4 && i <= 6;
    // floor
    if (!(aj === 2 && (axle || i === 1 || i === 9))) {
      const x = aj === 2 ? (i === 0 || i === 10 ? 0.64 : hx - 0.14) : aj === 1 ? 0.34 : 0;
      N(g(i, j, 0), s * x, i === 0 || i === 10 ? 0.32 : 0.25, z, cabin ? 14 : 9, 'body');
    }
    // rail / waist
    if (aj === 1 && !cabin) N(g(i, j, 1), s * 0.34, 0.58, z, 6.5, 'body');
    if (aj === 2) N(g(i, j, 1), s * (i === 0 || i === 10 ? 0.66 : axle ? hx - 0.10 : hx - 0.11), axle ? 0.74 : 0.58, z, cabin ? 7 : 4.5, 'body');
    if (j === 0 && (i === 0 || i === 3 || i === 7 || i === 10)) N(g(i, 0, 1), 0, 0.58, z, 6, 'body');
    // belt
    if (aj === 2) N(g(i, j, 2), s * beltX[i], beltY[i], z, cabin ? 6 : 4.2, 'body');
    if (aj === 1 && (i === 0 || axle || i === 3 || i === 10)) N(g(i, j, 2), s * (axle ? 0.50 : 0.34), axle ? 0.84 : i === 0 ? 0.68 : i === 10 ? 0.60 + 0.1 : 0.90, z, axle ? 7 : 4, 'body');
    if (j === 0 && i === 3) N(g(i, 0, 2), 0, 0.91, z + 0.03, 4, 'body');
  }
  const roof = S.roof;
  for (const i of [5, 6, 7, 8]) for (let j = -2; j <= 2; j++) {
    const aj = Math.abs(j), s = Math.sign(j);
    N(g(i, j, 3), s * [0, 0.29, S.roofX][aj], roof[i][1] - [0, 0.006, 0.03][aj], roof[i][0], aj === 2 ? 3.6 : 1.5, 'body');
  }
  const mat = (i1, i2, k1, k2, aj1, aj2) => {
    const front = Math.min(i1, i2) < 3, rear = Math.max(i1, i2) > 7, roofIn = k1 === 3 && k2 === 3 && Math.min(aj1, aj2) < 2;
    if (roofIn) return { k: 3.2e5, c: 40, y: 3.2e3, e: 0.4 };
    if (k1 === 3 || k2 === 3) return { k: 1.1e6, c: 130, y: 3.0e4, e: 0.3 };
    if (front) {
      const rail = aj1 <= 1 && aj2 <= 1;
      return i1 < 1 || i2 < 1 ? { k: 5.5e5, c: 90, y: rail ? 6.5e3 : 3.0e3, e: 0.45 } : { k: 8e5, c: 110, y: rail ? 9.5e3 : 4.8e3, e: 0.4 };
    }
    if (rear) return { k: 7.5e5, c: 110, y: aj1 <= 1 && aj2 <= 1 ? 1.5e4 : 7e3, e: 0.4 };
    return { k: 1.7e6, c: 180, y: 4.2e4, e: 0.3 };
  };
  const list = Object.keys(byName).map(n => n.slice(1).split(',').map(Number));
  for (const [i1, j1, k1] of list) for (const [i2, j2, k2] of list) {
    if (i2 < i1 || Math.abs(i1 - i2) > 1 || Math.abs(j1 - j2) > 1 || Math.abs(k1 - k2) > 1) continue;
    B(g(i1, j1, k1), g(i2, j2, k2), mat(i1, i2, k1, k2, Math.abs(j1), Math.abs(j2)));
  }
  const strong = { k: 1.7e6, c: 180, y: 6.0e4, e: 0.3 }, brace = { k: 6e5, c: 90, y: 1.6e4, e: 0.35 }, roofB = { k: 2.2e5, c: 40, y: 4.5e3, e: 0.5 };
  for (const s of [-1, 1]) {
    // A-pillars, cage, door bars
    B(g(3, 2 * s, 2), g(5, 2 * s, 3), strong); B(g(4, 2 * s, 1), g(5, 2 * s, 3), strong);
    for (const i of [5, 6, 7]) { B(g(i, 2 * s, 3), g(i, 2 * s, 1), strong); B(g(i, 2 * s, 3), g(i, 2 * s, 0), strong); B(g(i, 2 * s, 3), g(i, -2 * s, 1), strong); }
    B(g(9, 2 * s, 2), g(8, 2 * s, 3), brace); B(g(10, 2 * s, 2), g(8, 2 * s, 3), brace); B(g(9, 2 * s, 1), g(8, 2 * s, 3), brace);
    for (let i = 3; i <= 7; i++) { B(g(i, 2 * s, 2), g(i, s, 0), strong); B(g(i, 2 * s, 2), g(i, 0, 0), strong); B(g(i, 2 * s, 1), g(i, 0, 0), brace); B(g(i, 2 * s, 1), g(i, -s, 0), brace); }
    for (const i of [5, 6, 7, 8]) for (const j of [-1, 0, 1]) B(g(i, j, 3), g(i, 2 * s, 2), roofB);
    // nose and tail tie-ins, strut towers
    const nb = { ...brace, y: 9e3 };
    for (const i of [1, 3]) { B(g(2, s, 2), g(i, s, 0), nb); B(g(2, s, 2), g(i, 2 * s, 1), nb); B(g(2, s, 2), g(i, 2 * s, 2), nb); B(g(2, s, 2), g(i, -s, 1), nb); }
    for (const i of [7, 9]) { B(g(8, s, 2), g(i, s, 0), brace); B(g(8, s, 2), g(i, 2 * s, 1), brace); B(g(8, s, 2), g(i, 2 * s, 2), brace); B(g(8, s, 2), g(i, -s, 1), brace); }
    for (const i of [1, 9]) { B(g(i, 2 * s, 1), g(i, s, 0), brace); B(g(i, 2 * s, 2), g(i, s, 1), brace); B(g(i, 2 * s, 2), g(i, -s, 1), brace); }
    B(g(0, 2 * s, 2), g(0, -s, 1), { k: 4e5, y: 4e3 }); B(g(10, 2 * s, 2), g(10, -s, 1), { k: 4e5, y: 4e3 });
    B(g(10, 2 * s, 1), g(10, -s, 0), { k: 4e5, y: 4e3 }); B(g(0, 2 * s, 1), g(0, -s, 0), { k: 4e5, y: 4e3 });
  }
  B(g(2, 1, 2), g(2, -1, 2), brace); B(g(8, 1, 2), g(8, -1, 2), brace); B(g(4, 2, 2), g(4, -2, 2), strong); B(g(6, 2, 2), g(6, -2, 2), strong);
  B(g(1, 1, 1), g(1, -1, 1), brace); B(g(3, 1, 1), g(3, -1, 1), brace); B(g(9, 1, 1), g(9, -1, 1), brace); B(g(0, 1, 1), g(0, -1, 1), brace); B(g(7, 1, 1), g(7, -1, 1), brace);
  B(g(5, 2, 3), g(5, -2, 3), brace); B(g(6, 2, 3), g(6, -2, 3), strong); B(g(7, 2, 3), g(7, -2, 3), brace); B(g(8, 2, 3), g(8, -2, 3), brace);
  B(g(5, 2, 3), g(7, -2, 3), brace); B(g(5, -2, 3), g(7, 2, 3), brace);
  for (const j of [-1, 0, 1]) for (let i = 4; i <= 6; i++) for (const s of [-2, 2]) B(g(i, j, 0), g(i, s, 1), brace);

  // ---- engine and gearbox: a heavy block that hardly deforms
  const eng = [];
  for (const x of [-0.26, 0.22]) for (const y of [0.31, 0.68]) for (const z of [af - 0.20, af + 0.18]) eng.push(N(`e${eng.length}`, x, y, z, 21, 'engine'));
  for (let a = 0; a < 8; a++) for (let b = a + 1; b < 8; b++) B(eng[a], eng[b], { k: 2.4e6, c: 260, y: 4e5 });
  for (const e of eng) for (const i of [1, 2, 3]) for (const j of [-1, 1]) for (const k of [0, 1]) {
    const n = nodes[id(g(i, j, k))], m = nodes[e];
    if (Math.hypot(n.x - m.x, n.y - m.y, n.z - m.z) < 0.5) B(e, g(i, j, k), { k: 5e5, c: 90, y: 1.6e4, br: 6e4, e: 0.5, attach: 'engine' });
  }
  for (const e of eng) for (const n of [g(0, 0, 0), g(0, 0, 1), g(0, 1, 1), g(0, -1, 1), g(0, 1, 2), g(0, -1, 2)]) if (nodes[e].z > af) B(e, n, { k: 1.2e6, c: 60, y: 3.5e4, t: 1, s: 0.62 });
  for (const e of eng) for (const n of [g(3, 0, 1), g(3, 0, 2), g(3, 1, 2), g(3, -1, 2), g(3, 0, 0)]) if (nodes[e].z < af) B(e, n, { k: 1.2e6, c: 60, y: 5e4, t: 1, s: 0.6 });

  // ---- wheel positions: each corner hangs from eight chassis nodes
  const wheels = [];
  for (const [w, side, za, i] of [[0, 1, af, 2], [1, -1, af, 2], [2, 1, ar, 8], [3, -1, ar, 8]]) wheels.push({ side, front: i === 2, hub: [side * track / 2, WHEEL_R, za],
    react: [[i - 1, 0], [i + 1, 0], [i - 1, 1], [i + 1, 1]].flatMap(([a, k]) => [g(a, side, k), a === i - 1 || k === 0 ? g(a, 0, k) : g(a, side, k)]).concat([g(i, side, 0), g(i, side, 1), g(i, side, 2)]).map(id).filter((v, q, l) => v !== undefined && l.indexOf(v) === q) });

  // ---- bolt-on panels. Each is a sheet of light nodes with inner "frame" nodes for bending stiffness.
  const panel = { k: 1.3e5, c: 14, y: 1.1e3, e: 0.6 }, frame = { k: 9e4, c: 14, y: 8e2, e: 0.7 };
  const sheet = (part, rows, m, mt = panel) => {
    rows.forEach((r, a) => r.forEach((p, b) => N(`${part}${a},${b}`, p[0], p[1], p[2], m, part)));
    const R = rows.length, C = rows[0].length;
    for (let a = 0; a < R; a++) for (let b = 0; b < C; b++) for (const [da, db] of [[0, 1], [1, 0], [1, 1], [1, -1], [0, 2], [2, 0]]) {
      if (a + da < R && b + db < C && b + db >= 0) B(`${part}${a},${b}`, `${part}${a + da},${b + db}`, mt);
    }
    for (let a = 0; a + 1 < R; a++) for (let b = 0; b + 1 < C; b++) Q(`${part}${a},${b}`, `${part}${a},${b + 1}`, `${part}${a + 1},${b + 1}`, `${part}${a + 1},${b}`);
  };
  const ribs = (part, pts, m, mt = frame) => pts.forEach((p, r) => {
    const n = N(`${part}r${r}`, ...p, m, part, false);
    nodes.forEach((q, qi) => { if (q.part === part && qi !== n) B(n, qi, mt); });
  });
  const att = (part, a, targets, br, o) => targets.forEach(t => B(a, t, { k: 1.8e5, c: 18, y: br * 0.7, br, e: 0.25, attach: part, ...o }));
  const sup = (a, targets) => targets.forEach(t => B(a, t, { k: 1.6e5, c: 14, y: 4e3, t: 1, s: 0.97 }));

  const px = hx - 0.10, bx = [-px, -0.70, -0.37, 0, 0.37, 0.70, px], cut = x => Math.abs(x) < 0.1 ? 0 : Math.abs(x) < 0.5 ? 1 : Math.abs(x) < 0.75 ? 2 : 3;
  sheet('bumperF', [0.60, 0.32].map(y => bx.map(x => [x, y, [front, front - 0.04, front - 0.14, af + 0.40][cut(x)] - (y < 0.4 ? 0.02 : 0)])), 0.75);
  ribs('bumperF', [[0, 0.46, front - 0.27], [0.5, 0.46, front - 0.33], [-0.5, 0.46, front - 0.33]], 0.7);
  for (const [b, j] of [[1, -2], [2, -1], [3, 0], [4, 1], [5, 2]]) for (const r of [0, 1]) att('bumperF', `bumperF${r},${b}`, [g(0, j, 0), g(0, j, 1)], 2.6e3);
  for (const [b, j] of [[0, -2], [6, 2]]) att('bumperF', `bumperF0,${b}`, [g(1, j, 1), g(0, j, 1), g(1, j, 2)], 2.6e3);

  sheet('hood', S.hood.map(([z, y, sw]) => [[-0.66, y - 0.03, z - sw * 1.6], [-0.35, y - 0.005, z - sw * 0.5], [0, y + 0.01, z], [0.35, y - 0.005, z - sw * 0.5], [0.66, y - 0.03, z - sw * 1.6]]), 0.75);
  ribs('hood', [[0, S.hood[1][1] - 0.2, S.hood[1][0]], [0, S.hood[2][1] - 0.16, S.hood[2][0] - 0.1]], 1.2);
  for (const b of [0, 1, 3, 4]) att('hood', `hood3,${b}`, [g(3, b - 2, 2), g(3, Math.sign(b - 2), 2), g(3, b - 2, 1)], 4.2e3);
  att('hood', 'hood0,2', [g(0, 1, 2), g(0, -1, 2), g(0, 0, 1)], 2.6e3);
  for (const r of [0, 1, 2]) for (const [b, s] of [[0, -2], [4, 2]]) sup(`hood${r},${b}`, [g(r, s, 2), g(r, s, 1)]);

  const dz = [zs[3] - 0.05, zs[4] - 0.03, zs[5] - 0.02, zs[6] + 0.0];
  for (const [part, s] of [['doorL', 1], ['doorR', -1]]) {
    sheet(part, S.door.map((y, q) => (s > 0 ? dz : [...dz].reverse()).map(z => [s * (hx - [0.125, 0.085, 0.10][q]), y, z])), 1.5);
    ribs(part, [[s * 0.62, 0.6, dz[0] - 0.3], [s * 0.62, 0.6, dz[3] + 0.3]], 1.6);
    const F = s > 0 ? 0 : 3, K = s > 0 ? 3 : 0;
    for (const r of [0, 1, 2]) att(part, `${part}${r},${F}`, [g(3, 2 * s, r === 2 ? 0 : 1), g(4, 2 * s, r === 0 ? 2 : 1), g(3, 2 * s, r === 2 ? 1 : 2)], 4.8e3);
    att(part, `${part}1,${K}`, [g(6, 2 * s, 0), g(6, 2 * s, 1), g(6, 2 * s, 2)], 3.0e3);
    for (const r of [0, 1, 2]) for (const c of [0, 1, 2, 3]) { const i = s > 0 ? 3 + c : 6 - c; sup(`${part}${r},${c}`, [g(i, s, 0), g(i, 2 * s, 2 - r)]); sup(`${part}${r},${c}`, [g(i, 0, 0)]); }
  }

  sheet('hatch', S.hatch.map(([y, z, x]) => [x, x / 2, 0, -x / 2, -x].map(X => [X, y, z - (Math.abs(X) < x * 0.8 ? 0.02 : 0)])), 0.95);
  ribs('hatch', [[0, S.hatch[2][0], S.hatch[2][1] + 0.4], [0, 0.74, S.hatch[3][1] + 0.3]], 1.2);
  for (const b of [0, 1, 3, 4]) att('hatch', `hatch0,${b}`, [g(8, 2 - b, 3), g(8, Math.sign(2 - b), 3), g(8, 2 * Math.sign(2 - b), 2)], 4e3);
  att('hatch', 'hatch3,2', [g(10, 1, 1), g(10, -1, 1), g(10, 0, 1)], 2.6e3);
  for (const [b, s] of [[0, 2], [4, -2]]) { sup(`hatch2,${b}`, [g(9, s, 2), g(10, s, 1), g(9, s, 1)]); sup(`hatch3,${b}`, [g(9, s, 1), g(10, s, 0)]); }

  sheet('bumperR', [0.60, 0.32].map(y => [...bx].reverse().map(x => [x, y, [rear, rear + 0.02, rear + 0.12, ar - 0.40][cut(x)]])), 0.75);
  ribs('bumperR', [[0, 0.46, rear + 0.27], [0.5, 0.46, rear + 0.33], [-0.5, 0.46, rear + 0.33]], 0.7);
  for (const [b, j] of [[1, 2], [2, 1], [3, 0], [4, -1], [5, -2]]) for (const r of [0, 1]) att('bumperR', `bumperR${r},${b}`, [g(10, j, 0), g(10, j, 1)], 2.6e3);
  for (const [b, j] of [[0, 2], [6, -2]]) att('bumperR', `bumperR0,${b}`, [g(9, j, 1), g(10, j, 1), g(9, j, 2)], 2.6e3);

  const low = S.wing[0][0] < 1.3, wa = low ? 2 : 0, wb = low ? 3 : 1; // roof wing or boot wing
  sheet('wing', S.wing.map(([y, z]) => [0.62, 0, -0.62].map(x => [x, y, z])), 0.9, { ...panel, k: 2.2e5, c: 22, y: 7e3, e: .4 });
  ribs('wing', [[0, S.wing[0][0] - 0.12, S.wing[0][1]]], 1.0, { ...frame, k: 2e5, c: 22, y: 6e3 });
  for (const [b, j] of [[0, 1], [1, 0], [2, -1]]) att('wing', `wing0,${b}`, [`hatch${wa},${2 - 2 * j}`, `hatch${wb},${2 - 2 * j}`, `hatch${wa},${2 - j}`], 2.2e3);
  for (const [b, j] of [[0, 1], [2, -1]]) att('wing', `wing1,${b}`, [`hatch${wa},${2 - 2 * j}`, `hatch${wb},${2 - 2 * j}`, `hatch${wb},2`], 2.2e3);

  // ---- outer faces for contact (panels were added by sheet())
  for (const s of [1, -1]) {
    const q = (a, b, c, d) => s > 0 ? Q(a, b, c, d) : Q(d, c, b, a);
    for (let i = 0; i < 10; i++) q(g(i, 2 * s, 2), g(i + 1, 2 * s, 2), g(i + 1, 2 * s, 1), g(i, 2 * s, 1));
    for (const i of [3, 4, 5, 6]) q(g(i, 2 * s, 1), g(i + 1, 2 * s, 1), g(i + 1, 2 * s, 0), g(i, 2 * s, 0));
    q(g(4, 2 * s, 2), g(5, 2 * s, 3), g(6, 2 * s, 3), g(5, 2 * s, 2)); q(g(5, 2 * s, 2), g(6, 2 * s, 3), g(7, 2 * s, 3), g(6, 2 * s, 2));
    q(g(6, 2 * s, 2), g(7, 2 * s, 3), g(8, 2 * s, 3), g(7, 2 * s, 2)); q(g(7, 2 * s, 2), g(8, 2 * s, 3), g(9, 2 * s, 2), g(8, 2 * s, 2));
  }
  for (let i = 5; i < 8; i++) for (let j = -2; j < 2; j++) Q(g(i, j, 3), g(i, j + 1, 3), g(i + 1, j + 1, 3), g(i + 1, j, 3));
  for (const [a, b] of [[-2, -1], [-1, 0], [0, 1], [1, 2]]) Q(g(3, a, 2), g(3, b, 2), g(5, b, 3), g(5, a, 3));
  for (const [a, b] of [[-2, -1], [-1, 0], [0, 1], [1, 2]]) { Q(g(0, b, 1), g(0, a, 1), g(0, a, 0), g(0, b, 0)); Q(g(10, a, 1), g(10, b, 1), g(10, b, 0), g(10, a, 0)); }
  for (const q of quads) { // every outer face must look outward, or things would pass straight through it
    const [a, b, c, d] = q.map(i => nodes[i]), u = [c.x - a.x, c.y - a.y, c.z - a.z], v = [d.x - b.x, d.y - b.y, d.z - b.z], nx = u[1] * v[2] - u[2] * v[1], ny = u[2] * v[0] - u[0] * v[2], nz = u[0] * v[1] - u[1] * v[0];
    if (nx * (a.x + c.x) + ny * (a.y + c.y - 1.2) + nz * (a.z + c.z) * 0.5 < 0) q.reverse();
  }
  Q('e7', 'e3', 'e1', 'e5');
  for (let i = 0; i < 10; i++) for (let j = -2; j < 2; j++) Q(g(i, j, 0), g(i + 1, j, 0), g(i + 1, j + 1, 0), g(i, j + 1, 0)); // floor
  for (const k of [0, 1]) for (const [a, b] of [[-2, -1], [-1, 0], [0, 1], [1, 2]]) Q(g(3, b, k + 1), g(3, a, k + 1), g(3, a, k), g(3, b, k));

  // contact points: every solid node, then face centres and edge midpoints so thin things can't slip between nodes
  const points = [], pe = new Set();
  nodes.forEach((n, i) => { if (n.coll) points.push([i, i, i, i]); }); const nodePoints = points.length;
  for (const q of quads) {
    points.push(q);
    for (let e = 0; e < 4; e++) { const a = q[e], b = q[(e + 1) % 4], key = Math.min(a, b) * 4096 + Math.max(a, b); if (a !== b && !pe.has(key)) { pe.add(key); points.push([a, a, b, b]); } }
  }
  const target = S.mass, isCh = n => n.part === 'body';
  const other = nodes.filter(n => !isCh(n)).reduce((s, n) => s + n.m, 0), ch = nodes.filter(isCh).reduce((s, n) => s + n.m, 0);
  nodes.filter(isCh).forEach(n => n.m *= (target - other) / ch);
  // ballast (fuel, crew, battery) moved between nodes until the centre of mass is where the set-up wants it
  for (let it = 0; it < 60; it++) { let cy = 0, cz = 0, vy = 0, vz = 0; for (const n of nodes) { cy += n.y * n.m; cz += n.z * n.m; } cy /= target; cz /= target; const L = nodes.filter(isCh); for (const n of L) { vy += (n.y - cy) ** 2 * n.m; vz += (n.z - cz) ** 2 * n.m; } const a = (S.cg[0] - cy) * target / vy, b = (S.cg[1] - cz) * target / vz; let sum = 0; for (const n of L) { n.m *= Math.max(0.5, Math.min(1.6, 1 + 0.6 * (a * (n.y - cy) + b * (n.z - cz)))); n.m = Math.max(1.4, n.m); sum += n.m; } for (const n of L) n.m *= (target - other) / sum; }
  { // no node may be so light for its springs that the integration gets lively
    const lim = (1.05 * 2000) ** 2, load = new Float64Array(nodes.length); beams.forEach(b => { load[b.a] += b.k; load[b.b] += b.k; });
    beams.forEach(b => { const f = i => Math.min(1, lim * 2.2 * nodes[i].m / (2 * load[i])); const q = Math.min(f(b.a), f(b.b)); b.k *= q; b.c *= Math.sqrt(q); });
  }
  const tris = [];
  for (const [a, b, c, d] of quads) { tris.push([a, b, c], [a, c, d]); }
  const pointPart = points.map(p => nodes[p[0]].part), triPart = tris.map(t => nodes[t[0]].part);
  return { spec: S, nodePoints, pointPart, triPart, nodes, beams, wheels, quads, tris, points, byName, engine: eng, parts: ['bumperF', 'hood', 'doorL', 'doorR', 'hatch', 'bumperR', 'wing'] };
}
