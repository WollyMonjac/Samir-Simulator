// The stage: terrain, gravel road, trees, rocks, signs, crash lab. Pure data and collision tests, no drawing.
import { PTS, CORNERS } from './route.js';
export const SIZE = 1000, HALF = SIZE / 2, GN = SIZE + 1;
export const PAD = { x: 130, z: 100, hx: 86, hz: 44 };
export const ROAD_W = 4.2;

export function rng(seed) { let s = seed >>> 0; return () => { s = (s + 0x6D2B79F5) | 0; let t = Math.imul(s ^ s >>> 15, 1 | s); t = t + Math.imul(t ^ t >>> 7, 61 | t) ^ t; return ((t ^ t >>> 14) >>> 0) / 4294967296; }; }
const PERM = (() => { const r = rng(77), p = new Float32Array(65536); for (let i = 0; i < 65536; i++) p[i] = r() * 2 - 1; return p; })();
export function noise(x, z) {
  const xi = Math.floor(x), zi = Math.floor(z); let u = x - xi, v = z - zi; u = u * u * u * (u * (u * 6 - 15) + 10); v = v * v * v * (v * (v * 6 - 15) + 10);
  const a = (xi & 255) | (zi & 255) << 8, b = (xi + 1 & 255) | (zi & 255) << 8, c = (xi & 255) | (zi + 1 & 255) << 8, d = (xi + 1 & 255) | (zi + 1 & 255) << 8;
  return (PERM[a] * (1 - u) + PERM[b] * u) * (1 - v) + (PERM[c] * (1 - u) + PERM[d] * u) * v;
}
const smooth = (a, b, x) => { const t = Math.max(0, Math.min(1, (x - a) / (b - a))); return t * t * (3 - 2 * t); };
// flat, dusty country: a low plain that falls away towards the west, where the long downhill is
const baseHeight = (x, z) => noise(x / 230 + 3.1, z / 230 + 7.7) * 3.6 + noise(x / 95 + 40, z / 95) * 1.7 + noise(x / 31, z / 31 + 20) * 0.55 + noise(x / 11, z / 11) * 0.20
  + 13 * smooth(-385, -190, x) * (1 - 0.6 * smooth(150, 420, z)) + 5 * smooth(400, 520, Math.max(Math.abs(x), Math.abs(z)));

function spline(ctrl, step) {
  const P = [], n = ctrl.length;
  for (let i = 0; i < n; i++) { const [a, b, c, d] = [-1, 0, 1, 2].map(k => ctrl[(i + k + n) % n]);
    for (let j = 0; j < 40; j++) { const t = j / 40, f = k => 0.5 * (2 * b[k] + (c[k] - a[k]) * t + (2 * a[k] - 5 * b[k] + 4 * c[k] - d[k]) * t * t + (3 * b[k] - a[k] - 3 * c[k] + d[k]) * t * t * t); P.push([f(0), f(1)]); } }
  const cum = [0]; for (let i = 1; i <= P.length; i++) { const a = P[i - 1], b = P[i % P.length]; cum.push(cum[i - 1] + Math.hypot(b[0] - a[0], b[1] - a[1])); }
  const L = cum[P.length], N = Math.round(L / step), out = []; let j = 0;
  for (let i = 0; i < N; i++) { const s = i * L / N; while (cum[j + 1] < s) j++; const t = (s - cum[j]) / (cum[j + 1] - cum[j]), a = P[j], b = P[(j + 1) % P.length]; out.push([a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t]); }
  return { pts: out, len: L };
}

export class World {
  constructor() { this.nn = [0, 1, 0]; this.hitOut = { nx: 0, ny: 0, nz: 0, pen: 0 }; this.brokenObs = []; }

  build() {
    const { pts, len } = spline(PTS, 1), N = pts.length; this.road = pts; this.len = len; this.N = N;
    const wrap = i => (i % N + N) % N;
    this.dir = pts.map((p, i) => { const a = pts[wrap(i - 1)], b = pts[wrap(i + 1)], l = Math.hypot(b[0] - a[0], b[1] - a[1]); return [(b[0] - a[0]) / l, (b[1] - a[1]) / l]; });
    const raw = pts.map((p, i) => { const a = this.dir[wrap(i - 4)], b = this.dir[wrap(i + 4)]; return (a[1] * b[0] - a[0] * b[1]) / 8; }); // + = bends left (+x when heading +z)
    this.curv = raw.map((_, i) => { let s = 0; for (let k = -3; k <= 3; k++) s += raw[wrap(i + k)]; return s / 7; });
    // elevation: smoothed ground, then crests on the straights
    const base = pts.map(p => baseHeight(p[0], p[1])); let el = base.slice();
    for (let pass = 0; pass < 4; pass++) { const w = 34, o = new Array(N); let s = 0; for (let k = -w; k <= w; k++) s += el[wrap(k)]; for (let i = 0; i < N; i++) { o[i] = s / (2 * w + 1); s += el[wrap(i + w + 1)] - el[wrap(i - w)]; } el = o; }
    const mean = el.reduce((a, b) => a + b) / N; el = el.map(e => mean + (e - mean) * 0.85);
    // the corners, in the order he reads them; the three dips of the triple caution; the two jumps
    const cn = this.corners = CORNERS.map(([clip, a, b, deg, R]) => ({ clip, s: Math.round(a * N / len), end: Math.round(b * N / len), deg, R }));
    const lump = (i, A, w0, w1) => { for (let k = -30; k <= 30; k++) { const q = k < 0 ? k / w0 : k / w1; el[wrap(i + k)] += A * Math.exp(-0.5 * q * q); } };
    this.dips = [96, 124, 152].map(d => cn[2].end + d); for (const i of this.dips) { lump(i, -0.34, 3.2, 3.2); lump(i + 8, 0.16, 3, 3.4); }
    this.jumps = [78, 146].map(d => cn[14].end + d); lump(this.jumps[0], 0.80, 10, 6.5); lump(this.jumps[1], 0.95, 10, 7);
    for (const [c, d] of [[8, 70], [12, 105]]) lump(cn[c].end + d, 0.42, 9, 8);
    this.elev = el;
    // heightmap: base ground blended into the road and the crash-lab pad
    const H = this.H = new Float32Array(GN * GN), D = this.D = new Float32Array(GN * GN).fill(99), SD = this.SD = new Float32Array(GN * GN).fill(99), W = new Float32Array(GN * GN), E = new Float32Array(GN * GN), S = this.S = new Uint8Array(GN * GN).fill(1);
    const padH = this.padH = baseHeight(PAD.x, PAD.z) + 1;
    const spur = this.spur = []; { const from = [PAD.x + PAD.hx - 4, PAD.z + 6]; let bi = 0, bd = 1e9; pts.forEach((p, i) => { const d = Math.hypot(p[0] - from[0], p[1] - from[1]); if (d < bd) { bd = d; bi = i; } }); const n = Math.ceil(bd); for (let i = 0; i <= n; i++) { const t = i / n, e = t * t * (3 - 2 * t); spur.push([from[0] + (pts[bi][0] - from[0]) * t, from[1] + (pts[bi][1] - from[1]) * t, padH + (el[bi] - padH) * e]); } this.spurJoin = bi; }
    const RAD = 17, stamp = (a, b, ha, hb) => {
      const ex = b[0] - a[0], ez = b[1] - a[1], l2 = ex * ex + ez * ez, x0 = Math.max(0, Math.ceil(Math.min(a[0], b[0]) - RAD + HALF)), x1 = Math.min(SIZE, Math.floor(Math.max(a[0], b[0]) + RAD + HALF)), z0 = Math.max(0, Math.ceil(Math.min(a[1], b[1]) - RAD + HALF)), z1 = Math.min(SIZE, Math.floor(Math.max(a[1], b[1]) + RAD + HALF));
      for (let z = z0; z <= z1; z++) for (let x = x0; x <= x1; x++) { const px = x - HALF - a[0], pz = z - HALF - a[1], t = Math.max(0, Math.min(1, (px * ex + pz * ez) / l2)), dx = px - ex * t, dz = pz - ez * t, d2 = dx * dx + dz * dz; if (d2 > RAD * RAD) continue; const i = z * GN + x, d = Math.sqrt(d2), w = 1 / (0.5 + d2) ** 2.5; W[i] += w; E[i] += w * (ha + (hb - ha) * t); if (d < D[i]) { D[i] = d; SD[i] = dx * ez - dz * ex > 0 ? d : -d; } }
    };
    for (let i = 0; i < N; i += 2) { const j = wrap(i + 2); stamp(pts[i], pts[j], el[i], el[j]); }
    for (let z = 0; z < GN; z++) for (let x = 0; x < GN; x++) {
      const i = z * GN + x, X = x - HALF, Z = z - HALF; let h = baseHeight(X, Z); const d = D[i];
      if (d < RAD) { const r = E[i] / W[i] - 0.0028 * Math.min(d, 5) ** 2 - 0.13 * smooth(4.5, 6.1, d) * (1 - smooth(6.3, 8.6, d)); h = r + (h - r) * smooth(6.1, 16.5, d); if (d < ROAD_W + 0.5) S[i] = 0; }
      const px = Math.max(0, Math.abs(X - PAD.x) - PAD.hx), pz = Math.max(0, Math.abs(Z - PAD.z) - PAD.hz), pd = Math.hypot(px, pz);
      if (pd < 22) { h = padH + (h - padH) * smooth(1.5, 22, pd); if (pd <= 0) S[i] = 2; }
      H[i] = h;
    }
    this.makeNotes(); this.placeThings(); return this;
  }

  // ---- ground queries
  // smooth ground (quadratic B-spline over the 1 m grid) plus the road's own shape: crown, wheel ruts, loose berm
  base(x, z) {
    x += HALF; z += HALF; if (x < 1.5) x = 1.5; else if (x > SIZE - 2) x = SIZE - 2; if (z < 1.5) z = 1.5; else if (z > SIZE - 2) z = SIZE - 2;
    const xi = (x + 0.5) | 0, zi = (z + 0.5) | 0, u = x - xi, v = z - zi, a0 = 0.5 * (0.5 - u) * (0.5 - u), a2 = 0.5 * (0.5 + u) * (0.5 + u), a1 = 1 - a0 - a2, b0 = 0.5 * (0.5 - v) * (0.5 - v), b2 = 0.5 * (0.5 + v) * (0.5 + v), b1 = 1 - b0 - b2, H = this.H, i = zi * GN + xi, p = i - GN, q = i + GN;
    return b0 * (a0 * H[p - 1] + a1 * H[p] + a2 * H[p + 1]) + b1 * (a0 * H[i - 1] + a1 * H[i] + a2 * H[i + 1]) + b2 * (a0 * H[q - 1] + a1 * H[q] + a2 * H[q + 1]);
  }
  lateral(x, z) { // signed distance from the middle of the road, + to the left; 99 when far
    x += HALF; z += HALF; const xi = x | 0, zi = z | 0; if (xi < 0 || zi < 0 || xi >= SIZE || zi >= SIZE) return 99; const i = zi * GN + xi, S = this.SD, a = S[i], b = S[i + 1], c = S[i + GN], d = S[i + GN + 1]; if (Math.abs(a) > 9 || Math.abs(b) > 9 || Math.abs(c) > 9 || Math.abs(d) > 9) return 99; const u = x - xi, v = z - zi; return (a + (b - a) * u) * (1 - v) + (c + (d - c) * u) * v;
  }
  profile(d, x, z) { const e = Math.abs(d); if (e > 5.6) return 0; const n = noise(x * 0.045 + 7, z * 0.045), k = 0.55 + 0.6 * n, r = (e - 0.80) / 0.27, b = (e - 3.6 - n * 0.3) / 0.38; return -0.040 * k * Math.exp(-r * r) + 0.016 * k * Math.exp(-(e * e) / 0.09) + 0.038 * (0.7 + n * 0.5) * Math.exp(-b * b); }
  height(x, z) { const h = this.base(x, z), d = this.lateral(x, z); return d > 9 ? h : h + this.profile(d, x, z); }
  normal(x, z) {
    x += HALF; z += HALF; if (x < 1) x = 1; else if (x > SIZE - 2) x = SIZE - 2; if (z < 1) z = 1; else if (z > SIZE - 2) z = SIZE - 2;
    const xi = x | 0, zi = z | 0, u = x - xi, v = z - zi, i = zi * GN + xi, H = this.H; // smoothed slope so wheels don't feel grid edges
    const gx = (H[i + 1] - H[i - 1]) * 0.5 * (1 - u) + (H[i + 2] - H[i]) * 0.5 * u, gz = (H[i + GN] - H[i - GN]) * 0.5 * (1 - v) + (H[i + 2 * GN] - H[i]) * 0.5 * v, l = 1 / Math.sqrt(gx * gx + gz * gz + 1), n = this.nn;
    n[0] = -gx * l; n[1] = l; n[2] = -gz * l; return n;
  }
  surface(x, z) { const xi = Math.round(x + HALF), zi = Math.round(z + HALF); return xi < 0 || zi < 0 || xi > SIZE || zi > SIZE ? 1 : this.S[zi * GN + xi]; }
bump(x, z) { const s = this.surface(x, z); return s === 2 ? 0 : noise(x * 0.42 + 3, z * 0.42) * (s ? 0.022 : 0.016) + noise(x * 2.1 + 9, z * 2.1) * (s ? 0.007 : 0.0045); }
  roadDist(x, z) { const xi = Math.round(x + HALF), zi = Math.round(z + HALF); return xi < 0 || zi < 0 || xi > SIZE || zi > SIZE ? 99 : this.D[zi * GN + xi]; }
  nearestS(x, z, hint) { let bi = 0, bd = 1e9; const N = this.N, a = hint === undefined ? 0 : hint - 60, b = hint === undefined ? N : hint + 60; for (let k = a; k < b; k++) { const i = (k % N + N) % N, p = this.road[i], d = (p[0] - x) ** 2 + (p[1] - z) ** 2; if (d < bd) { bd = d; bi = i; } } return { i: bi, d: Math.sqrt(bd) }; }

  // ---- co-driver notes from curvature
  makeNotes() {
    const T = { sr: 'Sharp right', sl: 'Sharp left', mr: 'Medium right', ml: 'Medium left' }, cn = this.corners, notes = [];
    cn.forEach((c, k) => { if (c.clip === 'mlsl2') return; const left = c.deg > 0, sharp = c.R < 35, into = c.clip === 'mlsl', long = c.clip === 'mll' || c.clip === 'fmll'; notes.push({ s: c.s, end: into ? cn[k + 1].end : c.end, dir: left ? 'left' : 'right', grade: sharp ? 2 : 4, long, clip: c.clip, R: c.R, turn: Math.abs(c.deg) * Math.PI / 180, txt: into ? 'Medium left into sharp left' : T[(sharp ? 's' : 'm') + (left ? 'l' : 'r')] + (long ? ', long' : '') }); });
    const d = this.dips; notes.push({ s: d[0] - 34, end: d[0] - 12, caution: true, clip: 'down', txt: 'Downhill' }, { s: d[0] - 7, end: d[1] - 7, caution: true, clip: 'tc1', txt: 'Triple caution' }, { s: d[1] - 5, end: d[2] + 10, caution: true, clip: 'tc2', txt: 'Stay centre' });
    this.jumps.forEach((j, k) => notes.push({ s: j - 8, end: j + 8, jump: true, clip: 'dcj' + (k + 1), txt: 'Jump' })); notes.sort((a, b) => a.s - b.s); this.notes = notes;
  }

  // ---- things you can hit
  add(o) { o.id = this.obs.length; this.obs.push(o); const g = this.grid, C = 10; for (let z = Math.floor((o.z - o.r) / C); z <= Math.floor((o.z + o.r) / C); z++) for (let x = Math.floor((o.x - o.r) / C); x <= Math.floor((o.x + o.r) / C); x++) { const k = x * 1000 + z; (g.get(k) || g.set(k, []).get(k)).push(o); } return o; }
  box(x, y, z, hx, hy, hz, yaw, extra) { // solid box centred at x,y,z
    const c = Math.cos(yaw), s = Math.sin(yaw), P = []; for (const [n, e] of [[[1, 0, 0], hx], [[-1, 0, 0], hx], [[0, 1, 0], hy], [[0, -1, 0], hy], [[0, 0, 1], hz], [[0, 0, -1], hz]]) P.push([n[0] * c + n[2] * s, n[1], -n[0] * s + n[2] * c, e]);
    return this.add({ type: 'c', planes: P, x, y, z, r: Math.hypot(hx, hz), hy, yaw, hx, hz, ...extra });
  }
  wedge(x, y, z, hx, h, hz, yaw, extra) { // ramp climbing along local +z, base at y
    const o = this.box(x, y + h / 2, z, hx, h / 2, hz, yaw, extra), c = Math.cos(yaw), s = Math.sin(yaw), l = Math.hypot(h, 2 * hz), ny = 2 * hz / l, nz = -h / l; o.planes[2] = [nz * s, ny, nz * c, 0]; o.wedge = true; return o;
  }
  near(x0, z0, x1, z1) {
    const out = [], C = 10; for (let z = Math.floor(z0 / C); z <= Math.floor(z1 / C); z++) for (let x = Math.floor(x0 / C); x <= Math.floor(x1 / C); x++) { const l = this.grid.get(x * 1000 + z); if (l) for (const o of l) if (!o.gone && o.x + o.r > x0 && o.x - o.r < x1 && o.z + o.r > z0 && o.z - o.r < z1 && !out.includes(o)) out.push(o); } return out;
  }
  dist(o, x, y, z) { // signed distance to a solid
    const dx = x - o.x, dy = y - o.y, dz = z - o.z; if (o.type === 't') return dy > o.hy ? 9 : Math.hypot(dx, dz) - o.r; if (o.type === 's') return Math.hypot(dx, dy, dz) - o.r; let b = -1e9; for (const p of o.planes) b = Math.max(b, p[0] * dx + p[1] * dy + p[2] * dz - p[3]); return b;
  }
  // penetration of a point; `st` remembers the side it came in from, so it is always pushed back out that way
  pointHit(o, x, y, z, st) {
    const h = this.hitOut, dx = x - o.x, dy = y - o.y, dz = z - o.z, pad = 0.03;
    if (o.type === 't' || o.type === 's') { const s = o.type === 's' ? 1 : 0, d = Math.sqrt(dx * dx + dz * dz + s * dy * dy) + 1e-6, r = o.r + (s ? 0 : pad); if ((d >= r && !(st && st.on)) || (!s && dy > o.hy)) { if (st) st.on = false; return null; } let nx = dx / d, ny = s * dy / d, nz = dz / d;
      if (st) { if (!st.on) { st.on = true; st.nx = nx; st.ny = ny; st.nz = nz; } else { const c = nx * st.nx + ny * st.ny + nz * st.nz; if (d >= r && c > 0.2) { st.on = false; return null; } if (c < 0.35) { nx = st.nx; ny = st.ny; nz = st.nz; const a = dx * nx + s * dy * ny + dz * nz, q = d * d - a * a, e = q < r * r ? Math.sqrt(r * r - q) - a : 0; if (e <= 0) { st.on = false; return null; } h.nx = nx; h.ny = ny; h.nz = nz; h.pen = Math.min(e, 0.25); return h; } const k = 0.02; st.nx += (nx - st.nx) * k; st.ny += (ny - st.ny) * k; st.nz += (nz - st.nz) * k; } }
      h.nx = nx; h.ny = ny; h.nz = nz; h.pen = Math.min(r - d, 0.25); return h; }
    let best = -1e9, bi = 0; for (let i = 0; i < o.planes.length; i++) { const p = o.planes[i], d = p[0] * dx + p[1] * dy + p[2] * dz - p[3]; if (d > 0) { if (st) st.on = false; return null; } if (d > best) { best = d; bi = i; } } if (st) { if (st.on && st.f >= 0) bi = st.f; else { st.on = true; st.f = bi; } } const p = o.planes[bi]; h.nx = p[0]; h.ny = p[1]; h.nz = p[2]; h.pen = Math.min(-(p[0] * dx + p[1] * dy + p[2] * dz - p[3]), 0.3); return h;
  }
  wheelHit(o, cx, cy, cz, ax, ay, az, R, W) {
    const h = this.hitOut, dx = cx - o.x, dy = cy - o.y, dz = cz - o.z, sup = (x, y, z) => { const a = Math.abs(x * ax + y * ay + z * az); return R * Math.sqrt(Math.max(0, 1 - a * a)) + W * 0.5 * a; };
    if (o.gone) return null;
    if (o.type === 't') { if (dy > o.hy) return null; const d = Math.hypot(dx, dz) + 1e-6, nx = dx / d, nz = dz / d, p = o.r + sup(nx, 0, nz) - d; if (p <= 0) return null; h.nx = nx; h.ny = 0; h.nz = nz; h.pen = Math.min(p, 0.2); return h; }
    if (o.type === 's') { const d = Math.hypot(dx, dy, dz) + 1e-6, nx = dx / d, ny = dy / d, nz = dz / d, p = o.r + sup(nx, ny, nz) - d; if (p <= 0) return null; h.nx = nx; h.ny = ny; h.nz = nz; h.pen = Math.min(p, 0.2); return h; }
    let best = -1e9, bp = null; for (const p of o.planes) { const d = p[0] * dx + p[1] * dy + p[2] * dz - p[3] - sup(p[0], p[1], p[2]); if (d > 0) return null; if (d > best) { best = d; bp = p; } } h.nx = bp[0]; h.ny = bp[1]; h.nz = bp[2]; h.pen = Math.min(-best, 0.2); return h;
  }
  push(o, fx, fz, F, car) { // breakable things collect impulse and give way
    if (!o.hp || F < 1500) return; o.took = (o.took || 0) + F / 2000; if (o.took > o.hp && !o.gone) { o.gone = true; const l = Math.hypot(fx, fz) + 1e-6; this.brokenObs.push({ o, dx: fx / l, dz: fz / l, v: car.frame.abs, vx: car.frame.v[0], vz: car.frame.v[2] }); }
  }
  repair() { for (const o of this.obs) { if (o.gone && !o.never) o.gone = false; o.took = 0; } this.brokenObs.length = 0; }

  placeThings() {
    this.obs = []; this.grid = new Map(); const r = rng(4242); this.trees = []; this.rocks = []; this.signs = []; this.solids = [];
    const padD = (x, z) => Math.hypot(Math.max(0, Math.abs(x - PAD.x) - PAD.hx), Math.max(0, Math.abs(z - PAD.z) - PAD.hz));
    const roadD = (x, z) => { const d = this.roadDist(x, z); return d; };
    const near = new Uint8Array(101 * 101); for (const p of this.road) for (let a = -6; a <= 6; a++) for (let b = -6; b <= 6; b++) { const x = Math.floor((p[0] + HALF) / 10) + a, z = Math.floor((p[1] + HALF) / 10) + b; if (x >= 0 && z >= 0 && x < 101 && z < 101 && a * a + b * b < 38) near[z * 101 + x] = 1; }
    const plant = (x, z, kind, scale, yaw) => { const y = this.base(x, z), rad = [0.17, 0.05, 0.17][kind] * scale, t = { x, y, z, kind, scale, yaw, rad }; this.trees.push(t); const o = this.add({ type: 't', x, y, z, r: rad, hy: [8, 1.6, 7][kind] * scale, soft: 1 }); o.hp = kind === 1 ? 260 : rad < 0.12 ? 2600 + rad * 24000 : 0; t.o = o; o.tree = t; };
    for (let gz = -HALF + 6; gz < HALF - 6; gz += 5) for (let gx = -HALF + 6; gx < HALF - 6; gx += 5) {
      const x = gx + r() * 5, z = gz + r() * 5, dens = noise(x / 42 + 11, z / 42 + 5), nr = near[Math.floor((z + HALF) / 10) * 101 + Math.floor((x + HALF) / 10)], q = r(), kindR = r(), sz = r(), yaw = r() * 6.28, far = Math.max(Math.abs(x), Math.abs(z)), belt = smooth(395, 470, far);
      if (q > (nr ? 0.085 : 0.05) + Math.max(0, dens) * 0.30 + belt * 0.30) continue; if (padD(x, z) < 9) continue;
      const grove = noise(x / 70 + 31, z / 70 + 17), rd = roadD(x, z), kind = kindR < 0.09 + Math.max(0, grove - 0.15) * 0.5 + belt * 0.12 ? 0 : kindR > 0.90 - belt * 0.25 - Math.max(0, -grove - 0.2) * 0.3 ? 2 : 1;
      if (rd < [9.5, 8.4, 12][kind] + sz * 3) continue; plant(x, z, kind, kind === 1 ? 0.42 + sz * sz * 0.75 + (rd > 20 ? 0.12 : 0) : kind === 0 ? 0.72 + sz * 0.5 : 0.70 + sz * 0.55, yaw);
    }
    const rock = (x, z, R) => { const y = this.height(x, z) + R * (0.05 + r() * 0.3); this.rocks.push({ o: this.add({ type: 's', x, y, z, r: R * 0.94, hy: R, hard: 1 }), x, y, z, R, yaw: r() * 6.28 }); };
    for (let k = 0; k < 330; k++) { const i = Math.floor(r() * this.N), s = r() < 0.5 ? 1 : -1, d = 7.6 + r() * 7, p = this.road[i], t = this.dir[i], x = p[0] + t[1] * d * s, z = p[1] - t[0] * d * s; if (this.roadDist(x, z) > 7.4 && padD(x, z) > 6 && !(i < 30 || i > this.N - 30)) rock(x, z, 0.13 + r() ** 3 * 0.55); }
    for (let k = 0; k < 200; k++) { const x = (r() - 0.5) * 940, z = (r() - 0.5) * 940; if (this.roadDist(x, z) > 9 && padD(x, z) > 12) rock(x, z, 0.3 + r() ** 3 * 1.1); }
    // chevron boards on the outside of the tight corners
    for (const n of this.notes) if (!n.jump && n.grade <= 2 && !n.caution) { const cnt = n.grade <= 2 ? 4 : 3; for (let k = 0; k < cnt; k++) { const i = Math.round(n.s + (n.end - n.s) * (0.3 + k * 0.5 / cnt)) % this.N, s = n.dir === 'left' ? -1 : 1, p = this.road[i], t = this.dir[i], x = p[0] + t[1] * 7.6 * s, z = p[1] - t[0] * 7.6 * s; if (this.roadDist(x, z) < 6.8) continue; const y = this.height(x, z), yaw = Math.atan2(t[0], t[1]) + s * -0.75; this.signs.push({ x, y, z, yaw, dir: n.dir, o: this.box(x, y + 0.6, z, 0.55, 0.6, 0.04, yaw, { hp: 70, soft: 0.25 }) }); } }
    this.tape = [];
    // concrete power poles with their wires, one long line beside the road
    this.poles = []; for (let i = 24, side = 1; i < this.N - 20; i += 46) { const c0 = this.corners.find(c => i > c.s - 30 && i < c.end + 30), p = this.road[i], t = this.dir[i], d = 12.5, x = p[0] + t[1] * d * side, z = p[1] - t[0] * d * side; if (c0 || roadD(x, z) < 11.5 || padD(x, z) < 8) { this.poles.push(null); if (r() < 0.5) side = -side; continue; } const y = this.base(x, z), o = this.add({ type: 't', x, y, z, r: 0.15, hy: 8, hard: 1 }); this.poles.push({ x, y, z, yaw: Math.atan2(t[0], t[1]), side, o, lean: (r() - 0.5) * 0.05 }); for (const q of this.trees) if (Math.hypot(q.x - x, q.z - z) < 3) { q.cut = true; q.o.gone = q.o.never = true; } }
    this.logs = []; for (let k = 0; k < 0; k++) { const i = Math.floor(r() * this.N), s = r() < 0.5 ? 1 : -1, p = this.road[i], t = this.dir[i], d = 9.5 + r() * 3, x = p[0] + t[1] * d * s, z = p[1] - t[0] * d * s; if (Math.abs(this.curv[i]) > 0.02 || this.roadDist(x, z) < 8.5 || padD(x, z) < 10 || i < 40) continue; const y = this.base(x, z), yaw = Math.atan2(t[0], t[1]); this.logs.push({ x, y, z, yaw }); this.box(x, y + 0.55, z, 0.95, 0.65, 2.1, yaw, { hard: 1 }); for (const tr of this.trees) if (!tr.cut && Math.hypot(tr.x - x, tr.z - z) < 3.4) { tr.cut = true; tr.o.gone = true; tr.o.never = true; } }
    this.trees = this.trees.filter(t => !t.cut);
    // canopy map: where the forest is dense the ground is darker and covered in litter
    { const C = this.canopyN = 501, c = new Float32Array(C * C); for (const t of this.trees) { const R = [1.6, 2.1, 4.2][t.kind] * t.scale + 0.6, x0 = (t.x + HALF) / 2, z0 = (t.z + HALF) / 2; for (let b = Math.ceil(z0 - R); b <= z0 + R; b++) for (let a = Math.ceil(x0 - R); a <= x0 + R; a++) if (a >= 0 && b >= 0 && a < C && b < C) { const q = 1 - Math.hypot(a - x0, b - z0) / R; if (q > 0) c[b * C + a] += q * 0.9; } } this.canopy = c; }
    // start arch legs
    const p0 = this.road[0], t0 = this.dir[0]; for (const s of [1, -1]) { const x = p0[0] + t0[1] * 6.1 * s, z = p0[1] - t0[0] * 6.1 * s; this.add({ type: 't', x, y: this.height(x, z), z, r: 0.38, hy: 5, soft: 0.05 }); }
    this.start = { x: p0[0], z: p0[1], yaw: Math.atan2(t0[0], t0[1]) };
    // crash lab
    const L = (u, v) => [PAD.x + u, PAD.z + v], y = this.padH, hard = { hard: 1 }, lab = this.lab = { y }, E = Math.PI / 2, put = (name, o) => { lab[name] = o; this.solids.push(o); };
    put('wall', this.box(...[L(74, -24)].map(([x, z]) => [x, y + 0.9, z])[0], 5, 1.1, 0.8, E, { ...hard, kind: 'wall' }));
    { const [x, z] = L(72, -8); lab.pole = this.add({ type: 't', x, y, z, r: 0.16, hy: 4.2, hard: 1 }); this.solids.push(Object.assign(lab.pole, { kind: 'pole' })); }
    { const [x, z] = L(-8, 14); put('cork', this.wedge(x, y, z, 0.62, 1.15, 4.6, E, { ...hard, kind: 'ramp' })); }
    { const [x, z] = L(-22, 33); put('jump', this.wedge(x, y, z, 2.2, 2.1, 5.5, E, { ...hard, kind: 'ramp' })); }
    for (let k = 0; k < 4; k++) { const [x, z] = L(-60 + k * 2.4, -36); this.solids.push(this.box(x, y + 0.42, z, 1.15, 0.42, 0.3, 0, { ...hard, kind: 'barrier' })); }
  }
}
