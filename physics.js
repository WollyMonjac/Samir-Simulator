// Vehicle dynamics.
//  Driving: one rigid chassis on four sprung wheels; the driving itself lives in dynamics.js.
//  Crashing: the instant something solid is about to touch the car it becomes ~270 masses on ~1,800 springs that bend and
//  tear. When it has settled, the bent shape becomes the new rigid chassis, wonky wheels and all.
import { WHEEL_R } from './structure.js';
import { Dynamics, SURF } from './dynamics.js';
export { WHEEL_R, SURF };
export const HZ = 2000, DT = 1 / HZ;
const G = 9.81, hypot3 = (x, y, z) => Math.sqrt(x * x + y * y + z * z), clamp = (v, a, b) => v < a ? a : v > b ? b : v;

export class Car {
  constructor(def, world) {
    const S = this.spec = def.spec; this.def = def; this.world = world; const n = this.n = def.nodes.length, m = this.nb = def.beams.length, f = k => new Float64Array(k);
    this.x = f(n * 3); this.v = f(n * 3); this.f = f(n * 3); this.m = f(n); this.im = f(n); this.rest = f(n * 3); this.loc = f(n * 3); this.dmg = f(n);
    this.ba = new Int32Array(m); this.bb = new Int32Array(m); this.bt = new Uint8Array(m); this.broken = new Uint8Array(m); this.stress = new Float32Array(m);
    for (const k of ['L0', 'Lo', 'k', 'c', 'fy', 'fy0', 'fbr', 'Lmax']) this[k] = f(m);
    def.nodes.forEach((q, i) => { this.m[i] = q.m; this.im[i] = 1 / q.m; this.rest.set([q.x, q.y, q.z], i * 3); }); this.mass = def.nodes.reduce((s, q) => s + q.m, 0);
    def.beams.forEach((b, i) => { this.ba[i] = b.a * 3; this.bb[i] = b.b * 3; this.bt[i] = b.t; this.k[i] = b.k; this.c[i] = b.c; this.fy0[i] = b.y; this.fbr[i] = b.br; const p = def.nodes[b.a], q = def.nodes[b.b]; this.Lo[i] = Math.hypot(p.x - q.x, p.y - q.y, p.z - q.z) * (b.t === 1 ? b.s : 1); this.Lmax[i] = this.Lo[i] * (1 + b.e); });
    this.np = def.points.length; this.pt = new Int32Array(this.np * 4); this.pm = f(this.np);
    def.points.forEach((p, i) => { p.forEach((q, j) => this.pt[i * 4 + j] = q); const w = {}; p.forEach(q => w[q] = (w[q] || 0) + 0.25); this.pm[i] = 1 / Object.entries(w).reduce((s, [q, a]) => s + a * a / this.m[q], 0); });
    this.att = def.beams.map(b => b.attach); this.allB = Int32Array.from({ length: m }, (_, i) => i); this.allN = Int32Array.from({ length: n }, (_, i) => i);
    this.ground = Int32Array.from(def.nodes.map((q, i) => i).filter(i => def.nodes[i].coll)); this.cabin = def.nodes.map((q, i) => i).filter(i => /^c[4-7],/.test(def.nodes[i].name));
    this.parts = def.parts; this.partOf = def.nodes.map(q => q.part);
    // hub position relative to the chassis nodes it hangs from
    this.wheels = def.wheels.map(w => { const c = [0, 0, 0]; let M = 0; for (const i of w.react) { M++; for (let k = 0; k < 3; k++) c[k] += this.rest[i * 3 + k]; } return { ...w, rc: c.map(v => v / M), q: [0, 0, 0, 1], R: f(9), F: f(3), T: f(3), P: f(3), V: f(3), O: f(3), mP: f(3), mR: f(9) }; });
    this.input = { throttle: 0, brake: 0, steer: 0, hand: 0, clutch: 0 }; this.assist = { abs: true, tc: 0.5 }; this.auto = true;
    this.frame = { p: [0, 0, 0], q: [0, 0, 0, 1], v: [0, 0, 0] }; this.R = f(9); this.com = f(3); this.vel = f(3); this.om = f(3); this.q = [0, 0, 0, 1]; this.I = f(9); this.iI = f(9); this.offP = f(3);
    this.wet = 0; this.free = []; this.sparks = []; this.events = []; this.pairs = []; this.old = new Map(); this.rub = [];
    this.reset(0, 0, 0, 0);
  }

  // ---------------------------------------------------------------- placing
  reset(px, py, pz, yaw, speed = 0, pitch = 0, roll = 0) {
    const cy = Math.cos(yaw), sy = Math.sin(yaw), cp = Math.cos(pitch), sp = Math.sin(pitch), cr = Math.cos(roll), sr = Math.sin(roll), rot = (x, y, z) => { const a = x * cr - y * sr, b = x * sr + y * cr, y2 = b * cp - z * sp, z2 = b * sp + z * cp; return [a * cy + z2 * sy, y2, -a * sy + z2 * cy]; }, d = rot(0, 0, 1);
    for (let i = 0; i < this.n; i++) { const r = rot(this.rest[i * 3], this.rest[i * 3 + 1], this.rest[i * 3 + 2]); for (let k = 0; k < 3; k++) { this.x[i * 3 + k] = [px, py, pz][k] + r[k]; this.v[i * 3 + k] = d[k] * speed; } }
    this.L0.set(this.Lo); this.fy.set(this.fy0); this.broken.fill(0); this.stress.fill(0); this.dmg.fill(0); this.f.fill(0);
    this.steer = 0; this.boost = 0; this.gear = speed > 3 ? this.gearFor(speed) : 1; this.shiftT = 0; this.we = speed > 3 ? speed / WHEEL_R * this.ratio() : 110; this.rpm = this.we * 9.549; this.sleepT = 0; this.asleep = false;
    this.defEnergy = 0; this.impact = 0; this.totalDef = 0; this.engineHealth = 1; this.coolant = 1; this.lost = {}; this.loose = {}; this.scrape = 0; this.quiet = 0; this.touch = 0; this.free.length = 0; this.sparks.length = 0; this.events.length = 0; this.pairs.length = 0; this.old.clear(); this.rub.length = 0; this.noseCrush = 0; this.box = null; this.time = 0;
    const st = this.mass * G; for (const w of this.wheels) { const l = this.spec.af - this.spec.ar, z = this.spec.cg[1]; w.stat = st * (w.front ? (z - this.spec.ar) / l : (this.spec.af - z) / l) / 2; Object.assign(w, { on: true, spin: speed / WHEEL_R, ang: 0, ux: 0, uy: 0, comp: 0, vu: 0, load: w.stat, slip: 0, fx: 0, fy: 0, surf: 0, contact: false, flat: 0, toe: 0, camber: w.front ? -0.03 : -0.02, set: 0, abuse: 0, steer: 0, cx: 0, cy: 0, cz: 0, ax: 1, ay: 0, az: 0, hx: 0, hy: 0, hz: 1, slipAng: 0, brakeT: 0, h: 0, sg: 0 }); w.q = [0, 0, 0, 1]; }
    for (const w of this.wheels) w.jam = 0; this.main = null; this.frame.q = [0, 0, 0, 1]; polar24(this); this.mode = 'soft'; this.toRigid();
    // sit on the springs from the start
    for (const w of this.wheels) { w.vu = 0; } this.updateFrame();
  }
  place(px, pz, yaw, speed = 0, lift = 0.005) { // stand on the ground, tilted to match it
    const h = (a, b) => this.world.height(px + a * Math.sin(yaw) + b * Math.cos(yaw), pz + a * Math.cos(yaw) - b * Math.sin(yaw)), F = this.spec.af, B = this.spec.ar, t = this.spec.track / 2, a = h(F, t), b = h(F, -t), c = h(B, t), d = h(B, -t), f = (a + b) / 2, r = (c + d) / 2;
    this.reset(px, r + (f - r) * (-B) / (F - B) + lift, pz, yaw, speed, -Math.atan2(f - r, F - B), Math.atan2((a + c) / 2 - (b + d) / 2, 2 * t));
  }
  ratio() { return this.gear > 0 ? this.spec.gears[this.gear - 1] : this.gear < 0 ? -14.5 : 0; }
  gearFor(v) { let g = 1; const L = this.spec.gears; while (g < L.length && v / WHEEL_R * L[g] * 9.549 > this.spec.limit * 0.62) g++; return g; }

  // ---------------------------------------------------------------- rigid <-> soft
  toSoft() {
    if (this.mode === 'soft') return; this.syncNodes(); this.mode = 'soft'; this.quiet = 0; this.old.clear(); this.sleepT = 0; this.asleep = false;
    for (const w of this.wheels) { const q = qmul(this.q, w.mq || [0, 0, 0, 1]); w.q = q; }
  }
  syncNodes() { // nodes follow the rigid chassis
    const { x, v, loc, R, com, vel, om } = this, L = this.main || this.allN;
    for (let j = 0; j < L.length; j++) { const a = L[j] * 3, u = loc[a], s = loc[a + 1], t = loc[a + 2], rx = R[0] * u + R[1] * s + R[2] * t, ry = R[3] * u + R[4] * s + R[5] * t, rz = R[6] * u + R[7] * s + R[8] * t; x[a] = com[0] + rx; x[a + 1] = com[1] + ry; x[a + 2] = com[2] + rz; v[a] = vel[0] + om[1] * rz - om[2] * ry; v[a + 1] = vel[1] + om[2] * rx - om[0] * rz; v[a + 2] = vel[2] + om[0] * ry - om[1] * rx; }
  }
  components() { // what is still attached to the cabin, and what has come off or is flapping
    const n = this.n, p = new Int32Array(n).map((_, i) => i), find = i => { while (p[i] !== i) i = p[i] = p[p[i]]; return i; }, hang = {}; for (const a of Object.keys(this.loose)) if (!this.lost[a]) hang[a] = 1;
    for (let i = 0; i < this.nb; i++) if (!this.broken[i] && this.bt[i] === 0 && !(this.att[i] && hang[this.att[i]])) p[find(this.ba[i] / 3)] = find(this.bb[i] / 3);
    const root = find(this.cabin[0]), main = [], rest = []; for (let i = 0; i < n; i++) (find(i) === root ? main : rest).push(i); this.main = Int32Array.from(main); this.isMain = new Uint8Array(n); main.forEach(i => this.isMain[i] = 1); this.debN = Int32Array.from(rest); this.debB = Int32Array.from(this.allB.filter(i => !this.broken[i] && !(this.isMain[this.ba[i] / 3] && this.isMain[this.bb[i] / 3]))); this.debRest = rest.length ? 0 : 9; this.anchors = Int32Array.from(new Set([...this.debB].flatMap(i => [this.ba[i] / 3, this.bb[i] / 3]).filter(i => this.isMain[i])));
  }
  toRigid() {
    this.components(); const { x, v, m, com, vel, om, I } = this, L = this.main; let M = 0; com.fill(0); vel.fill(0); I.fill(0);
    for (const i of L) { const a = i * 3; M += m[i]; for (let k = 0; k < 3; k++) { com[k] += m[i] * x[a + k]; vel[k] += m[i] * v[a + k]; } } for (let k = 0; k < 3; k++) { com[k] /= M; vel[k] /= M; }
    polar24(this); const q = this.q = [...this.frame.q], R = this.R; quatMat(q, R); let lx = 0, ly = 0, lz = 0; const J = [0, 0, 0, 0, 0, 0];
    for (const i of L) { const a = i * 3, X = x[a] - com[0], Y = x[a + 1] - com[1], Z = x[a + 2] - com[2], vx = v[a] - vel[0], vy = v[a + 1] - vel[1], vz = v[a + 2] - vel[2], w = m[i]; lx += w * (Y * vz - Z * vy); ly += w * (Z * vx - X * vz); lz += w * (X * vy - Y * vx); const u = R[0] * X + R[3] * Y + R[6] * Z, s = R[1] * X + R[4] * Y + R[7] * Z, t = R[2] * X + R[5] * Y + R[8] * Z; this.loc[a] = u; this.loc[a + 1] = s; this.loc[a + 2] = t; J[0] += w * (s * s + t * t); J[1] += w * (u * u + t * t); J[2] += w * (u * u + s * s); J[3] -= w * u * s; J[4] -= w * u * t; J[5] -= w * s * t; }
     I.set([J[0], J[3], J[4], J[3], J[1], J[5], J[4], J[5], J[2]]); inv3(I, this.iI); this.M = M;
    const L_ = [R[0] * lx + R[3] * ly + R[6] * lz, R[1] * lx + R[4] * ly + R[7] * lz, R[2] * lx + R[5] * ly + R[8] * lz], iI = this.iI, w0 = iI[0] * L_[0] + iI[1] * L_[1] + iI[2] * L_[2], w1 = iI[3] * L_[0] + iI[4] * L_[1] + iI[5] * L_[2], w2 = iI[6] * L_[0] + iI[7] * L_[1] + iI[8] * L_[2];
    om[0] = R[0] * w0 + R[1] * w1 + R[2] * w2; om[1] = R[3] * w0 + R[4] * w1 + R[5] * w2; om[2] = R[6] * w0 + R[7] * w1 + R[8] * w2;
    const o = this.frame.p; for (let k = 0; k < 3; k++) this.offP[k] = R[k] * (o[0] - com[0]) + R[3 + k] * (o[1] - com[1]) + R[6 + k] * (o[2] - com[2]);
    for (const w of this.wheels) { this.fitMount(w, 20); const dx = w.O[0] - com[0], dy = w.O[1] - com[1], dz = w.O[2] - com[2]; w.mP[0] = R[0] * dx + R[3] * dy + R[6] * dz; w.mP[1] = R[1] * dx + R[4] * dy + R[7] * dz; w.mP[2] = R[2] * dx + R[5] * dy + R[8] * dz; w.mq = qmul([-q[0], -q[1], -q[2], q[3]], w.q); }
    for (const w of this.wheels) { let c = 0; if (this.totalDef > 200) for (const i of this.ground) { const a = i * 3, dx = x[a] - w.cx, dy = x[a + 1] - w.cy, dz = x[a + 2] - w.cz, s = dx * w.ax + dy * w.ay + dz * w.az; if (Math.abs(s) < this.spec.wheelW * 0.55 && dx * dx + dy * dy + dz * dz - s * s < 0.29 * 0.29) c++; } w.jam = Math.min(4, c); }
    this.hull = Int32Array.from(L.filter(i => this.def.nodes[i].coll)); this.mode = 'rigid'; this.old.clear(); this.pairs.length = 0; this.rub.length = 0;
  }
  // frame of one corner from the chassis nodes around it: carries bent geometry straight into the handling
  fitMount(w, iters) {
    const { x, v, rest } = this, L = w.react, k = 1 / L.length, rc = w.rc; let cx = 0, cy = 0, cz = 0, vx = 0, vy = 0, vz = 0; for (const i of L) { const a = i * 3; cx += x[a]; cy += x[a + 1]; cz += x[a + 2]; vx += v[a]; vy += v[a + 1]; vz += v[a + 2]; } cx *= k; cy *= k; cz *= k; vx *= k; vy *= k; vz *= k;
    const A = TMP; A.fill(0); let lx = 0, ly = 0, lz = 0, J = 0; for (const i of L) { const a = i * 3, X = x[a] - cx, Y = x[a + 1] - cy, Z = x[a + 2] - cz, u = rest[a] - rc[0], s = rest[a + 1] - rc[1], t = rest[a + 2] - rc[2], p = v[a] - vx, q = v[a + 1] - vy, r = v[a + 2] - vz; A[0] += X * u; A[1] += X * s; A[2] += X * t; A[3] += Y * u; A[4] += Y * s; A[5] += Y * t; A[6] += Z * u; A[7] += Z * s; A[8] += Z * t; lx += Y * r - Z * q; ly += Z * p - X * r; lz += X * q - Y * p; J += X * X + Y * Y + Z * Z; }
    polarQuat(A, w.q, iters); quatMat(w.q, w.R); J = 1 / (J * 0.667 + 1e-6); const R = w.R, u = w.hub[0] - rc[0], s = w.hub[1] - rc[1], t = w.hub[2] - rc[2]; w.wx = lx * J; w.wy = ly * J; w.wz = lz * J; w.P[0] = cx; w.P[1] = cy; w.P[2] = cz; w.V[0] = vx; w.V[1] = vy; w.V[2] = vz; w.O[0] = cx + R[0] * u + R[1] * s + R[2] * t; w.O[1] = cy + R[3] * u + R[4] * s + R[5] * t; w.O[2] = cz + R[6] * u + R[7] * s + R[8] * t;
  }

  // ---------------------------------------------------------------- one step
  step(dt) {
    if (this.mode === 'rigid') {
      this.stepRigid(dt); if (this.mode === 'rigid' && this.debN.length && this.debRest < 1.5) this.stepDebris(dt);
    } else this.stepSoft(dt);
    if (this.free.length) this.stepFree(dt);
  }

  addAt(w, P, x, y, z, fx, fy, fz) { const F = w.F, T = w.T, rx = x - P[0], ry = y - P[1], rz = z - P[2]; F[0] += fx; F[1] += fy; F[2] += fz; T[0] += ry * fz - rz * fy; T[1] += rz * fx - rx * fz; T[2] += rx * fy - ry * fx; }
  hitWheel(w, Q, along, side, dt) { // knocks bend the suspension, big ones tear it off
    if (Q > this.impact) this.impact = Q; const e = Math.max(0, Q - 3.6e4) * dt; if (!e) return; w.abuse += e; this.totalDef += e; const i = this.wheels.indexOf(w); w.toe = clamp(w.toe + e * 1.1e-4 * (side * w.side < 0 ? -1 : 1) * (w.front ? 1 : 0.6), -0.3, 0.3); w.camber = clamp(w.camber + e * 1.4e-4 * -Math.sign(side * w.side || 1), -0.35, 0.35); w.set = clamp(w.set - e * 7e-5 * Math.sign(along), -0.13, 0.13);
    if (!w.flat && w.abuse > 220) { w.flat = 1; this.events.push({ type: 'flat', part: i }); } if (w.abuse > 1500) this.dropWheel(i);
  }
  dropWheel(i) { const w = this.wheels[i]; if (!w.on) return; w.on = false; this.lost['wheel' + i] = 1; this.events.push({ type: 'lost', part: 'wheel' + i }); const v = w.V, o = [w.cx, w.cy, w.cz], rx = o[0] - w.P[0], ry = o[1] - w.P[1], rz = o[2] - w.P[2]; this.free.push({ i, p: o, v: [v[0] + w.wy * rz - w.wz * ry + (Math.random() - .5) * 2, v[1] + w.wz * rx - w.wx * rz + 1.5, v[2] + w.wx * ry - w.wy * rx + (Math.random() - .5) * 2], a: [w.ax, w.ay, w.az], u: [...upFrom(w)], w: [w.ax * w.spin * 0.7, w.ay * w.spin * 0.7, w.az * w.spin * 0.7], side: w.side, still: 0, flat: w.flat }); }
  stepRigid(dt) {
    const { R, com, vel, om, world } = this; this.time += dt; this.sp = R[2] * vel[0] + R[5] * vel[1] + R[8] * vel[2]; this.steering(dt); this.drivetrain(dt); this.antiRoll(); let Fx = 0, Fy = -this.M * G, Fz = 0, Tx = 0, Ty = 0, Tz = 0;
    const vv = hypot3(vel[0], vel[1], vel[2]), dr = 0.50 * vv; Fx -= dr * vel[0]; Fy -= dr * vel[1]; Fz -= dr * vel[2]; const df = this.lost.wing ? 0.2 : this.spec.dyn.down; { const q = df * this.sp * this.sp; Fx -= R[1] * q; Fy -= R[4] * q; Fz -= R[7] * q; }
    for (const w of this.wheels) { const p = w.mP, O = w.O; O[0] = com[0] + R[0] * p[0] + R[1] * p[1] + R[2] * p[2]; O[1] = com[1] + R[3] * p[0] + R[4] * p[1] + R[5] * p[2]; O[2] = com[2] + R[6] * p[0] + R[7] * p[1] + R[8] * p[2]; matQuat(R, w.mq, w.R); w.P[0] = com[0]; w.P[1] = com[1]; w.P[2] = com[2]; w.V[0] = vel[0]; w.V[1] = vel[1]; w.V[2] = vel[2]; w.wx = om[0]; w.wy = om[1]; w.wz = om[2]; this.corner(w, w.R, O, com, vel, om[0], om[1], om[2], dt); Fx += w.F[0]; Fy += w.F[1]; Fz += w.F[2]; Tx += w.T[0]; Ty += w.T[1]; Tz += w.T[2]; }
    // underbody and bodywork touching the ground: slides and scrapes; a real thump wakes the soft body
    const H = this.hull, loc = this.loc, lowest = this.lowClear; let clear = 9;
    if (lowest === undefined || lowest < 0.35 + vv * 0.03 || (this.hc = (this.hc | 0) + 1) % 16 === 0) { for (let j = 0; j < H.length; j++) { const a = H[j] * 3, u = loc[a], s = loc[a + 1], t = loc[a + 2], rx = R[0] * u + R[1] * s + R[2] * t, ry = R[3] * u + R[4] * s + R[5] * t, rz = R[6] * u + R[7] * s + R[8] * t, X = com[0] + rx, Z = com[2] + rz, g = com[1] + ry - world.height(X, Z) - 0.012; if (g < clear) clear = g; if (g >= 0) continue;
        const n = world.normal(X, Z), n0 = n[0], n1 = n[1], n2 = n[2], vx = vel[0] + om[1] * rz - om[2] * ry, vy = vel[1] + om[2] * rx - om[0] * rz, vz = vel[2] + om[0] * ry - om[1] * rx, vn = vx * n0 + vy * n1 + vz * n2; if (vn < (this.rest[a + 1] < 0.45 ? -5.2 : -2.6)) { this.toSoft(); return; }
        const N = clamp(-g * 2.4e5 - 3500 * vn, 0, 3e4), tx = vx - vn * n0, ty = vy - vn * n1, tz = vz - vn * n2, ts = hypot3(tx, ty, tz) + 1e-3, sf = world.surface(X, Z), q = Math.min(SURF[sf].body * N, ts * 900) / ts, fx = n0 * N - tx * q, fy = n1 * N - ty * q, fz = n2 * N - tz * q; Fx += fx; Fy += fy; Fz += fz; Tx += ry * fz - rz * fy; Ty += rz * fx - rx * fz; Tz += rx * fy - ry * fx; this.scrape += N * ts * dt; if (ts > 5 && N > 1500 && this.sparks.length < 40 && Math.random() < 0.1) this.sparks.push(X, com[1] + ry, Z, vx, vz, sf); if (N > this.impact) this.impact = N; } this.lowClear = clear; }
    const k = dt / this.M; vel[0] += Fx * k; vel[1] += Fy * k; vel[2] += Fz * k; com[0] += vel[0] * dt; com[1] += vel[1] * dt; com[2] += vel[2] * dt;
    // Euler's equations in body axes
    const w0 = R[0] * om[0] + R[3] * om[1] + R[6] * om[2], w1 = R[1] * om[0] + R[4] * om[1] + R[7] * om[2], w2 = R[2] * om[0] + R[5] * om[1] + R[8] * om[2], t0 = R[0] * Tx + R[3] * Ty + R[6] * Tz, t1 = R[1] * Tx + R[4] * Ty + R[7] * Tz, t2 = R[2] * Tx + R[5] * Ty + R[8] * Tz, I = this.I, iI = this.iI, h0 = I[0] * w0 + I[1] * w1 + I[2] * w2, h1 = I[3] * w0 + I[4] * w1 + I[5] * w2, h2 = I[6] * w0 + I[7] * w1 + I[8] * w2, a0 = t0 - (w1 * h2 - w2 * h1), a1 = t1 - (w2 * h0 - w0 * h2), a2 = t2 - (w0 * h1 - w1 * h0);
    const n0 = w0 + (iI[0] * a0 + iI[1] * a1 + iI[2] * a2) * dt, n1 = w1 + (iI[3] * a0 + iI[4] * a1 + iI[5] * a2) * dt, n2 = w2 + (iI[6] * a0 + iI[7] * a1 + iI[8] * a2) * dt; om[0] = R[0] * n0 + R[1] * n1 + R[2] * n2; om[1] = R[3] * n0 + R[4] * n1 + R[5] * n2; om[2] = R[6] * n0 + R[7] * n1 + R[8] * n2;
    const q = this.q, hx = om[0] * dt / 2, hy = om[1] * dt / 2, hz = om[2] * dt / 2, [a, b, c, d] = q; q[0] += hx * d + hy * c - hz * b; q[1] += hy * d + hz * a - hx * c; q[2] += hz * d + hx * b - hy * a; q[3] -= hx * a + hy * b + hz * c; const l = 1 / Math.hypot(q[0], q[1], q[2], q[3]); q[0] *= l; q[1] *= l; q[2] *= l; q[3] *= l; quatMat(q, R);
  }

  beams(L, dt) {
    const { x, v, f, ba, bb, bt, broken, L0, Lo, k, c, fy, fbr, Lmax, stress, dmg } = this; let en = 0;
    for (let j = 0; j < L.length; j++) {
      const i = L[j]; if (broken[i]) continue; const a = ba[i], b = bb[i]; let dx = x[b] - x[a], dy = x[b + 1] - x[a + 1], dz = x[b + 2] - x[a + 2]; const len = Math.sqrt(dx * dx + dy * dy + dz * dz) + 1e-9, e = len - L0[i]; if (bt[i] === 1 && e >= 0) continue; const il = 1 / len; dx *= il; dy *= il; dz *= il; let F = k[i] * e; const Y = fy[i];
      if (F > fbr[i]) { this.breakBeam(i); continue; }
      if (F > Y) { const ex = (F - Y) / k[i]; L0[i] += ex; F = Y; fy[i] = Y + ex * Y * 1.5 / Lo[i]; en += ex * Y; const d = ex / Lo[i]; dmg[a / 3] += d; dmg[b / 3] += d; if (L0[i] > Lmax[i]) { this.breakBeam(i); continue; } }
      else if (F < -0.85 * Y) { const lo = Lo[i] * 0.34, ex = (-F - 0.85 * Y) / k[i]; if (L0[i] - ex > lo) { L0[i] -= ex; F = -0.85 * Y; fy[i] = Y + ex * Y * 0.9 / Lo[i]; en += ex * Y; const d = ex / Lo[i]; dmg[a / 3] += d; dmg[b / 3] += d; } else if (F < -30 * Y) F = -30 * Y; }
      const rt = (v[b] - v[a]) * dx + (v[b + 1] - v[a + 1]) * dy + (v[b + 2] - v[a + 2]) * dz; stress[i] = F / Y;
      if (F * rt < 0 && Math.abs(L0[i] - Lo[i]) > 0.012 * Lo[i]) F *= 0.22; // bent metal doesn't spring back
      F += c[i] * rt; dx *= F; dy *= F; dz *= F; f[a] += dx; f[a + 1] += dy; f[a + 2] += dz; f[b] -= dx; f[b + 1] -= dy; f[b + 2] -= dz;
    } this.defEnergy += en; this.totalDef += en;
  }
  breakBeam(i) {
    if (this.broken[i]) return; this.broken[i] = 1; const a = this.att[i]; if (!a || this.lost[a]) return; let left = 0, all = 0; for (let j = 0; j < this.nb; j++) if (this.att[j] === a && this.bt[j] === 0) { all++; if (!this.broken[j]) left++; }
    if (left === 0) { this.lost[a] = 1; this.events.push({ type: 'lost', part: a }); this.dirty = true; } else if (left / all < 0.72 && !this.loose[a] && a !== 'engine') { this.loose[a] = 1; this.events.push({ type: 'loose', part: a }); this.dirty = true; }
  }

  stepSoft(dt) {
    const { x, v, f, m, n } = this; this.time += dt; for (let i = 0, a = 0; i < n; i++, a += 3) { const vx = v[a], vy = v[a + 1], vz = v[a + 2], q = m[i] * 3.9e-4 * Math.sqrt(vx * vx + vy * vy + vz * vz); f[a] = -q * vx; f[a + 1] = -G * m[i] - q * vy; f[a + 2] = -q * vz; }
    this.beams(this.allB, dt); const F = this.frame; this.sp = F.fwd ? F.v[0] * F.fwd[0] + F.v[1] * F.fwd[1] + F.v[2] * F.fwd[2] : 0; this.steering(dt); this.drivetrain(dt); this.antiRoll();
    for (const w of this.wheels) { this.fitMount(w, 2); if (!w.on) continue; this.corner(w, w.R, w.O, w.P, w.V, w.wx, w.wy, w.wz, dt); this.spread(w); }
  }
  spread(w) { // hand a corner's force and moment to its chassis nodes
    const { x, f } = this, L = w.react, n = L.length, P = w.P, F = w.F, T = w.T; let xx = 1e-4, yy = 1e-4, zz = 1e-4, xy = 0, xz = 0, yz = 0; for (const i of L) { const a = i * 3, p = x[a] - P[0], q = x[a + 1] - P[1], r = x[a + 2] - P[2]; xx += q * q + r * r; yy += p * p + r * r; zz += p * p + q * q; xy -= p * q; xz -= p * r; yz -= q * r; }
    const A = yy * zz - yz * yz, B = xz * yz - xy * zz, C = xy * yz - yy * xz, id = 1 / (xx * A + xy * B + xz * C), o0 = (A * T[0] + B * T[1] + C * T[2]) * id, o1 = (B * T[0] + (xx * zz - xz * xz) * T[1] + (xy * xz - xx * yz) * T[2]) * id, o2 = (C * T[0] + (xy * xz - xx * yz) * T[1] + (xx * yy - xy * xy) * T[2]) * id;
    for (const i of L) { const a = i * 3, p = x[a] - P[0], q = x[a + 1] - P[1], r = x[a + 2] - P[2]; f[a] += F[0] / n + o1 * r - o2 * q; f[a + 1] += F[1] / n + o2 * p - o0 * r; f[a + 2] += F[2] / n + o0 * q - o1 * p; }
  }
  integrate(dt) { // soft nodes: move, then put anything that went into something back on its surface
    if (this.mode === 'soft') { this.move(this.allN, dt); this.floor(this.ground, dt); if (this.pairs.length) this.solidContacts(dt); if (this.rub.length) this.wheelRub(dt); }
  }
  move(L, dt) { const { x, v, f, im } = this; for (let j = 0; j < L.length; j++) { const i = L[j], a = i * 3, s = im[i] * dt; let vx = v[a] + f[a] * s, vy = v[a + 1] + f[a + 1] * s, vz = v[a + 2] + f[a + 2] * s; const q = vx * vx + vy * vy + vz * vz; if (q > 14400) { const r = 120 / Math.sqrt(q); vx *= r; vy *= r; vz *= r; } v[a] = vx; v[a + 1] = vy; v[a + 2] = vz; x[a] += vx * dt; x[a + 1] += vy * dt; x[a + 2] += vz * dt; } }
  floor(L, dt) {
    const { x, v, m, world } = this; for (let j = 0; j < L.length; j++) { const i = L[j], a = i * 3, h = world.height(x[a], x[a + 2]) + 0.012 - x[a + 1]; if (h <= 0) continue; const n = world.normal(x[a], x[a + 2]), n0 = n[0], n1 = n[1], n2 = n[2], p = h * n1; x[a] += n0 * p; x[a + 1] += n1 * p; x[a + 2] += n2 * p; const vn = v[a] * n0 + v[a + 1] * n1 + v[a + 2] * n2; if (vn >= 0) continue;
      const tx = v[a] - vn * n0, ty = v[a + 1] - vn * n1, tz = v[a + 2] - vn * n2, ts = hypot3(tx, ty, tz) + 1e-9, sf = world.surface(x[a], x[a + 2]), k = Math.max(0, 1 - SURF[sf].body * -vn / ts); v[a] = tx * k; v[a + 1] = ty * k; v[a + 2] = tz * k; const J = -vn * m[i] / dt; if (J > this.impact) this.impact = Math.min(J, 9e4); this.scrape += -vn * m[i] * ts * 0.6; if (vn < -1.2) this.touch = Math.max(this.touch, 0.1); if (ts > 5 && J > 900 && this.sparks.length < 40 && Math.random() < 0.12) this.sparks.push(x[a], x[a + 1], x[a + 2], v[a], v[a + 2], sf); }
  }
  // Trees, rocks, walls. The point is put back on the surface it entered through, always the same side, so nothing can pass through.
  solidContacts(dt) {
    const { x, v, im, pt, pm, world, pairs } = this;
    for (let r = 0; r < pairs.length; r++) {
      const pr = pairs[r], ob = pr.o; if (ob.gone) continue; const p = pr.p, q = p * 4, a = pt[q] * 3, b = pt[q + 1] * 3, c = pt[q + 2] * 3, d = pt[q + 3] * 3, X = (x[a] + x[b] + x[c] + x[d]) * 0.25, Y = (x[a + 1] + x[b + 1] + x[c + 1] + x[d + 1]) * 0.25, Z = (x[a + 2] + x[b + 2] + x[c + 2] + x[d + 2]) * 0.25, h = world.pointHit(ob, X, Y, Z, pr); if (!h) continue;
      const nx = h.nx, ny = h.ny, nz = h.nz, M = pm[p]; let l = h.pen * M * 0.25; for (const i of [a, b, c, d]) { const s = l * im[i / 3]; x[i] += nx * s; x[i + 1] += ny * s; x[i + 2] += nz * s; }
      const vx = (v[a] + v[b] + v[c] + v[d]) * 0.25, vy = (v[a + 1] + v[b + 1] + v[c + 1] + v[d + 1]) * 0.25, vz = (v[a + 2] + v[b + 2] + v[c + 2] + v[d + 2]) * 0.25, vn = vx * nx + vy * ny + vz * nz; this.touch = 0.12; if (vn >= 0) continue;
      const tx = vx - vn * nx, ty = vy - vn * ny, tz = vz - vn * nz, ts = hypot3(tx, ty, tz) + 1e-9, fr = Math.min(1, 0.38 * -vn / ts), jx = -vn * nx - tx * fr, jy = -vn * ny - ty * fr, jz = -vn * nz - tz * fr; l = M * 0.25; for (const i of [a, b, c, d]) { const s = l * im[i / 3]; v[i] += jx * s; v[i + 1] += jy * s; v[i + 2] += jz * s; }
      const J = -vn * M / dt; if (J > this.impact) this.impact = Math.min(J, 1.5e5); world.push?.(ob, -nx * J, -nz * J, J, this); if (ts > 4 && J > 900 && this.sparks.length < 60 && Math.random() < 0.15) this.sparks.push(X, Y, Z, vx, vz, ob.hard ? 3 : 4);
    }
  }
  wheelRub(dt) { // crushed metal is stopped by the wheel and rubs on it
    const { x, v, rub } = this, H = this.spec.wheelW * 0.5 + 0.01, RR = 0.30; for (let r = 0; r < rub.length; r += 2) { const w = this.wheels[rub[r]]; if (!w.on) continue; const a = rub[r + 1] * 3, dx = x[a] - w.cx, dy = x[a + 1] - w.cy, dz = x[a + 2] - w.cz, s = dx * w.ax + dy * w.ay + dz * w.az; if (s > H || s < -H) continue; const rx = dx - s * w.ax, ry = dy - s * w.ay, rz = dz - s * w.az, d = hypot3(rx, ry, rz) + 1e-6; if (d > RR) continue; const g = (RR - d) * 0.04 / d; x[a] += rx * g; x[a + 1] += ry * g; x[a + 2] += rz * g; const vn = ((v[a] - w.V[0]) * rx + (v[a + 1] - w.V[1]) * ry + (v[a + 2] - w.V[2]) * rz) / d; if (vn < 0) { const k = vn / d * 0.6, mm = this.m[rub[r + 1]]; v[a] -= rx * k; v[a + 1] -= ry * k; v[a + 2] -= rz * k; let M = 0; for (const i of w.react) M += this.m[i]; const g2 = k * mm / M; for (const i of w.react) { const b = i * 3; v[b] += rx * g2; v[b + 1] += ry * g2; v[b + 2] += rz * g2; } } w.rubT = 6; }
  }
  // parts that have come off, or hang by a hinge, keep moving while the chassis is rigid again
  stepDebris(dt) {
    const { x, v, f, m, debN, anchors } = this; { const L = this.main; this.main = anchors; this.syncNodes(); this.main = L; } let mx = 0; for (let j = 0; j < debN.length; j++) { const i = debN[j], a = i * 3, s = Math.abs(v[a]) + Math.abs(v[a + 1]) + Math.abs(v[a + 2]); if (s > mx) mx = s; const q = m[i] * 2.5e-3 * s; f[a] = -q * v[a]; f[a + 1] = -G * m[i] - q * v[a + 1]; f[a + 2] = -q * v[a + 2]; } for (let j = 0; j < anchors.length; j++) { const a = anchors[j] * 3; f[a] = f[a + 1] = f[a + 2] = 0; }
    this.beams(this.debB, dt); this.move(debN, dt); this.floor(debN, dt); this.debRest = mx < 0.4 && !anchors.length ? this.debRest + dt : 0; if (this.dirty) { this.dirty = false; this.components(); }
  }
  stepFree(dt) {
    for (const o of this.free) { if (o.still > 1.5) continue; const { p, v, w, a } = o, Wd = this.spec.wheelW / 2, world = this.world; v[1] -= G * dt; const h = world.height(p[0], p[2]); if (p[1] - h < WHEEL_R + 0.1) { const n = world.normal(p[0], p[2]), n0 = n[0], n1 = n[1], n2 = n[2], na = a[0] * n0 + a[1] * n1 + a[2] * n2; let dx = -(n0 - na * a[0]), dy = -(n1 - na * a[1]), dz = -(n2 - na * a[2]); const dl = hypot3(dx, dy, dz) + 1e-6, s = -Math.sign(na || 1) * Wd * Math.min(1, Math.abs(na) * 4), rx = dx / dl * WHEEL_R + a[0] * s, ry = dy / dl * WHEEL_R + a[1] * s, rz = dz / dl * WHEEL_R + a[2] * s, pen = (world.height(p[0] + rx, p[2] + rz) - p[1] - ry) * n1;
          if (pen > 0) { const vx = v[0] + w[1] * rz - w[2] * ry, vy = v[1] + w[2] * rx - w[0] * rz, vz = v[2] + w[0] * ry - w[1] * rx, vn = vx * n0 + vy * n1 + vz * n2, N = Math.max(0, 9e4 * pen - 260 * vn), tx = vx - vn * n0, ty = vy - vn * n1, tz = vz - vn * n2, ts = hypot3(tx, ty, tz) + 1e-4, fr = Math.min(0.7 * N, ts * 700) / ts, fx = n0 * N - tx * fr, fy = n1 * N - ty * fr, fz = n2 * N - tz * fr, k = dt / 24; v[0] += fx * k; v[1] += fy * k; v[2] += fz * k; const I = dt / 1.3; w[0] += (ry * fz - rz * fy) * I; w[1] += (rz * fx - rx * fz) * I; w[2] += (rx * fy - ry * fx) * I; const dm = 1 - 0.5 * dt; w[0] *= dm; w[1] *= dm; w[2] *= dm; } }
      if (this.world.near && (o.t = (o.t | 0) + 1) % 8 === 0) o.near = this.world.near(p[0] - .6, p[2] - .6, p[0] + .6, p[2] + .6); if (o.near) for (const ob of o.near) { const q = world.wheelHit(ob, p[0], p[1], p[2], a[0], a[1], a[2], WHEEL_R, Wd * 2); if (!q) continue; p[0] += q.nx * q.pen; p[1] += q.ny * q.pen; p[2] += q.nz * q.pen; const vn = v[0] * q.nx + v[1] * q.ny + v[2] * q.nz; if (vn < 0) { v[0] -= q.nx * vn * 1.4; v[1] -= q.ny * vn * 1.4; v[2] -= q.nz * vn * 1.4; } }
      p[0] += v[0] * dt; p[1] += v[1] * dt; p[2] += v[2] * dt; for (const e of [a, o.u]) { const x = e[0] + (w[1] * e[2] - w[2] * e[1]) * dt, y = e[1] + (w[2] * e[0] - w[0] * e[2]) * dt, z = e[2] + (w[0] * e[1] - w[1] * e[0]) * dt, l = 1 / hypot3(x, y, z); e[0] = x * l; e[1] = y * l; e[2] = z * l; } o.still = hypot3(v[0], v[1], v[2]) + hypot3(w[0], w[1], w[2]) * 0.3 < 0.35 ? o.still + dt : 0; }
  }

  // ---------------------------------------------------------------- what is close enough to touch
  broadphase(span) {
    const rigid = this.mode === 'rigid'; if (rigid) this.syncNodes(); const { x, v, pt } = this; this.aabb(); const b = this.box, sp = hypot3(this.frame.v[0], this.frame.v[1], this.frame.v[2]), rch = sp * span * 1.5 + 0.5, obs = this.world.near(b[0] - rch, b[2] - rch, b[3] + rch, b[5] + rch); this.solids = obs.length ? obs : null;
    const old = this.old; old.clear(); for (const p of this.pairs) if (p.on) old.set(p.p + '|' + p.o.id, p); this.pairs.length = 0; this.rub.length = 0;
    if (!rigid && this.totalDef > 200) this.wheels.forEach((w, wi) => { if (w.on) for (const i of this.ground) { const a = i * 3, dx = x[a] - w.cx, dy = x[a + 1] - w.cy, dz = x[a + 2] - w.cz; if (dx * dx + dy * dy + dz * dz < 0.22) this.rub.push(wi, i); } });
    if (!obs.length) return; const im = this.isMain; let near = false;
    for (let p = 0; p < this.np; p++) { const q = p * 4, n0 = pt[q], A = n0 * 3, B = pt[q + 1] * 3, C = pt[q + 2] * 3, D = pt[q + 3] * 3; if (rigid && !im[n0]) continue; const X = (x[A] + x[B] + x[C] + x[D]) * 0.25, Y = (x[A + 1] + x[B + 1] + x[C + 1] + x[D + 1]) * 0.25, Z = (x[A + 2] + x[B + 2] + x[C + 2] + x[D + 2]) * 0.25, mv = (Math.abs(v[A]) + Math.abs(v[A + 1]) + Math.abs(v[A + 2])) * span + 0.09;
      for (const o of obs) { const dx = X - o.x, dy = Y - o.y, dz = Z - o.z, r = o.r + mv; if (dx * dx + dz * dz < r * r && Math.abs(dy) < o.hy + mv && this.world.dist(o, X, Y, Z) < mv) { near = true; if (rigid) break; const k = old.get(p + '|' + o.id); this.pairs.push(k || { p, o, on: false, nx: 0, ny: 0, nz: 0, f: -1 }); } } if (rigid && near) break; }
    if (rigid) { if (!near) for (const w of this.wheels) if (w.on) for (const o of obs) { const h = this.world.wheelHit(o, w.cx + v[0] * span, w.cy, w.cz + v[2] * span, w.ax, w.ay, w.az, WHEEL_R + 0.04, this.spec.wheelW + 0.06); if (h && h.ny < 0.55) near = true; } if (near) { this.toSoft(); this.broadphase(span); } }
  }
  aabb() { const b = this.box = [1e9, 1e9, 1e9, -1e9, -1e9, -1e9], x = this.x, L = this.main || this.allN; for (let q = 0; q < L.length; q++) for (let j = 0; j < 3; j++) { const p = x[L[q] * 3 + j]; if (p < b[j]) b[j] = p; if (p > b[j + 3]) b[j + 3] = p; } return b; }

  // ---------------------------------------------------------------- once per rendered frame
  updateFrame() {
    const F = this.frame; if (this.mode === 'rigid') { const { R, com, vel, om, offP } = this, rx = R[0] * offP[0] + R[1] * offP[1] + R[2] * offP[2], ry = R[3] * offP[0] + R[4] * offP[1] + R[5] * offP[2], rz = R[6] * offP[0] + R[7] * offP[1] + R[8] * offP[2]; F.p[0] = com[0] + rx; F.p[1] = com[1] + ry; F.p[2] = com[2] + rz; F.q = [...this.q]; const kx = com[0], h = R[1] * 0.35; F.v[0] = vel[0]; F.v[1] = vel[1]; F.v[2] = vel[2]; F.om = [om[0], om[1], om[2]]; }
    else { polar24(this); F.om = F.om || [0, 0, 0]; const { x, v, cabin } = this, k = 1 / cabin.length; let a = 0, b = 0, c = 0; for (const i of cabin) { a += v[i * 3]; b += v[i * 3 + 1]; c += v[i * 3 + 2]; } F.v[0] = a * k; F.v[1] = b * k; F.v[2] = c * k; let lx = 0, ly = 0, lz = 0, J = 0; const cx = this.cc; for (const i of cabin) { const X = x[i * 3] - cx[0], Y = x[i * 3 + 1] - cx[1], Z = x[i * 3 + 2] - cx[2], p = v[i * 3] - F.v[0], q = v[i * 3 + 1] - F.v[1], r = v[i * 3 + 2] - F.v[2]; lx += Y * r - Z * q; ly += Z * p - X * r; lz += X * q - Y * p; J += X * X + Y * Y + Z * Z; } J = 1.5 / J; F.om = [lx * J, ly * J, lz * J]; }
    F.fwd = qrot(F.q, 0, 0, 1); F.up = qrot(F.q, 0, 1, 0); F.left = qrot(F.q, 1, 0, 0); F.speed = F.v[0] * F.fwd[0] + F.v[1] * F.fwd[1] + F.v[2] * F.fwd[2]; F.lat = F.v[0] * F.left[0] + F.v[1] * F.left[1] + F.v[2] * F.left[2]; F.abs = hypot3(F.v[0], F.v[1], F.v[2]); F.beta = F.abs > 2 ? Math.atan2(F.lat, Math.abs(F.speed)) : 0; F.yaw = F.om[0] * F.up[0] + F.om[1] * F.up[1] + F.om[2] * F.up[2];
  }
  logic(dt) {
    const I = this.input, sp = this.frame.speed; this.touch -= dt;
    if (this.mode === 'soft') { // settled? measure how much the structure is still moving within itself
      const { v, x, m, main } = this, F = this.frame, c = this.cc; let e = 0, M = 0; const L = this.main; for (let j = 0; j < L.length; j += 2) { const i = L[j], a = i * 3; if (this.partOf[i] !== 'body') continue; const X = x[a] - c[0], Y = x[a + 1] - c[1], Z = x[a + 2] - c[2], p = v[a] - F.v[0] - F.om[1] * Z + F.om[2] * Y, q = v[a + 1] - F.v[1] - F.om[2] * X + F.om[0] * Z, r = v[a + 2] - F.v[2] - F.om[0] * Y + F.om[1] * X; e += m[i] * (p * p + q * q + r * r); M += m[i]; } e = Math.sqrt(e / M); this.quiet = this.touch <= 0 && e < 0.45 && F.up[1] > 0.35 ? this.quiet + dt : 0; if (this.quiet > 0.12) this.toRigid();
      else { let mx = 0; for (let i = 0; i < v.length; i += 5) mx = Math.max(mx, Math.abs(v[i])); this.sleepT = mx < 0.12 && !I.throttle && !I.steer ? this.sleepT + dt : 0; if (this.sleepT > 1.5 && this.parked) this.asleep = true; } }
    else if (this.parked) { this.sleepT = this.frame.abs < 0.05 ? this.sleepT + dt : 0; if (this.sleepT > 1) this.asleep = true; }
    if (this.auto && this.shiftT <= 0 && this.gear > 0) { const L = this.spec.gears, w = Math.max(0, sp) / WHEEL_R, at = g => w * L[g - 1] * 9.549, g = this.gear, up = this.spec.limit * (I.throttle < 0.15 ? 0.96 : 0.74 + 0.21 * I.throttle); if (g < L.length && (at(g) > up || (this.rpm > this.spec.limit * 0.985 && at(g) > this.spec.limit * 0.72))) this.shift(1); else if (g > 1 && at(g) < this.spec.limit * (I.throttle > 0.7 ? 0.50 : I.brake > 0.2 ? 0.46 : 0.33) && at(g - 1) < this.spec.limit * 0.86) this.shift(-1); }
    const x = this.mode === 'rigid' ? this.loc : this.x, b = this.def.byName, R = this.rest, dist = (X, p, q) => Math.hypot(X[b[p] * 3] - X[b[q] * 3], X[b[p] * 3 + 1] - X[b[q] * 3 + 1], X[b[p] * 3 + 2] - X[b[q] * 3 + 2]); this.noseCrush = Math.max(0, dist(R, 'c0,0,1', 'c3,0,1') - dist(x, 'c0,0,1', 'c3,0,1')); this.crush = Math.max(this.noseCrush, dist(R, 'c0,1,0', 'c3,1,0') - dist(x, 'c0,1,0', 'c3,1,0'), dist(R, 'c0,-1,0', 'c3,-1,0') - dist(x, 'c0,-1,0', 'c3,-1,0'));
    if (this.noseCrush > 0.18 && this.coolant > 0) this.coolant = Math.max(0, this.coolant - dt * Math.min(0.10, (this.noseCrush - 0.15) * 0.2)); if (this.coolant < 0.3) this.engineHealth = Math.max(0, this.engineHealth - dt * 0.01 * (1 + I.throttle * 2)); if (this.noseCrush > 0.62 && this.engineHealth > 0) { this.engineHealth = 0; this.events.push({ type: 'engine' }); }
  }
  shift(d) { const g = clamp(this.gear + d, -1, this.spec.gears.length); if (g !== this.gear) { this.gear = g; this.shiftT = 0.075; this.events.push({ type: 'shift', up: d > 0 }); } }
}

Object.assign(Car.prototype, Dynamics);

// ---------------------------------------------------------------- helpers
const TMP = new Float64Array(9);
export function quatMat(q, R) { const [x, y, z, w] = q; R[0] = 1 - 2 * (y * y + z * z); R[1] = 2 * (x * y - z * w); R[2] = 2 * (x * z + y * w); R[3] = 2 * (x * y + z * w); R[4] = 1 - 2 * (x * x + z * z); R[5] = 2 * (y * z - x * w); R[6] = 2 * (x * z - y * w); R[7] = 2 * (y * z + x * w); R[8] = 1 - 2 * (x * x + y * y); return R; }
const Q9 = new Float64Array(9); function matQuat(A, q, out) { quatMat(q, Q9); for (let r = 0; r < 3; r++) for (let c = 0; c < 3; c++) out[r * 3 + c] = A[r * 3] * Q9[c] + A[r * 3 + 1] * Q9[3 + c] + A[r * 3 + 2] * Q9[6 + c]; }
export const qmul = (a, b) => [a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1], a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0], a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3], a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2]];
export function qrot(q, x, y, z) { const [a, b, c, w] = q, tx = 2 * (b * z - c * y), ty = 2 * (c * x - a * z), tz = 2 * (a * y - b * x); return [x + w * tx + b * tz - c * ty, y + w * ty + c * tx - a * tz, z + w * tz + a * ty - b * tx]; }
function inv3(m, o) { const [a, b, c, d, e, f, g, h, i] = m, A = e * i - f * h, B = f * g - d * i, C = d * h - e * g, k = 1 / (a * A + b * B + c * C); o.set([A * k, (c * h - b * i) * k, (b * f - c * e) * k, B * k, (a * i - c * g) * k, (c * d - a * f) * k, C * k, (b * g - a * h) * k, (a * e - b * d) * k]); }
const upFrom = w => { let x = w.R[1], y = w.R[4], z = w.R[7]; const d = x * w.ax + y * w.ay + z * w.az; x -= d * w.ax; y -= d * w.ay; z -= d * w.az; const c = Math.cos(w.ang), s = Math.sin(w.ang), fx = w.ay * z - w.az * y, fy = w.az * x - w.ax * z, fz = w.ax * y - w.ay * x; return [x * c + fx * s, y * c + fy * s, z * c + fz * s]; };
function polar24(c) { // cabin position and rotation from its nodes
  const { x, rest, cabin, frame } = c, k = 1 / cabin.length; let cx = 0, cy = 0, cz = 0, rx = 0, ry = 0, rz = 0; for (const i of cabin) { const a = i * 3; cx += x[a]; cy += x[a + 1]; cz += x[a + 2]; rx += rest[a]; ry += rest[a + 1]; rz += rest[a + 2]; } cx *= k; cy *= k; cz *= k; rx *= k; ry *= k; rz *= k; const A = new Float64Array(9);
  for (const i of cabin) { const a = i * 3, X = x[a] - cx, Y = x[a + 1] - cy, Z = x[a + 2] - cz, u = rest[a] - rx, s = rest[a + 1] - ry, t = rest[a + 2] - rz; A[0] += X * u; A[1] += X * s; A[2] += X * t; A[3] += Y * u; A[4] += Y * s; A[5] += Y * t; A[6] += Z * u; A[7] += Z * s; A[8] += Z * t; } polarQuat(A, frame.q, 40); const o = qrot(frame.q, -rx, -ry, -rz); frame.p[0] = cx + o[0]; frame.p[1] = cy + o[1]; frame.p[2] = cz + o[2]; c.cc = [cx, cy, cz];
}
// rotation part of a 3x3 matrix, warm-started from q (Mueller et al. 2016)
export function polarQuat(A, q, iters) {
  for (let it = 0; it < iters; it++) { const x = q[0], y = q[1], z = q[2], w = q[3], r0 = 1 - 2 * (y * y + z * z), r1 = 2 * (x * y - z * w), r2 = 2 * (x * z + y * w), r3 = 2 * (x * y + z * w), r4 = 1 - 2 * (x * x + z * z), r5 = 2 * (y * z - x * w), r6 = 2 * (x * z - y * w), r7 = 2 * (y * z + x * w), r8 = 1 - 2 * (x * x + y * y);
    let ox = r3 * A[6] - r6 * A[3] + r4 * A[7] - r7 * A[4] + r5 * A[8] - r8 * A[5], oy = r6 * A[0] - r0 * A[6] + r7 * A[1] - r1 * A[7] + r8 * A[2] - r2 * A[8], oz = r0 * A[3] - r3 * A[0] + r1 * A[4] - r4 * A[1] + r2 * A[5] - r5 * A[2]; const d = 1 / (Math.abs(r0 * A[0] + r3 * A[3] + r6 * A[6] + r1 * A[1] + r4 * A[4] + r7 * A[7] + r2 * A[2] + r5 * A[5] + r8 * A[8]) + 1e-9); ox *= d; oy *= d; oz *= d; const an = Math.sqrt(ox * ox + oy * oy + oz * oz); if (an < 1e-7) break;
    const s = Math.sin(an * 0.5) / an, c = Math.cos(an * 0.5), a = ox * s, b = oy * s, e = oz * s, nx = c * x + a * w + b * z - e * y, ny = c * y - a * z + b * w + e * x, nz = c * z + a * y - b * x + e * w, nw = c * w - a * x - b * y - e * z, l = 1 / Math.sqrt(nx * nx + ny * ny + nz * nz + nw * nw); q[0] = nx * l; q[1] = ny * l; q[2] = nz * l; q[3] = nw * l; }
}

// ---------------------------------------------------------------- metal against metal
class CarPair {
  constructor(A, B) { this.A = A; this.B = B; this.self = A === B; this.cand = []; this.st = []; this.old = new Map(); this.wh = []; }
  clear() { this.wh.length = 0; this.cand.length = 0; this.st.length = 0; this.old.clear(); }
  broad(reach) {
    const { A, B, self } = this, a = A.box, b = B.box, M = 0.35, old = this.old, nt = B.def.tris.length; old.clear();
    for (let i = 0; i < this.st.length; i++) if (this.st[i]) old.set(this.cand[i * 2] * nt + this.cand[i * 2 + 1], this.st[i]);
    this.cand.length = 0; this.st.length = 0; this.wh.length = 0;
    if (a[0] > b[3] + M || b[0] > a[3] + M || a[1] > b[4] + M || b[1] > a[4] + M || a[2] > b[5] + M || b[2] > a[5] + M) return;
    if (!self) A.wheels.forEach((w, wi) => { if (!w.on || w.cx < b[0] - .5 || w.cx > b[3] + .5 || w.cy < b[1] - .5 || w.cy > b[4] + .5 || w.cz < b[2] - .5 || w.cz > b[5] + .5) return; // tyres of A against bodywork of B
      const x = B.x; for (let p = 0; p < B.np; p++) { const q = p * 4, i = B.pt[q] * 3, j = B.pt[q + 1] * 3, k = B.pt[q + 2] * 3, l = B.pt[q + 3] * 3, dx = (x[i] + x[j] + x[k] + x[l]) / 4 - w.cx, dy = (x[i + 1] + x[j + 1] + x[k + 1] + x[l + 1]) / 4 - w.cy, dz = (x[i + 2] + x[j + 2] + x[k + 2] + x[l + 2]) / 4 - w.cz; if (dx * dx + dy * dy + dz * dz < .33) this.wh.push(wi, p); } });
    const tr = B.def.tris, cs = [], R2 = reach * reach, X_ = B.x, pp = A.def.pointPart, tp = B.def.triPart;
    for (let t = 0; t < nt; t++) { const [p, q, r] = tr[t], cx = (X_[p * 3] + X_[q * 3] + X_[r * 3]) / 3, cy = (X_[p * 3 + 1] + X_[q * 3 + 1] + X_[r * 3 + 1]) / 3, cz = (X_[p * 3 + 2] + X_[q * 3 + 2] + X_[r * 3 + 2]) / 3;
      if (cx > a[0] - 0.5 && cx < a[3] + 0.5 && cy > a[1] - 0.5 && cy < a[4] + 0.5 && cz > a[2] - 0.5 && cz < a[5] + 0.5) cs.push(t, cx, cy, cz); }
    for (let p = 0; p < A.np; p++) {
      const part = pp[p]; if (self && p >= A.def.nodePoints && p % 3) continue; // nodes plus a third of the extra points is plenty inside one car
      const q = p * 4, x = A.x, i = A.pt[q] * 3, j = A.pt[q + 1] * 3, k = A.pt[q + 2] * 3, l = A.pt[q + 3] * 3, X = (x[i] + x[j] + x[k] + x[l]) / 4, Y = (x[i + 1] + x[j + 1] + x[k + 1] + x[l + 1]) / 4, Z = (x[i + 2] + x[j + 2] + x[k + 2] + x[l + 2]) / 4;
      if (!self && (X < b[0] - M || X > b[3] + M || Y < b[1] - M || Y > b[4] + M || Z < b[2] - M || Z > b[5] + M)) continue;
      for (let c = 0; c < cs.length; c += 4) {
        const dx = X - cs[c + 1], dy = Y - cs[c + 2], dz = Z - cs[c + 3]; if (dx * dx + dy * dy + dz * dz > R2) continue;
        const t = cs[c]; if (self && tp[t] === part) continue;
        this.cand.push(p, t); this.st.push(old.get(p * nt + t) || 0);
      }
    }
  }
  solveWheels(dt) {
    const { A, B, wh } = this, xb = B.x, vb = B.v, fb = B.f; for (let r = 0; r < wh.length; r += 2) { const w = A.wheels[wh[r]]; if (!w.on) continue; const p = wh[r + 1], q = p * 4, i = B.pt[q] * 3, j = B.pt[q + 1] * 3, k = B.pt[q + 2] * 3, l = B.pt[q + 3] * 3, dx = (xb[i] + xb[j] + xb[k] + xb[l]) / 4 - w.cx, dy = (xb[i + 1] + xb[j + 1] + xb[k + 1] + xb[l + 1]) / 4 - w.cy, dz = (xb[i + 2] + xb[j + 2] + xb[k + 2] + xb[l + 2]) / 4 - w.cz, s = dx * w.ax + dy * w.ay + dz * w.az, H = A.spec.wheelW * 0.5 + 0.02; if (s > H || s < -H) continue;
      let rx = dx - s * w.ax, ry = dy - s * w.ay, rz = dz - s * w.az; const d = Math.sqrt(rx * rx + ry * ry + rz * rz) + 1e-6; if (d > WHEEL_R) continue; let pen = WHEEL_R - d; const side = H - Math.abs(s); if (side < pen * 0.6) { pen = side; const g = Math.sign(s); rx = w.ax * g; ry = w.ay * g; rz = w.az * g; } else { rx /= d; ry /= d; rz /= d; }
      const vx = (vb[i] + vb[j] + vb[k] + vb[l]) / 4 - w.V[0], vy = (vb[i + 1] + vb[j + 1] + vb[k + 1] + vb[l + 1]) / 4 - w.V[1], vz = (vb[i + 2] + vb[j + 2] + vb[k + 2] + vb[l + 2]) / 4 - w.V[2], vn = vx * rx + vy * ry + vz * rz, M = B.pm[p], kk = Math.min(2.5e5, 0.05 * M / (dt * dt)), F = clamp(kk * Math.min(pen, 0.07) - 0.3 * Math.sqrt(kk * M) * vn, 0, 3e4); if (!F) continue; const gx = rx * F / 4, gy = ry * F / 4, gz = rz * F / 4; for (const o of [i, j, k, l]) { fb[o] += gx; fb[o + 1] += gy; fb[o + 2] += gz; } const n = w.react.length; for (const e of w.react) { const o = e * 3; A.f[o] -= rx * F / n; A.f[o + 1] -= ry * F / n; A.f[o + 2] -= rz * F / n; } if (F > 8e3) A.hitWheel(w, F * 2, rx * w.hx + rz * w.hz, rx * w.ax + rz * w.az, dt); } }
  solve(dt) {
    if (this.wh.length) this.solveWheels(dt);
    const { A, B, cand, st } = this, xa = A.x, xb = B.x, va = A.v, vb = B.v, fa = A.f, fb = B.f, tr = B.def.tris; let last = -1;
    for (let c = 0, e = 0; c < cand.length; c += 2, e++) {
      const p = cand[c]; if (p === last) continue;
      const q = p * 4, i = A.pt[q] * 3, j = A.pt[q + 1] * 3, k = A.pt[q + 2] * 3, l = A.pt[q + 3] * 3, X = (xa[i] + xa[j] + xa[k] + xa[l]) * 0.25, Y = (xa[i + 1] + xa[j + 1] + xa[k + 1] + xa[l + 1]) * 0.25, Z = (xa[i + 2] + xa[j + 2] + xa[k + 2] + xa[l + 2]) * 0.25;
      const t = tr[cand[c + 1]], a = t[0] * 3, b = t[1] * 3, d = t[2] * 3;
      const e1x = xb[b] - xb[a], e1y = xb[b + 1] - xb[a + 1], e1z = xb[b + 2] - xb[a + 2], e2x = xb[d] - xb[a], e2y = xb[d + 1] - xb[a + 1], e2z = xb[d + 2] - xb[a + 2];
      let nx = e1y * e2z - e1z * e2y, ny = e1z * e2x - e1x * e2z, nz = e1x * e2y - e1y * e2x; const nl = Math.sqrt(nx * nx + ny * ny + nz * nz); if (nl < 1e-4) { st[e] = -1; continue; } nx /= nl; ny /= nl; nz /= nl;
      const px = X - xb[a], py = Y - xb[a + 1], pz = Z - xb[a + 2], dist = px * nx + py * ny + pz * nz;
      if (dist > 0) st[e] = 1; else if (st[e] !== 1) { st[e] = -1; continue; }
      if (dist > 0.012) continue; if (dist < -0.14) { st[e] = -1; continue; }
      const cx = py * e2z - pz * e2y, cy = pz * e2x - px * e2z, cz = px * e2y - py * e2x, u = (cx * nx + cy * ny + cz * nz) / nl, w = ((e1y * pz - e1z * py) * nx + (e1z * px - e1x * pz) * ny + (e1x * py - e1y * px) * nz) / nl;
      if (u < -0.02 || w < -0.02 || u + w > 1.02) { if (dist < -0.02) st[e] = -1; continue; }
      const s = 1 - u - w; last = p;
      const rx = (va[i] + va[j] + va[k] + va[l]) * 0.25 - s * vb[a] - u * vb[b] - w * vb[d], ry = (va[i + 1] + va[j + 1] + va[k + 1] + va[l + 1]) * 0.25 - s * vb[a + 1] - u * vb[b + 1] - w * vb[d + 1], rz = (va[i + 2] + va[j + 2] + va[k + 2] + va[l + 2]) * 0.25 - s * vb[a + 2] - u * vb[b + 2] - w * vb[d + 2];
      const mb = 1 / (s * s * B.im[t[0]] + u * u * B.im[t[1]] + w * w * B.im[t[2]]), M = 1 / (1 / A.pm[p] + 1 / mb), vn = rx * nx + ry * ny + rz * nz, kk = Math.min(5e5, 0.05 * M / (dt * dt));
      let F = kk * (0.012 - dist) * (vn > 0 ? 0.55 : 1) - 0.35 * Math.sqrt(kk * M) * vn; if (F <= 0) continue;
      const tx = rx - vn * nx, ty = ry - vn * ny, tz = rz - vn * nz, ts = Math.sqrt(tx * tx + ty * ty + tz * tz) + 1e-6, T = Math.min(0.35 * F, 0.08 * M * ts / dt) / ts, gx = nx * F - tx * T, gy = ny * F - ty * T, gz = nz * F - tz * T, hx = gx * 0.25, hy = gy * 0.25, hz = gz * 0.25;
      fa[i] += hx; fa[i + 1] += hy; fa[i + 2] += hz; fa[j] += hx; fa[j + 1] += hy; fa[j + 2] += hz; fa[k] += hx; fa[k + 1] += hy; fa[k + 2] += hz; fa[l] += hx; fa[l + 1] += hy; fa[l + 2] += hz;
      fb[a] -= s * gx; fb[a + 1] -= s * gy; fb[a + 2] -= s * gz; fb[b] -= u * gx; fb[b + 1] -= u * gy; fb[b + 2] -= u * gz; fb[d] -= w * gx; fb[d + 1] -= w * gy; fb[d + 2] -= w * gz;
      if (this.self) continue;
      if (F > A.impact) A.impact = F; if (F > B.impact) B.impact = F; if (ts > 3 && F > 900 && A.sparks.length < 60) A.sparks.push(X, Y, Z, rx, rz, 3);
    }
  }
}

export class Sim {
  constructor(world) { this.world = world; this.cars = []; this.pairs = []; this.tick = 0; }
  setCars(cars) { this.cars = cars; this.pairs = []; for (const a of cars) for (const b of cars) this.pairs.push(new CarPair(a, b)); }
  steps(n) {
    for (let s = 0; s < n; s++) {
      if (this.tick++ % 8 === 0) {
        for (const c of this.cars) if (!c.asleep) { c.updateFrame(); c.broadphase(DT * 9); } else if (!c.box) c.aabb();
        for (const p of this.pairs) { const { A, B } = p;
          if (p.self) { if (A.asleep || A.mode !== 'soft' || A.totalDef < 300) { if (p.st.length) p.clear(); } else if (this.tick % 32 === 1) p.broad(0.42); continue; }
          if (A.asleep && B.asleep) { if (p.st.length) p.clear(); continue; } const a = A.box, b = B.box, rv = Math.hypot(A.frame.v[0] - B.frame.v[0], A.frame.v[2] - B.frame.v[2]) * DT * 10 + 0.05;
          if (a[0] > b[3] + rv || b[0] > a[3] + rv || a[1] > b[4] + rv || b[1] > a[4] + rv || a[2] > b[5] + rv || b[2] > a[5] + rv) { if (p.st.length) p.clear(); continue; }
          for (const c of [A, B]) { if (c.mode !== 'soft') c.toSoft(); c.asleep = false; c.sleepT = 0; } p.broad(0.45); if (p.cand.length) A.touch = B.touch = 0.12; }
      }
      for (const c of this.cars) if (!c.asleep) c.step(DT);
      for (const p of this.pairs) if ((p.cand.length || p.wh.length) && p.A.mode === 'soft' && p.B.mode === 'soft') p.solve(DT);
      for (const c of this.cars) if (!c.asleep) c.integrate(DT);
    }
  }
  frameEnd(dt) { for (const c of this.cars) if (!c.asleep) { c.updateFrame(); c.logic(dt); if (c.mode === 'soft') c.updateFrame(); } }
}
