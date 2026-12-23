// A body made of seventeen points held together by rods: it is thrown, folds where joints fold, tumbles and comes to rest.
import * as THREE from 'three';
// 0 pelvis 1 neck 2 crown | 3 shoulder 4 elbow 5 hand (left) 6 7 8 (right) | 9 hip 10 knee 11 ankle 12 toe (left) 13 14 15 16 (right)
const RAD = [.13, .11, .10, .09, .055, .05, .09, .055, .05, .11, .07, .055, .04, .11, .07, .055, .04], IM = [.55, .55, .9, .8, 1.3, 1.7, .8, 1.3, 1.7, .6, 1, 1.4, 1.8, .6, 1, 1.4, 1.8];
const TORSO = [[0, 1, 1], [0, 3, 1], [0, 6, 1], [0, 9, 1], [0, 13, 1], [1, 3, 1], [1, 6, 1], [3, 6, 1], [9, 13, 1], [1, 9, .5], [1, 13, .5], [3, 9, .3], [6, 13, .3], [3, 13, .3], [6, 9, .3]], LIMB = [[1, 2], [3, 4], [4, 5], [6, 7], [7, 8], [9, 10], [10, 11], [11, 12], [13, 14], [14, 15], [15, 16]];
const V3 = THREE.Vector3, M4 = THREE.Matrix4, QT = THREE.Quaternion, H = 1 / 120;
export class Ragdoll {
  constructor(P, sc) { // P: joint positions of the rest pose, in the order of the skeleton
    const p = i => new V3(...P[i]), toe = (f, t) => p(t).add(new V3(0, -.02, .09)); this.rest = [p(0).lerp(p(1), .5), p(4), p(5).add(new V3(0, .17, .02)), p(7), p(8), p(9).lerp(p(8), -.28), p(11), p(12), p(13).lerp(p(12), -.28), p(14), p(15), p(16), toe(16, 17), p(18), p(19), p(20), toe(20, 21)]; this.P = P.map(q => new V3(...q)); this.sc = sc;
    const L = (a, b) => this.rest[a].distanceTo(this.rest[b]) * sc; this.con = [...TORSO.map(([a, b, k]) => [a, b, L(a, b), k]), ...LIMB.map(([a, b]) => [a, b, L(a, b), 1])];
    this.min = [[3, 5, .45 * (L(3, 4) + L(4, 5))], [6, 8, .45 * (L(6, 7) + L(7, 8))], [9, 11, .42 * (L(9, 10) + L(10, 11))], [13, 15, .42 * (L(13, 14) + L(14, 15))], [1, 10, .42 * sc], [1, 14, .42 * sc], [2, 3, .19 * sc], [2, 6, .19 * sc], [2, 0, L(0, 1) + .08], [10, 14, .15], [11, 15, .13], [5, 0, .20], [8, 0, .20], [4, 0, .22], [7, 0, .22], [10, 12, L(10, 11) * .95], [14, 16, L(14, 15) * .95]];
    this.x = Array.from({ length: 17 }, () => new V3()); this.o = Array.from({ length: 17 }, () => new V3()); this.t = 0; this.still = 0; this.acc = 0; this.hitT = 9;
    const f = (a, b, c, d) => this.frame(this.rest[a], this.rest[b], this.rest[c], this.rest[d], new M4()); this.r0 = f(0, 1, 9, 13).transpose(); this.r1 = f(0, 1, 3, 6).transpose(); this.G = Array.from({ length: 22 }, () => new QT());
  }
  frame(a, b, l, r, M) { const y = b.clone().sub(a).normalize(), x = l.clone().sub(r); x.addScaledVector(y, -x.dot(y)).normalize(); return M.makeBasis(x, y, x.clone().cross(y)); }
  start(pts, v, car) { for (let i = 0; i < 17; i++) { this.x[i].copy(pts[i]); this.o[i].copy(pts[i]).addScaledVector(v, -H); } this.t = this.still = this.acc = 0; this.c0 = null; }
  // the car takes the legs away, the rest follows; a little more than nature intended
  launch(cv, up, spin, axis) { const c = this.x[0].clone().lerp(this.x[1], .5), d = new V3(), w = new V3(); for (let i = 0; i < 17; i++) { d.copy(this.x[i]).sub(c); w.copy(axis).cross(d).multiplyScalar(spin); this.o[i].addScaledVector(cv, -H).addScaledVector(w, -H); this.o[i].y -= up * H; } }
  step(dt, w, car) { // car: {p, L, U, F, v} of this frame, or null
    this.t += dt; this.hitT += dt; this.acc = Math.min(this.acc + dt, .06); const n = Math.floor(this.acc / H); this.acc -= n * H; const c1 = car && car.p, c0 = this.c0 || c1; let thud = 0, mx = 0; const d = new V3(), X = this.x, O = this.o;
    for (let s = 1; s <= n; s++) {
      for (let i = 0; i < 17; i++) { d.copy(X[i]).sub(O[i]).multiplyScalar(.9985); const l = d.length(); if (l > 30 * H) d.multiplyScalar(30 * H / l); O[i].copy(X[i]); X[i].add(d); X[i].y -= 9.81 * H * H; }
      for (let k = 0; k < 9; k++) {
        for (const [a, b, L, q] of this.con) { d.copy(X[b]).sub(X[a]); const l = d.length() || 1e-6, wa = IM[a], wb = IM[b], e = (l - L) / l * q / (wa + wb); X[a].addScaledVector(d, e * wa); X[b].addScaledVector(d, -e * wb); }
        for (const [a, b, L] of this.min) { d.copy(X[b]).sub(X[a]); const l = d.length() || 1e-6; if (l < L) { const e = (l - L) / l * .4 / (IM[a] + IM[b]); X[a].addScaledVector(d, e * IM[a]); X[b].addScaledVector(d, -e * IM[b]); } }
        if (k % 3 === 0) { // knees fold forwards, elbows fold the other way
          const y = X[1].clone().sub(X[0]).normalize(), l = X[9].clone().sub(X[13]).normalize(), f = l.cross(y); for (const [a, b, c, sg] of [[9, 10, 11, 1], [13, 14, 15, 1]]) { const m = X[a].clone().add(X[c]).multiplyScalar(.5), q = X[b].clone().sub(m), th = X[b].clone().sub(X[a]).normalize(), fr = f.clone().addScaledVector(th, -f.dot(th)); if (fr.lengthSq() < .05) continue; fr.normalize(); const g = q.dot(fr) * sg; if (g < .01) { const e = (.01 - g) * .35; X[b].addScaledVector(fr, e * sg); X[a].addScaledVector(fr, -e * .4 * sg); X[c].addScaledVector(fr, -e * .5 * sg); } } }
      }
      const lift = this.flat ?? 0; for (let i = 0; i < 17; i++) { const p = X[i], h = w.height(p.x, p.z) + RAD[i]; if (p.y < h) { const vy = (p.y - O[i].y) / H, vx = p.x - O[i].x, vz = p.z - O[i].z, sp = Math.hypot(vx, vz) / H; p.y = h; if (vy < -3 && i < 3) thud = Math.max(thud, -vy); const f = Math.max(0, 1 - (7.5 * H + Math.max(0, -vy) * .22) / Math.max(sp, .02)); O[i].y = h + Math.min(0, vy) * .22 * H; O[i].x = p.x - vx * f; O[i].z = p.z - vz * f; } }
      if (c1) { const u = s / n, cx = c0.x + (c1.x - c0.x) * u, cy = c0.y + (c1.y - c0.y) * u, cz = c0.z + (c1.z - c0.z) * u; for (let i = 0; i < 17; i++) { const p = X[i], dx = p.x - cx, dy = p.y - cy, dz = p.z - cz; if (dx * dx + dy * dy + dz * dz > 9) continue; const a = dx * car.L.x + dy * car.L.y + dz * car.L.z, b = dx * car.U.x + dy * car.U.y + dz * car.U.z, f = dx * car.F.x + dy * car.F.y + dz * car.F.z, r = RAD[i]; let best = 9, nx = 0, ny = 0, nz = 0;
        for (const B of BOX) { let m = 9, qx = 0, qy = 0, qz = 0, out = false; for (const [x, y, z, e] of B) { const g = e + r - (x * Math.abs(a) + y * b + z * f); if (g <= 0) { out = true; break; } if (g < m) { m = g; qx = x * Math.sign(a || 1); qy = y; qz = z; } } if (!out && (best === 9 || m > best)) { best = m; nx = qx; ny = qy; nz = qz; } } if (best === 9) continue;
        const N = d.set(0, 0, 0).addScaledVector(car.L, nx).addScaledVector(car.U, ny).addScaledVector(car.F, nz); const vx = (p.x - O[i].x) / H - car.v.x, vy = (p.y - O[i].y) / H - car.v.y, vz = (p.z - O[i].z) / H - car.v.z, vn = vx * N.x + vy * N.y + vz * N.z; p.addScaledVector(N, Math.min(best, .12)); const j = vn < 0 ? -.25 * vn : vn, tx = vx - vn * N.x, ty = vy - vn * N.y, tz = vz - vn * N.z, fr = .97; O[i].set(p.x - (car.v.x + tx * fr + N.x * j) * H, p.y - (car.v.y + ty * fr + N.y * j) * H, p.z - (car.v.z + tz * fr + N.z * j) * H); if (vn < -4) { thud = Math.max(thud, -vn); this.hitT = 0; } } }
    }
    if (c1) this.c0 = c1.clone(); else this.c0 = null; for (const i of [0, 1, 2, 5, 8, 11, 15]) mx = Math.max(mx, X[i].distanceTo(O[i]) / H); this.speed = mx; this.still = mx < .55 ? this.still + dt : 0; return thud;
  }
  // joint rotations (world) and pelvis position from the points
  pose() {
    const X = this.x, G = this.G, M = new M4(), a = new V3(), b = new V3(), q = new QT(), R = this.rest; const hip = G[0].setFromRotationMatrix(this.frame(X[0], X[1], X[9], X[13], M).multiply(this.r0)).clone(), chest = new QT().setFromRotationMatrix(this.frame(X[0], X[1], X[3], X[6], M).multiply(this.r1));
    G[1].copy(hip); G[2].copy(hip).slerp(chest, .5); G[3].copy(chest); G[4].copy(chest); G[6].copy(chest); G[10].copy(chest); const aim = (i, par, u, v) => { a.copy(R[v]).sub(R[u]).normalize().applyQuaternion(par); b.copy(X[v]).sub(X[u]).normalize(); return G[i].copy(q.setFromUnitVectors(a, b)).multiply(par); };
    aim(5, chest, 1, 2); G[4].slerp(G[5], .4); aim(7, chest, 3, 4); aim(8, G[7], 4, 5); G[9].copy(G[8]); aim(11, chest, 6, 7); aim(12, G[11], 7, 8); G[13].copy(G[12]); aim(14, hip, 9, 10); aim(15, G[14], 10, 11); aim(16, G[15], 11, 12); G[17].copy(G[16]); aim(18, hip, 13, 14); aim(19, G[18], 14, 15); aim(20, G[19], 15, 16); G[21].copy(G[20]);
    const mid = X[9].clone().add(X[13]).multiplyScalar(.5), off = this.P[0].clone().sub(this.P[14].clone().add(this.P[18]).multiplyScalar(.5)).multiplyScalar(this.sc).applyQuaternion(hip); this.root = mid.add(off); return this;
  }
}
// the car as two solid blocks (its own axes: |side|, up, forward): body with a sloping bonnet, and the cabin with a raked screen
const n2 = (y, z, py, pz) => { const l = Math.hypot(y, z); return [0, y / l, z / l, (y * py + z * pz) / l]; }, BOX = [[[1, 0, 0, .92], [0, 0, 1, 2.12], [0, 0, -1, 2.05], [0, -1, 0, -.10], [0, 1, 0, .98], n2(1, .24, .94, .8)], [[.96, .28, 0, .97], [0, 1, 0, 1.36], [0, -1, 0, -.5], n2(.80, .60, 1.36, .22), n2(.7, -.7, 1.36, -1.15)]];
