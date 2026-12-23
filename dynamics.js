// How the car drives. One rigid body on four sprung corners.
//  Tyres    grip comes from two places, as on a real gravel road: rubber and tread biting the hard base (rises to a peak near 8 to
//           10 degrees of slip, then eases off slowly) and loose stones piling up against the tyre (keeps rising the more sideways it goes).
//           The clean lines hold more, the marbles between and beside them hold less.
//  Weight   soft long-travel springs and proper damping: braking loads the nose, lifting tucks it in, power squats the tail.
//  Drive    turbo engine, sequential box, and three plated differentials whose locking follows throttle, brake and speed.
//  Steering a rack the tyres can turn too: let go and the front wheels follow the way the car is really travelling.
import { WHEEL_R } from './structure.js';
const G = 9.81, clamp = (v, a, b) => v < a ? a : v > b ? b : v, len = (x, y, z) => Math.sqrt(x * x + y * y + z * z), sm = (a, b, x) => { x = clamp((x - a) / (b - a), 0, 1); return x * x * (3 - 2 * x); };

// grip of the base, slip at the peak along and across, how much is left far past it, support from piled-up stones, rolling loss, friction on bodywork
const S_ = (mu, kx, ky, C, dig, roll, body) => ({ mu, kx, ky, C, B: Math.tan(Math.PI / 2 / C), dig, roll, body });
export const SURF = [S_(0.88, 0.15, 0.13, 1.40, 0.05, 0.016, 0.55), S_(0.66, 0.20, 0.23, 1.30, 0.17, 0.045, 0.55), S_(1.10, 0.085, 0.13, 1.45, 0, 0.010, 0.42), S_(1.02, 0.09, 0.13, 1.45, 0, 0.010, 0.40)];
const LOOSE = S_(0.79, 0.20, 0.165, 1.30, 0.17, 0.034, 0.55);
// how loose the gravel is `d` metres from the middle of the road: a strip of marbles down the centre, clean where cars run, deep at the edges
const marbles = d => { d = Math.abs(d); return Math.min(1, 0.45 * Math.exp(-(d * d) / 0.07) + sm(1.7, 3.1, d)); };
const curve = (T, r) => { if (r <= T[0][0]) return T[0][1]; for (let i = 1; i < T.length; i++) if (r < T[i][0]) return T[i - 1][1] + (T[i][1] - T[i - 1][1]) * (r - T[i - 1][0]) / (T[i][0] - T[i - 1][0]); return T[T.length - 1][1]; };

export const Dynamics = {
  // ---------------------------------------------------------------- engine to wheels
  drivetrain(dt) {
    const W = this.wheels, I = this.input, S = this.spec, D = S.dyn; let f = 0, nf = 0, r = 0, nr = 0, up = 0; for (const w of W) if (w.on) { if (w.front) { f += w.spin; nf++; } else { r += w.spin; nr++; } if (w.contact) up++; } f = nf ? f / nf : 0; r = nr ? r / nr : 0;
    const hb = I.hand > 0.3, rat = this.ratio(), drv = hb && nf ? f : nf && nr ? (f + r) / 2 : nf ? f : r, wg = drv * rat, rpm = this.we * 9.549, alive = this.engineHealth > 0.02, v = Math.abs(this.sp || 0); this.rpm = rpm;
    // launch and traction maps: let the wheels dig, but not just burn
    // while the driver is holding a slide on the power, the torque goes rearwards and the wheels are allowed to spin
    const play = this.play || 0; let thr = this.shiftT > 0 ? 0 : I.throttle; if (this.assist.tc && up > 1) { const s = (Math.abs(drv) * WHEEL_R - v) / Math.max(v, 4.5); const lim = D.spin * (1 + 1.5 * play); if (s > lim) thr *= clamp(1 - (s - lim) * 2.6 * this.assist.tc, 0.22, 1); }
    this.thr = thr; const bt = thr * clamp((rpm - 1400) / 2100, 0, 1); this.boost += (bt - this.boost) * dt / (bt > this.boost ? S.boostLag : 0.22);
    let cap = 0; if (this.shiftT > 0) this.shiftT -= dt; else if (this.gear !== 0 && !I.clutch) { const bite = 1500 + 2300 * thr, held = Math.abs(wg) * 9.549; cap = held > bite - 200 || (held > 1900 && thr < 0.3) ? 1520 : clamp((rpm - bite) * 0.6, 0, 760) + clamp((held - 1700) * 0.5, 0, 200); }
    const Tc = clamp((this.we - wg) * 16, -cap, cap), full = curve(S.torque, rpm); let Te = alive ? (rpm > S.limit ? 0 : full * thr * (0.40 + 0.60 * this.boost) * (0.4 + 0.6 * this.engineHealth)) - (20 + rpm * 0.0105) * (1 - thr) : -70; if (alive && rpm < 1250) Te += (1250 - rpm) * 0.7;
    this.we = Math.max(0, this.we + (Te - Tc) / 0.15 * dt); const T = Tc * rat * 0.90; this.axT = T;
    // locking of each differential: preload, a share of the torque going through it, and what the brake pedal adds; open up in slow corners off the power
    const map = (d, t) => (d[0] + (t > 0 ? d[1] : d[2]) * Math.abs(t) + d[3] * I.brake) * (0.45 + 0.55 * Math.max(sm(5, 16, v), thr)); const cL = hb || !nf || !nr ? 0 : map(D.centre, T) * (1 - .7 * play), lc = clamp((f - r) * 240, -cL, cL), sf = nf && nr && !hb ? S.split * (1 - 0.4 * play) : nf ? 1 : 0, Tf = T * sf - lc, Tr = T * (1 - sf) + lc;
    for (let a = 0; a < 2; a++) { const p = W[a * 2], q = W[a * 2 + 1], t = a ? Tr : Tf; if (p.on && q.on) { const L = map(a ? D.rear : D.front, t) * (a ? 1 + 0.5 * play : 1), d = clamp((p.spin - q.spin) * 110, -L, L); p.Td = t / 2 - d; q.Td = t / 2 + d; } else { p.Td = p.on ? t : 0; q.Td = q.on ? t : 0; } }
    // brakes: 5,400 Nm with a front bias; the anti-lock holds each tyre just past its best slip, where gravel stops hardest
    for (const w of W) { let b = I.brake * (w.front ? D.brake[0] : D.brake[1]) / 2 + (w.front ? 0 : I.hand * 2600); if (this.assist.abs && !(I.hand > 0.3 && !w.front) && w.vf > 2.5) { const s = 1 - w.spin * WHEEL_R / w.vf, k = clamp(1.12 - (s - (w.surf < 2 ? 0.17 : 0.10) * (1 - 0.7 * Math.min(1, Math.abs(w.slipAng) / 0.14))) * 5.5, 0.12, 1); w.abs = (w.abs ?? 1) + (k - (w.abs ?? 1)) * Math.min(1, dt * 90); b *= w.abs; } w.brakeT = b + (w.jam || 0) * 260; }
  },
  antiRoll() { const W = this.wheels, a = this.arb ??= [0, 0], k = this.spec.dyn.bar; a[0] = W[0].on && W[1].on ? k[0] * (W[0].comp - W[1].comp) : 0; a[1] = W[2].on && W[3].on ? k[1] * (W[2].comp - W[3].comp) : 0; },
  steering(dt) { // input is the road-wheel angle in radians; Ackermann gives the inside wheel a little more
    const t = clamp(this.input.steer, -0.68, 0.68), r = 4.2 * dt; this.steer += clamp(t - this.steer, -r, r); const s = this.steer, W = this.wheels, k = 0.10 * s * Math.abs(s); W[0].steer = s + k; W[1].steer = s - k; W[2].steer = W[3].steer = 0; },

  // ---------------------------------------------------------------- one corner: spring, damper, tyre and road.
  // Mount: hub origin O, rotation R, body velocity at a point from (V, P, w). Leaves force and moment about P in w.F, w.T.
  corner(w, R, O, P, V, wx, wy, wz, dt) {
    const world = this.world, D = this.spec.dyn, F = w.F, T = w.T, ax_ = w.front ? 0 : 1; F.fill(0); T.fill(0); const ux = R[1], uy = R[4], uz = R[7];
    // where the wheel points: steering, toe, and camber that grows as the corner is squeezed
    const d = w.steer + (w.toe + (w.front ? 0 : 0.0025)) * w.side, cd = Math.cos(d), sd = Math.sin(d), hx = R[2] * cd + R[0] * sd, hy = R[5] * cd + R[3] * sd, hz = R[8] * cd + R[6] * sd; let ax = R[0] * cd - R[2] * sd, ay = R[3] * cd - R[5] * sd, az = R[6] * cd - R[8] * sd; const cb = -(w.camber - w.comp * 0.14) * w.side; ax += ux * cb; ay += uy * cb; az += uz * cb; const al = 1 / len(ax, ay, az); ax *= al; ay *= al; az *= al;
    w.ax = ax; w.ay = ay; w.az = az; w.hx = hx; w.hy = hy; w.hz = hz; const cx = w.cx = O[0] + ux * w.comp - hx * w.set, cy = w.cy = O[1] + uy * w.comp - hy * w.set, cz = w.cz = O[2] + uz * w.comp - hz * w.set, rx = cx - P[0], ry = cy - P[1], rz = cz - P[2];
    const mx = V[0] + wy * rz - wz * ry, my = V[1] + wz * rx - wx * rz, mz = V[2] + wx * ry - wy * rx, va = mx * ux + my * uy + mz * uz; if (!w.on) return;
    w.comp += (w.vu - va) * dt; if (w.comp > 0.18) { w.comp = 0.18; w.vu = Math.min(w.vu, va); } else if (w.comp < -0.16) { w.comp = -0.16; w.vu = Math.max(w.vu, va); }
    // spring, two-stage damper (body control when slow, supple over sharp bumps), rubber stops, anti-roll bar
    const c = w.comp, v = w.vu - va, B = D.bump, E = D.rebound, dmp = v > 0 ? (v < B[1] ? B[0] * v : B[0] * B[1] + B[2] * (v - B[1])) : (v > -E[1] ? E[0] * v : -E[0] * E[1] + E[2] * (v + E[1])); let Fs = w.stat + D.spring[ax_] * c * (1 + Math.max(0, c) * 2.2) + clamp(dmp, -5500, 8000) + this.arb[ax_] * w.side; if (c > 0.11) Fs += 5e5 * (c - 0.11) * (0.35 + (c - 0.11) * 13); if (c < -0.12) Fs += 1.2e5 * (c + 0.12); if (Fs < -2500) Fs = -2500;
    // the tyre wraps over the ground as a soft hoop, not a point
    const Rw = w.flat ? WHEEL_R - 0.05 : WHEEL_R; let Fz = 0, nx = 0, ny = 1, nz = 0, surf = 0, pen = -1, Tr = 0, fx = 0, fy = 0, lx = 0, ly = 0, lz = 0, gx = hx, gy = hy, gz = hz, loose = 0; w.contact = false;
    const h0 = world.height(cx, cz); if (cy - h0 < Rw + 0.4) {
      const n = world.normal(cx, cz); nx = n[0]; ny = n[1]; nz = n[2]; const h1 = world.height(cx + hx * 0.13, cz + hz * 0.13) - hy * 0.13 - 0.027, h2 = world.height(cx - hx * 0.13, cz - hz * 0.13) + hy * 0.13 - 0.027, h3 = world.height(cx + hx * 0.22, cz + hz * 0.22) - hy * 0.22 - 0.084, hh = Math.max(h0, h1, h2, h3) * 0.6 + h0 * 0.4 + world.bump(cx, cz); w.h = hh; pen = (hh - cy) * ny + Rw * Math.max(0.2, ux * nx + uy * ny + uz * nz); surf = world.surface(cx, cz); if (surf === 0) loose = marbles(world.lateral ? world.lateral(cx, cz) : 0);
    }
    if (this.solids) for (const ob of this.solids) { const h = world.wheelHit(ob, cx, cy, cz, ax, ay, az, Rw, this.spec.wheelW); if (!h) continue; const vn = mx * h.nx + my * h.ny + mz * h.nz;
      if (h.ny > 0.55 && h.pen > pen) { nx = h.nx; ny = h.ny; nz = h.nz; pen = Math.min(h.pen, 0.12); surf = 3; }
      else if (h.ny <= 0.55 && this.mode === 'soft') { const Q = clamp(6e5 * h.pen - 5000 * vn, 0, 1.7e5) * (vn > 0 ? 0.12 : 1), tv = Q * 0.3 / (len(mx, my, mz) + 1); this.addAt(w, P, cx - h.nx * Rw * 0.6, cy - h.ny * Rw * 0.6, cz - h.nz * Rw * 0.6, h.nx * Q - mx * tv, h.ny * Q - my * tv, h.nz * Q - mz * tv); world.push?.(ob, -h.nx * Q, -h.nz * Q, Q, this); this.hitWheel(w, Q, h.nx * hx + h.nz * hz, h.nx * ax + h.nz * az, dt); this.touch = 0.12; if (!w.on) return; } }
    w.load = 0; w.slip = 0; w.fx = 0; w.fy = 0;
    if (pen > 0) {
      const px = mx + ux * v, py = my + uy * v, pz = mz + uz * v, vn = px * nx + py * ny + pz * nz; Fz = clamp(2.1e5 * pen + (pen > 0.05 ? 6e5 * (pen - 0.05) : 0) - 900 * vn, 0, 6e4);
      const hn = hx * nx + hy * ny + hz * nz; gx = hx - nx * hn; gy = hy - ny * hn; gz = hz - nz * hn; const gl = 1 / (len(gx, gy, gz) + 1e-9); gx *= gl; gy *= gl; gz *= gl; lx = ny * gz - nz * gy; ly = nz * gx - nx * gz; lz = nx * gy - ny * gx;
      const vf = px * gx + py * gy + pz * gz, vl = px * lx + py * ly + pz * lz, wr = w.spin * Rw, A = SURF[surf], wet = this.wet, mix = (a, b) => a + (b - a) * loose; w.vf = vf;
      const mu0 = mix(A.mu, LOOSE.mu) * (1 - wet * (surf === 0 ? 0.13 : surf === 1 ? 0.22 : 0.27)), kx = mix(A.kx, LOOSE.kx) * (1 + wet * 0.12), ky = mix(A.ky, LOOSE.ky) * (1 + wet * 0.12), C = mix(A.C, LOOSE.C), BB = mix(A.B, LOOSE.B), dig = mix(A.dig, LOOSE.dig) * (1 + wet * 0.25);
      // a heavily loaded tyre gives back less than it is given, which is what makes weight transfer matter
      const mu = mu0 * clamp(1.06 - 0.075 * Fz / 3300 + 0.015, 0.66, 1.05) * D.grip[ax_] * (w.flat ? 0.55 : 1) * clamp(1 - Math.abs(nx * ax + ny * ay + nz * az) * 0.45, 0.3, 1);
      // carcass and tread stretch before they let go, so grip arrives as the wheel rolls
      const Lx = 0.09, Ly = 0.20, aw = Math.abs(wr); w.ux = (w.ux + (wr - vf) * dt) / (1 + Math.max(aw, Math.abs(vf) * 0.35) / Lx * dt); w.uy = (w.uy - vl * dt) / (1 + aw / Ly * dt); let a = w.ux / (Lx * kx), b = w.uy / (Ly * ky), rho = Math.sqrt(a * a + b * b) + 1e-9; if (rho > 7) { const q = 7 / rho; w.ux *= q; w.uy *= q; a *= q; b *= q; rho = 7; }
      const g = mu * Fz * Math.sin(C * Math.atan(BB * rho)) / rho; fx = a * g; fy = b * g;
      // stones shovelled up in front of a sliding tyre lean back on it: sideways support, and extra bite under braking
      const vs = Math.sqrt((wr - vf) * (wr - vf) + vl * vl), sp = Math.sqrt(vf * vf + vl * vl); if (dig && sp > 0.6) { const q = dig * Fz * Math.min(1, sp / 5), sa = vl / sp; fy -= q * sa * (0.55 + 1.05 * Math.abs(sa)); if (aw < Math.abs(vf)) fx -= q * Math.sign(vf) * 1.1 * (1 - aw / Math.abs(vf)); }
      { const z = mu * Fz * 0.06; fx += clamp(wr - vf, -1, 1) * z; fy -= clamp(vl, -1, 1) * z; }
      const rr = clamp(w.spin * 0.6, -1, 1) * Fz * Rw * (mix(A.roll, LOOSE.roll) * (1 + wet * 0.4) + (w.flat ? 0.07 : 0)); Tr = -fx * Rw - rr;
      w.load = Fz; w.slip = vs; w.fx = fx; w.fy = fy; w.surf = surf; w.contact = true; w.slipAng = Math.atan2(vl, Math.max(1, Math.abs(vf))); w.rho = rho; w.px = cx - nx * Rw; w.py = cy - ny * Rw; w.pz = cz - nz * Rw;
    } else { w.ux *= 0.97; w.uy *= 0.97; w.vf = mx * hx + my * hy + mz * hz; }
    // the road's push along the strut loads the spring, the rest goes straight into the chassis
    const Gx = nx * Fz + gx * fx + lx * fy, Gy = ny * Fz + gy * fx + ly * fy, Gz = nz * Fz + gz * fx + lz * fy, Fa = Gx * ux + Gy * uy + Gz * uz; w.vu += ((Fa - Fs) / 34 - G * uy) * dt; w.Fs = Fs;
    this.addAt(w, P, cx - nx * Rw * 0.94, cy - ny * Rw * 0.94, cz - nz * Rw * 0.94, Gx - ux * Fa, Gy - uy * Fa, Gz - uz * Fa); this.addAt(w, P, cx, cy, cz, ux * Fs, uy * Fs, uz * Fs);
    const I = 1.15; let s = w.spin + (w.Td + Tr) / I * dt; const bd = w.brakeT / I * dt; s = Math.abs(s) <= bd ? 0 : s - Math.sign(s) * bd; if (w.rubT) { s *= 1 - Math.min(0.5, w.rubT * dt); w.rubT *= 1 - 12 * dt; } w.spin = s; w.ang += s * dt; w.sg = Fz;
  },
};
