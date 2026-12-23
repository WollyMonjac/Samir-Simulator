// Hands and feet: turns keys or a pad into steering, throttle and brakes.
// The front tyres swing towards the way the car is really travelling, as caster makes them, and the hands work around that line.
// Slides are the player's: started with power, brakes, a flick or the handbrake, held open with the key, ended with the opposite one.
const clamp = (v, a, b) => v < a ? a : v > b ? b : v, sm = (a, b, x) => { x = clamp((x - a) / (b - a), 0, 1); return x * x * (3 - 2 * x); };
const AL = 0.2, KA = 9, KB = 20, F0 = 1.0, F1 = 0.45, KI = 0.5, KO = 0.28, WD = 0.30, KD = 0.26, S0 = 0.28, S1 = 0.19, TB = 0.7, RA = 4.5, RR = 9;
export class Driver {
  constructor() { this.help = 1; this.reset(); }
  reset() { this.st = 0; this.th = 0; this.br = 0; this.od = 0; this.dr = 0; this.play = 0; }
  // k: {left,right,up,down,hand} booleans, or analogue {steer(-1 left..1 right), up, down, hand}
  update(car, k, dt) {
    const F = car.frame, I = car.input, v = F.abs, an = k.steer !== undefined, want = an ? -k.steer : (k.left ? 1 : 0) - (k.right ? 1 : 0), up = +k.up || 0, dn = +k.down || 0, hand = +k.hand || 0;
    const rate = an ? 12 : want === 0 ? 8 : want * this.st < 0 ? RR : RA; this.st += clamp(want - this.st, -rate * dt, rate * dt); const st = this.st;
    if (car.auto) { if (dn && F.speed < 1 && car.gear !== -1) { car.gear = -1; car.shiftT = 0.12; } else if (up && car.gear < 1 && F.speed > -1.5) { car.gear = 1; car.shiftT = 0.12; } else if (!car.gear) car.gear = 1; }
    const rev = car.gear === -1 && car.auto, T = rev ? dn * 0.7 : up, B = rev ? up : dn; this.th += clamp(T - this.th, -8 * dt, 5 * dt); this.br += clamp(B - this.br, -10 * dt, 5.5 * dt);
    const fwd = F.speed > 1 && v > 1.5, af = car.spec.af - car.spec.cg[1], along = fwd ? Math.atan2(F.lat + F.yaw * af, Math.max(2, F.speed)) : 0, drift = fwd ? -F.beta : 0;
    const rt = clamp((drift - this.od) / dt, -4, 4); this.od = drift; this.dr += (rt - this.dr) * Math.min(1, dt * 18);
    const q = sm(4, 9, v), max = 0.62 - (0.62 - S0) * sm(3, 13, v) - (S0 - S1) * sm(16, 36, v), A = Math.abs(drift), slide = sm(0.09, 0.22, A) * q;
    // Driving straight or with a few degrees of slip: plain lock, plus a little damping of the tail.
    const lim = Math.max(max, 0.3), plain = st * max - sm(KA, KB, v) * KD * this.dr * (1 - 0.8 * hand);
    // In a slide the angle belongs to the driver. Let go and the hands only balance the car: the slide stays and fades by itself, slower
    // on the power. The key on the inside of the bend opens it further, the opposite key catches it. Nothing is ever snapped straight.
    const rear = fwd ? -Math.atan2(F.lat - F.yaw * (Math.abs(car.spec.ar) + car.spec.cg[1]), Math.max(2, F.speed)) : 0, sg = Math.sign(drift), inn = clamp(st * sg, 0, 1), out = clamp(-st * sg, 0, 1), wide = WD + 0.14 * this.th + 0.35 * hand;
    const rate2 = inn * (wide - A) * 1.8 - out * (A * 2.2 + 0.9) - (1 - inn - out) * (A * F0 * (1 - F1 * this.th) + 0.03), gap = rate2 - this.dr * sg, swing = clamp(clamp(rear * 0.9, -max, max) + sg * (gap > 0 ? KI : KO + 0.25 * out) * gap, -lim, lim);
    const slip = clamp(plain, -lim, lim) * (1 - slide) + swing * slide;
    I.steer = clamp(slip + along * Math.max(Math.abs(st), slide, AL * sm(14, 30, v)) * sm(2.5, 7, v), -0.68, 0.68);
    I.throttle = this.th; I.brake = this.br * (1 - TB * Math.abs(st) * q); I.hand = hand; if (!up && !dn && v < 0.7) I.brake = 0.4; this.play += clamp(clamp(st * Math.sign(drift), 0, 1) * this.th * slide - this.play, -3 * dt, 3 * dt); car.play = this.play;
  }
}
