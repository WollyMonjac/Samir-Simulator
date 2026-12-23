// The co-driver: reads the notes where they belong, comments on the driving, and gets more and more anxious.
import { LINES } from './lines.js';
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
const POOL = {
  flat: ['ohf', 'whoa', 'friend', 'conc2', 'samirpl', 'notconc', 'easy1'], off: ['stay2', 'stay1', 'pllisten', 'listcall', 'mycall', 'wheel'], wide: ['wheel', 'listen', 'turnthr', 'listcall', 'mycall'], tap: ['conc', 'notconc', 'watching', 'easy2', 'friend', 'listen'], hit: ['break2', 'breaking', 'break1', 'ohf', 'friend', 'conc2'],
  spin: ['ohf', 'friend', 'whoa', 'conc2', 'notwork'], roll: ['ohf', 'breaking', 'conc2', 'break2'], air: ['whoa', 'easy1'], folk: ['whoa', 'conc', 'samirpl', 'friend', 'easy1'], fast: ['easy1', 'easy2', 'whoa', 'conc'], slow: ['thr', 'watching', 'notconc', 'turnthr', 'notwork'], mutter: ['samirpl', 'mycall', 'conc2', 'notwork', 'easy2'], repair: ['friend', 'break1', 'notconc'], back: ['advice', 'advice', 'friend'], badEnd: ['breaking', 'friend', 'conc2'] };
const REPEAT = { sr: ['sr_b', 'sr_d', 'sr_c'], mr: ['fmr2', 'mrc'], ml: ['ml4', 'ml5', 'ml3'] };

export class CoDriver {
  constructor(snd) { this.snd = snd; this.recent = []; this.reset(); }
  reset() { Object.assign(this, { a: 18, t: 0, sum: 0, n: 0, peak: 18, busy: 0, note: false, cd: 0, want: null, sulk: 0, silent: false, called: new Set(), again: new Set(), st: { off: 0, hits: 0, folk: 0, fly: 0, shut: 0 }, offT: 0, folkT: -99, slowT: 0, spinT: 0, rollT: 0, def: null, wideT: 0, backT: 0, log: [] }); }
  get talking() { return this.t < this.busy; }
  play(k, note) { const L = LINES[k]; this.snd.say([k], true); this.busy = this.t + L[0] + .10; this.note = !!note; this.key = k; this.log.push([+this.t.toFixed(1), k]); if (this.log.length > 400) this.log.shift(); }
  // something went wrong: remember the worst of it and say so when there is room between the notes
  react(kind, w) { if (!this.want || w >= this.want.w) this.want = { kind, w, t: this.t }; }
  add(v) { this.a = clamp(this.a + v, 0, 100); if (this.a > this.peak) this.peak = this.a; }
  shut() { const s = this.st; s.shut++; this.play(s.shut % 2 ? 'shut2' : 'shut1', true); this.sulk = this.busy + 5 + Math.min(9, s.shut * 1.2); this.silent = true; this.want = null; this.add(6); }
  update(dt, g) { // g: car, world, hint, prog, running, air, folk events
    this.t += dt; if (!dt) return; const c = g.car, F = c.frame, sp = F.abs, kmh = sp * 3.6, W = g.world, N = W.N, st = this.st;
    if (this.silent && this.t > this.sulk) { this.silent = false; if (g.running) { this.play(this.pick('back', 9)); this.cd = this.t + 3; } }
    if (!g.running) { this.def = c.totalDef; return; }
    // ---- what is he worried about?
    const lat = Math.abs(W.lateral(F.p[0], F.p[2])), off = lat > 5.7 && F.up[1] > .3; if (off) { if (!this.offT) { st.off++; this.add(5); } this.offT += dt; this.add(dt * 7 * clamp(kmh / 55, .5, 1.5)); if (this.offT > .45 && !this.offS) { this.offS = true; this.react(g.corner ? 'wide' : 'off', 3); } } else if (lat < 4.9) { this.offT = 0; this.offS = false; }
    if (this.def === null || c.totalDef < this.def) this.def = c.totalDef; const dE = c.totalDef - this.def; if (dE > 250) { this.hitE = (this.hitE || 0) + dE; this.hitT = this.t; } this.def = c.totalDef; if (this.hitE && this.t - this.hitT > .25) { const E = this.hitE; this.hitE = 0; if (E > 1200) { const big = E > 14000; st.hits++; this.add(clamp(4 + E / 1600, 5, 34)); this.react(big ? 'hit' : 'tap', big ? 6 : 4); } }
    if (Math.abs(F.beta || 0) > 1.05 && kmh > 22 && this.t - this.spinT > 4) { this.spinT = this.t; this.add(13); this.react('spin', 5); } if (F.up[1] < .35 && this.t - this.rollT > 6) { this.rollT = this.t; this.add(30); this.react('roll', 7); }
    if (g.air > .42 && !this.airS) { this.airS = true; this.add(4); if (Math.random() < .6) this.react('air', 1.5); } else if (!g.air) this.airS = false;
    for (const e of g.folk) { if (e.type === 'thud') continue; if (e.type === 'hit') { st.fly++; this.add(17); this.react('flat', 6.5); continue; } st.folk++; const close = e.d < 14; this.add(close ? 3 : .9); if (this.t - this.folkT > (close ? 7 : 22) && Math.random() < (close ? .8 : .3)) { this.folkT = this.t; this.react('folk', close ? 3 : 1.2); } }
    this.slowT = kmh < 40 && this.t > 6 ? this.slowT + dt : Math.max(0, this.slowT - dt * 2); if (this.slowT > 3) { this.add(dt * 2.6 * (1 - kmh / 55)); if (this.slowT > 4.5) { this.slowT = -3.5; this.react('slow', 1); } }
    const rest = 14 + clamp(kmh - 40, 0, 110) * .16 + Math.min(22, c.totalDef / 9000); if (!off && this.a > rest) this.a += (rest - this.a) * (1 - Math.exp(-dt * .075)); else if (this.a < rest) this.a += Math.min(dt * 3, rest - this.a);
    this.sum += this.a * dt; this.n += dt;
    // ---- the notes come first
    if (this.silent) return; let best = null; for (const n of W.notes) { if (this.called.has(n)) continue; let d = n.s - g.hint; if (d < -N / 2) d += N; if (d > N / 2) d -= N; if (d < 0) { if (d > -60) this.called.add(n); continue; } if (!best || d < best.d) best = { n, d }; }
    const due = best ? best.d - (sp * (LINES[best.n.clip][0] * (best.n.long ? .55 : .9) + (best.n.caution ? .5 : 1.6)) + 9) : 1e3; if (best && best.d < Math.max(sp * 9, 60) && due <= 0 && !(this.talking && this.note)) { this.called.add(best.n); this.play(best.n.clip, true); this.cd = Math.max(this.cd, this.t + .4); return; }
    // same corner again, louder, if you arrive too fast for it
    if (!this.talking) for (const n of W.notes) { if (n.jump || n.caution || !this.called.has(n) || this.again.has(n)) continue; let d = n.s - g.hint; if (d < -N / 2) d += N; if (d > N / 2) d -= N; if (d < -4 || d > 34) continue; const vm = Math.sqrt(8.2 * n.R) * 1.30; if (sp > Math.sqrt(vm * vm + 2 * 6.5 * Math.max(0, d))) { this.again.add(n); this.add(4); const k = (n.R < 35 ? 's' : 'm') + (n.dir === 'left' ? 'l' : 'r'), R = REPEAT[k]; if (R && due > sp * 1.1) { this.play(R[Math.floor(Math.random() * R.length)], true); return; } this.react('fast', 2); } }
    if (this.talking) return; const gap = due / Math.max(sp, 3), w = this.want; if (w && this.t - w.t > 2.6) this.want = null; else if (w && (this.t > this.cd || w.w >= 5)) { const k = this.pick(w.kind, gap); if (k) { this.want = null; this.play(k); this.cd = this.busy + 3.2 - this.a * .018; return; } }
    if (this.a > 62 && gap > 5 && this.t > this.cd + 5) { const k = this.pick('mutter', gap); if (k) { this.play(k); this.cd = this.busy + 4; } }
  }
  pick(kind, gap) { const P = POOL[kind].filter(k => LINES[k][0] < gap + .5), F = P.filter(k => !this.recent.includes(k)), L = F.length ? F : P; if (!L.length) return null; const k = L[Math.floor(Math.random() * Math.min(L.length, 4))]; this.recent.push(k); if (this.recent.length > 6) this.recent.shift(); return k; }
  score() { return Math.round(clamp(.6 * this.sum / Math.max(1, this.n) + .4 * this.peak, 0, 100)); }
}
export const VERDICT = s => s < 24 ? 'He fell asleep. Are you sure you are Samir?' : s < 34 ? 'He is telling people you listened to the calls.' : s < 45 ? 'Slightly sweaty. He would sit next to you again, maybe.' : s < 57 ? 'He is on the phone to his mother.' : s < 69 ? 'He prayed in three languages.' : s < 82 ? 'He wants to walk home. It is 40 km.' : 'He has quit rallying and is now a gardener.';
