// The whole brain. One clock. One way of moving a leg, shared by all legs. Every leg has its own moment in the beat and its own small habits.
// genes: 0 tempo, 1 swing (uneven beat), 2 3 lean reflex, 4 5 roll reflex, 6 steering | per floor of the leg (hip, knee): rest, sine, cosine | per leg: moment | per joint: own rest, sine, cosine.
// Kitchen table: 36 numbers that are really used.
import { dsin, dcos, dexp, datan2, TAU } from './dmath.js'; import { Sim } from './sim.js';
export const HEAD = 7;
export function anatomy(data) { // from the uncut body, so that a brain keeps its meaning after a cut
  const name = {}, depth = [], leg = []; let legs = 0, floors = 0; data.links.forEach((l, i) => { name[l.name] = i; if (l.parent === 'root') { depth[i] = 0; leg[i] = (l.joint || {}).passive ? -1 : legs++; } else { const p = name[l.parent]; depth[i] = depth[p] + 1; leg[i] = leg[p]; } if (leg[i] >= 0) floors = Math.max(floors, depth[i] + 1); });
  return { depth, leg, legs, floors, shared: HEAD, phase: HEAD + 3 * floors, own: HEAD + 3 * floors + legs, count: HEAD + 3 * floors + legs + 3 * data.links.length };
}
export function geneCount(data) { return anatomy(data).count; }
export class Gait {
  constructor(model) { this.setModel(model); this.phase = 0; this.goal = 0; this.line = 0; this.t = 0; }
  setModel(m) {
    this.m = m; const F = () => new Float64Array(m.n), an = this.an = m.an; this.off = F(); this.sa = F(); this.ca = F(); this.flip = F().fill(1); this.legOf = new Int32Array(m.n); this.hip = new Uint8Array(m.n); this.psi = new Float64Array(an.legs); this.S = new Float64Array(an.legs); this.C = new Float64Array(an.legs);
    const k = new Sim(m); k.kin(); const { r, a } = k; this.pairs = [];
    for (let i = 1; i < m.n; i++) { this.legOf[i] = an.leg[m.jid[i]]; this.hip[i] = m.parent[i] === 0 ? 1 : 0; }
    for (let i = 1; i < m.n; i++) for (let j = 1; j < m.n; j++) { const p = 3 * i, q = 3 * j; if (m.passive[i] || r[p + 2] > -0.01 || Math.abs(r[p] - r[q]) + Math.abs(r[p + 1] - r[q + 1]) + Math.abs(r[p + 2] + r[q + 2]) > 0.02) continue; if (-a[p] * a[q] - a[p + 1] * a[q + 1] + a[p + 2] * a[q + 2] < 0) this.flip[i] = -1; if (this.hip[i]) this.pairs.push([this.legOf[i], this.legOf[j]]); }
  }
  setGenes(g) {
    this.genes = g; const m = this.m, an = this.an; this.f = m.tempo * Math.max(0.6, Math.min(1.45, dexp(0.35 * g[0]))); this.warp = Math.max(-0.7, Math.min(0.7, 0.35 * g[1]));
    this.kp = 0.5 * g[2]; this.kpr = 0.06 * g[3]; this.kr = 0.6 * g[4]; this.krr = 0.06 * g[5]; this.ks = Math.max(0.2, 1 + 0.6 * g[6]);
    for (let l = 0; l < an.legs; l++) this.psi[l] = g[an.phase + l];
    for (let i = 1; i < m.n; i++) { if (m.passive[i]) continue; const j = m.jid[i], s = an.shared + 3 * an.depth[j], o = an.own + 3 * j, A = m.rangeA[i] * this.flip[i]; this.off[i] = 0.5 * A * (g[s] + g[o]); this.sa[i] = 0.7 * A * (g[s + 1] + g[o + 1]); this.ca[i] = 0.7 * A * (g[s + 2] + g[o + 2]); }
  }
  reset() { this.phase = 0; this.t = 0; }
  drive(sim) {
    const m = this.m, R = sim.R, u = sim.u, dt = sim.dt, { S, C, psi, warp } = this; this.t += dt; this.phase += dt * this.f; if (this.phase > 1) this.phase -= 1;
    const ph = TAU * this.phase; for (let l = 0; l < psi.length; l++) { const x = ph + psi[l], a = x + warp * dsin(x); S[l] = dsin(a); C[l] = dcos(a); } let ro = this.t / 0.6, rw = (this.t - 0.25) / 0.9; ro = ro > 1 ? 1 : ro * ro * (3 - 2 * ro); rw = rw > 1 ? 1 : rw < 0 ? 0 : rw * rw * (3 - 2 * rw); // first the stance, then the beat
    // pitch (nose up positive), roll (right side up positive), yaw from the root matrix
    const pitch = R[3], roll = R[5], yaw = datan2(-R[6], R[0]), pr = R[2] * u[0] + R[5] * u[1] + R[8] * u[2], rr = -(R[0] * u[0] + R[3] * u[1] + R[6] * u[2]);
    let e = this.goal - yaw; if (e > 3.14159) e -= TAU; else if (e < -3.14159) e += TAU; const lat = this.follow === false ? 0 : Math.max(-0.5, Math.min(0.5, 0.8 * (sim.p[2] - this.line)));
    let st = this.ks * (e + lat); st = st > 0.4 ? 0.4 : st < -0.4 ? -0.4 : st; this.yaw = yaw; const ds = st - sim.turn, lim = 1.5 * dt; sim.steer(sim.turn + (ds > lim ? lim : ds < -lim ? -lim : ds));
    const T = sim.target;
    for (let i = 1; i < m.n; i++) {
      if (m.passive[i]) { T[i] = 0; continue; }
      const l = this.legOf[i]; const w = rw * (this.sa[i] * S[l] + this.ca[i] * C[l]), o = ro * this.off[i]; let x;
      if (this.hip[i]) x = o + w + this.flip[i] * (this.kp * pitch + this.kpr * pr); else x = o + w + this.flip[i] * m.side[i] * (this.kr * roll + this.krr * rr);
      T[i] = x > m.qmax[i] ? m.qmax[i] : x < m.qmin[i] ? m.qmin[i] : x;
    }
  }
}
